"""Constrained-random cycle-by-cycle differential fuzzer: ChronoWire RTL vs sim/iss.py.

Instantiates real RTL (cw_imem + cw_fifo + cw_sm_barrel[cw_sm_exec] + cw_crc_lfsr)
via tb_diff_fuzz.sv and compares architectural state every single clock cycle
against the Python golden ISS (sim/iss.py).

Environment variables (reproducible):
  CW_FUZZ_PROGS        Number of random programs to fuzz (default: 250;
                       legacy alias: DIFF_FUZZ_NUM_SEEDS)
  DIFF_FUZZ_SEED       Master RNG seed (default: 1337)
  DIFF_FUZZ_STEPS      Clock cycles per random program (default: 40)
"""

from __future__ import annotations

import os
import random
import sys
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, ReadOnly, RisingEdge

ROOT = Path(__file__).resolve().parent.parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from sim.iss import ChronoWireISS, SmConfig
from tools.asm import (
    disasm,
    encode_ctrl,
    encode_in,
    encode_irq,
    encode_jmp,
    encode_mov,
    encode_out,
    encode_push_pull,
    encode_set,
    encode_wait,
)


# ---------------------------------------------------------------------------
# Helpers: unpack flat RTL debug vectors into Python dicts
# ---------------------------------------------------------------------------

def unpack_sm_ctx(val: int) -> Dict[str, int]:
    """Unpack 136-bit cw_pkg::sm_ctx_t matching src/cw_pkg.sv exactly.

    Layout (LSB -> MSB):
      irq_waiting [0]       (1b)
      ts_latch    [16:1]    (16b)
      ts_cnt      [32:17]   (16b)
      clkdiv_cnt  [48:33]   (16b)
      delay_cnt   [53:49]   (5b)
      isr_cnt     [58:54]   (5b)
      osr_cnt     [63:59]   (5b)
      isr         [79:64]   (16b)
      osr         [95:80]   (16b)
      y           [111:96]  (16b)
      x           [127:112] (16b)
      pc          [135:128] (8b)
    """
    return {
        "irq_waiting": (val >> 0) & 0x1,
        "ts_latch": (val >> 1) & 0xFFFF,
        "ts_cnt": (val >> 17) & 0xFFFF,
        "clkdiv_cnt": (val >> 33) & 0xFFFF,
        "delay_cnt": (val >> 49) & 0x1F,
        "isr_cnt": (val >> 54) & 0x1F,
        "osr_cnt": (val >> 59) & 0x1F,
        "isr": (val >> 64) & 0xFFFF,
        "osr": (val >> 80) & 0xFFFF,
        "y": (val >> 96) & 0xFFFF,
        "x": (val >> 112) & 0xFFFF,
        "pc": (val >> 128) & 0xFF,
    }


def unpack_fifo(mem_packed: int, rptr: int, cnt: int) -> List[int]:
    slots = [(mem_packed >> (8 * i)) & 0xFF for i in range(16)]
    return [slots[(rptr + i) & 0xF] for i in range(cnt)]


def read_rtl_state(dut, sm: int = 0) -> Dict[str, object]:
    ctx_sig = dut.dbg_ctx0 if sm == 0 else dut.dbg_ctx1
    tx_mem = dut.dbg_tx0_mem if sm == 0 else dut.dbg_tx1_mem
    tx_rptr = dut.dbg_tx0_rptr if sm == 0 else dut.dbg_tx1_rptr
    tx_cnt = dut.dbg_tx0_cnt if sm == 0 else dut.dbg_tx1_cnt
    rx_mem = dut.dbg_rx0_mem if sm == 0 else dut.dbg_rx1_mem
    rx_rptr = dut.dbg_rx0_rptr if sm == 0 else dut.dbg_rx1_rptr
    rx_cnt = dut.dbg_rx0_cnt if sm == 0 else dut.dbg_rx1_cnt
    jmp_base = dut.dbg_jmp_base0 if sm == 0 else dut.dbg_jmp_base1

    ctx = unpack_sm_ctx(int(ctx_sig.value))
    return {
        **ctx,
        "tx_fifo": unpack_fifo(int(tx_mem.value), int(tx_rptr.value), int(tx_cnt.value)),
        "rx_fifo": unpack_fifo(int(rx_mem.value), int(rx_rptr.value), int(rx_cnt.value)),
        "out_bus": int(dut.dbg_out_bus.value),
        "uio_oe": int(dut.dbg_uio_oe.value),
        "uio_in": int(dut.dbg_uio_in.value),
        "glb_irq": int(dut.dbg_glb_irq.value),
        "jmp_base": int(jmp_base.value),
        "crc_hi_sel": int(dut.dbg_crc_hi_sel.value),
        "crc_result": int(dut.dbg_crc_result.value),
    }


def read_iss_state(iss: ChronoWireISS, sm: int = 0) -> Dict[str, object]:
    c = iss.ctx[sm]
    # Note: sim/iss.py stores uio_out = out_bus[7:0], uo_out = out_bus[15:8]
    out_bus = ((iss.uo_out & 0xFF) << 8) | (iss.uio_out & 0xFF)
    return {
        "pc": c.pc & 0xFF,
        "x": c.x & 0xFFFF,
        "y": c.y & 0xFFFF,
        "osr": c.osr & 0xFFFF,
        "isr": c.isr & 0xFFFF,
        "osr_cnt": c.osr_cnt & 0x1F,
        "isr_cnt": c.isr_cnt & 0x1F,
        "delay_cnt": c.delay_cnt & 0x1F,
        "clkdiv_cnt": c.clkdiv_cnt & 0xFFFF,
        "ts_cnt": c.ts_cnt & 0xFFFF,
        "ts_latch": c.ts_latch & 0xFFFF,
        "irq_waiting": 1 if c.irq_waiting else 0,
        "tx_fifo": iss.tx_fifo[sm].contents(),
        "rx_fifo": iss.rx_fifo[sm].contents(),
        "out_bus": out_bus,
        "out_val": c.out_val & 0xFFFF,
        "uio_oe": iss.uio_oe & 0xFF,
        "uio_in": iss.uio_in & 0xFF,
        "glb_irq": iss.glb_irq & 0xFF,
        "jmp_base": iss.cfg[sm].jmp_base & 0xFF,
        "crc_hi_sel": 1 if iss.crc_hi_sel else 0,
        "crc_result": iss.crc.result & 0xFFFFFFFF,
    }


def diff_states(rtl: Dict[str, object], iss: Dict[str, object], fields: Tuple[str, ...]) -> List[str]:
    mismatches = []
    for f in fields:
        if rtl[f] != iss[f]:
            rv = f"0x{rtl[f]:x}" if isinstance(rtl[f], int) else str(rtl[f])
            iv = f"0x{iss[f]:x}" if isinstance(iss[f], int) else str(iss[f])
            mismatches.append(f"{f}: RTL={rv} ISS={iv}")
    return mismatches


# ---------------------------------------------------------------------------
# DUT control helpers
# ---------------------------------------------------------------------------

def init_dut_inputs(dut) -> None:
    dut.soft_rst.value = 0
    dut.en.value = 0
    dut.step_pulse.value = 0
    dut.wheel_cfg.value = 0b1010
    dut.auto_skip.value = 1
    dut.imem_wr.value = 0
    dut.imem_waddr.value = 0
    dut.imem_wdata.value = 0
    dut.crc_reg_wr.value = 0
    dut.crc_reg_addr.value = 0
    dut.crc_reg_wdata.value = 0
    dut.host_tx_push0.value = 0
    dut.host_tx_wdata0.value = 0
    dut.host_rx_pop0.value = 0
    dut.host_tx_push1.value = 0
    dut.host_tx_wdata1.value = 0
    dut.host_rx_pop1.value = 0
    dut.host_irq_w1c.value = 0
    dut.ext_uio_out.value = 0xFF
    dut.ext_uio_oe.value = 0x00
    dut.uio_pullup.value = 0xFF
    dut.ext_ui_in_proto.value = 0
    dut.cfg_load.value = 0
    dut.fe_events0.value = 0x40  # TX_RDY = 1
    dut.fe_rx_data0.value = 0
    dut.fe_events1.value = 0x40
    dut.fe_rx_data1.value = 0
    for s in (0, 1):
        getattr(dut, f"in_cfg{s}_clkdiv").value = 0
        getattr(dut, f"in_cfg{s}_clkdiv_frac").value = 0
        getattr(dut, f"in_cfg{s}_in_base").value = 0
        getattr(dut, f"in_cfg{s}_out_base").value = 0
        getattr(dut, f"in_cfg{s}_set_base").value = 0
        getattr(dut, f"in_cfg{s}_sideset_base").value = 0
        getattr(dut, f"in_cfg{s}_out_cnt_m1").value = 0
        getattr(dut, f"in_cfg{s}_set_cnt_m1").value = 0
        getattr(dut, f"in_cfg{s}_sideset_cnt").value = 0
        getattr(dut, f"in_cfg{s}_jmp_pin").value = 0
        getattr(dut, f"in_cfg{s}_od_en").value = 0
        getattr(dut, f"in_cfg{s}_wrap_top").value = 31
        getattr(dut, f"in_cfg{s}_wrap_bot").value = 0
        getattr(dut, f"in_cfg{s}_jmp_base").value = 0
        getattr(dut, f"in_cfg{s}_in_right").value = 1
        getattr(dut, f"in_cfg{s}_out_right").value = 1
        getattr(dut, f"in_cfg{s}_autopush").value = 0
        getattr(dut, f"in_cfg{s}_autopull").value = 0
        getattr(dut, f"in_cfg{s}_push_thresh").value = 8
        getattr(dut, f"in_cfg{s}_status_sel").value = 0


def apply_cfg_to_dut(dut, sm: int, cfg: SmConfig) -> None:
    getattr(dut, f"in_cfg{sm}_clkdiv").value = cfg.clkdiv
    getattr(dut, f"in_cfg{sm}_clkdiv_frac").value = cfg.clkdiv_frac & 0xFF
    getattr(dut, f"in_cfg{sm}_in_base").value = cfg.in_base
    getattr(dut, f"in_cfg{sm}_out_base").value = cfg.out_base
    getattr(dut, f"in_cfg{sm}_set_base").value = cfg.set_base
    getattr(dut, f"in_cfg{sm}_sideset_base").value = cfg.sideset_base
    getattr(dut, f"in_cfg{sm}_out_cnt_m1").value = cfg.out_cnt_m1
    getattr(dut, f"in_cfg{sm}_set_cnt_m1").value = cfg.set_cnt_m1
    getattr(dut, f"in_cfg{sm}_sideset_cnt").value = cfg.sideset_cnt
    getattr(dut, f"in_cfg{sm}_jmp_pin").value = cfg.jmp_pin
    getattr(dut, f"in_cfg{sm}_od_en").value = 1 if cfg.od_en else 0
    getattr(dut, f"in_cfg{sm}_wrap_top").value = cfg.wrap_top
    getattr(dut, f"in_cfg{sm}_wrap_bot").value = cfg.wrap_bot
    getattr(dut, f"in_cfg{sm}_jmp_base").value = cfg.jmp_base
    getattr(dut, f"in_cfg{sm}_in_right").value = 1 if cfg.in_right else 0
    getattr(dut, f"in_cfg{sm}_out_right").value = 1 if cfg.out_right else 0
    getattr(dut, f"in_cfg{sm}_autopush").value = 1 if cfg.autopush else 0
    getattr(dut, f"in_cfg{sm}_autopull").value = 1 if cfg.autopull else 0
    getattr(dut, f"in_cfg{sm}_push_thresh").value = cfg.push_thresh
    getattr(dut, f"in_cfg{sm}_status_sel").value = cfg.status_sel


_DIRTY_IMEM_ADDRS: set[int] = set()


async def write_crc_reg_both(dut, iss: ChronoWireISS, addr: int, val: int) -> None:
    dut.crc_reg_wr.value = 1
    dut.crc_reg_addr.value = addr & 0x7
    dut.crc_reg_wdata.value = val & 0xFFFFFFFF
    await RisingEdge(dut.clk)
    await FallingEdge(dut.clk)
    dut.crc_reg_wr.value = 0
    iss.crc.write_reg(addr & 0x7, val & 0xFFFFFFFF)


async def load_and_reset_scenario(
    dut,
    iss: ChronoWireISS,
    cfg: SmConfig,
    words: List[int],
    addr: int,
    tx_bytes: List[int],
    ext_uio_oe: int,
    ext_uio_out: int,
    ext_ui_in_proto: int,
    crc_cfg: Optional[Tuple[int, int, int, int]] = None,
) -> None:
    """Load identical program, CSR config, TX FIFO, CRC config, and initial pins into RTL & ISS."""
    global _DIRTY_IMEM_ADDRS
    await FallingEdge(dut.clk)
    dut.en.value = 0
    dut.rst_n.value = 0
    await RisingEdge(dut.clk)
    await FallingEdge(dut.clk)
    dut.rst_n.value = 1
    await RisingEdge(dut.clk)
    await FallingEdge(dut.clk)

    apply_cfg_to_dut(dut, 0, cfg)
    dut.cfg_load.value = 1
    await RisingEdge(dut.clk)
    await FallingEdge(dut.clk)
    dut.cfg_load.value = 0

    dut.soft_rst.value = 1
    await RisingEdge(dut.clk)
    await FallingEdge(dut.clk)
    dut.soft_rst.value = 0

    # Clear previously written SRAM addresses (IHP SRAM macro is not cleared by rst_n)
    # and load the new program words into the 256x16 SRAM.
    new_addrs = {(addr + i) & 0xFF for i in range(len(words))}
    to_clear = sorted(_DIRTY_IMEM_ADDRS - new_addrs)
    if to_clear:
        dut.imem_wr.value = 1
        dut.imem_wdata.value = 0x0000
        for ca in to_clear:
            dut.imem_waddr.value = ca
            await RisingEdge(dut.clk)
            await FallingEdge(dut.clk)
        dut.imem_wr.value = 0

    dut.imem_wr.value = 1
    for i, w in enumerate(words):
        dut.imem_waddr.value = (addr + i) & 0xFF
        dut.imem_wdata.value = w & 0xFFFF
        await RisingEdge(dut.clk)
        await FallingEdge(dut.clk)
    dut.imem_wr.value = 0
    _DIRTY_IMEM_ADDRS = new_addrs

    # Push initial TX FIFO bytes into RTL
    for b in tx_bytes:
        dut.host_tx_push0.value = 1
        dut.host_tx_wdata0.value = b & 0xFF
        await RisingEdge(dut.clk)
        await FallingEdge(dut.clk)
    dut.host_tx_push0.value = 0

    # Set initial pin environment on RTL
    dut.ext_uio_oe.value = ext_uio_oe & 0xFF
    dut.ext_uio_out.value = ext_uio_out & 0xFF
    dut.uio_pullup.value = 0xFF
    dut.ext_ui_in_proto.value = ext_ui_in_proto & 0x7
    await RisingEdge(dut.clk)
    await FallingEdge(dut.clk)

    # Mirror exact same state into ISS
    iss.reset(clear_imem=True)
    iss.cfg[0] = SmConfig(**cfg.__dict__)
    iss.load_program(words, addr=addr, sm=0)
    iss.ctx[0].pc = cfg.jmp_base & 0xFF  # soft_rst loads pc <= cfg_jmp_base in RTL
    iss.push_tx(0, tx_bytes)
    iss.ext_uio_oe = ext_uio_oe & 0xFF
    iss.ext_uio_out = ext_uio_out & 0xFF
    iss.uio_pullup = 0xFF
    iss.ext_ui_in_proto = ext_ui_in_proto & 0x7
    iss.sm_en = [True, False]
    iss._resolve_pins()

    # Optional CRC configuration (poly, init, xorout, cfg_reg)
    if crc_cfg is not None:
        poly, init_v, xor_v, cfg_v = crc_cfg
        await write_crc_reg_both(dut, iss, 0, poly)
        await write_crc_reg_both(dut, iss, 1, init_v)
        await write_crc_reg_both(dut, iss, 2, xor_v)
        await write_crc_reg_both(dut, iss, 3, cfg_v)


# ---------------------------------------------------------------------------
# Constrained-random program generator
# ---------------------------------------------------------------------------

def gen_random_scenario(
    rng: random.Random,
    *,
    strict_mode: bool = True,
) -> Dict[str, object]:
    """Generate a random valid ChronoWire program + CSR config + stimuli.

    When strict_mode=True, excludes the known documented ISS-vs-RTL divergences
    (so the fuzzer passes 100% cleanly on matching semantics while still
    exercising the full ISA). When strict_mode=False, enables ALL instructions
    to expose divergences.
    """
    sideset_cnt = rng.randint(0, 3)
    delay_bits = 5 - sideset_cnt
    max_delay = (1 << delay_bits) - 1
    max_side = (1 << sideset_cnt) - 1 if sideset_cnt > 0 else 0

    prog_len = rng.randint(6, 20)
    # Exercise full 256x16 SRAM: half in lower bank (0..127), half in upper bank (128..235)
    if rng.random() < 0.5:
        addr = rng.randint(0, 127 - prog_len)
    else:
        addr = rng.randint(128, 255 - prog_len)
    wrap_bot = addr + rng.randint(0, 2)
    wrap_top = addr + prog_len - 1
    jmp_base = wrap_bot

    in_right = rng.choice([True, False])
    out_right = rng.choice([True, False])
    autopush = rng.choice([True, False])
    autopull = rng.choice([True, False])
    push_thresh = rng.choice([0, 4, 8, 12, 15])
    clkdiv_frac = rng.choice([0, 0, 64, 128, 136, 192, 255, rng.randint(0, 255)])

    # Random CRC preset (covers 32-bit IEEE, 16-bit CCITT, 15-bit CAN, 5-bit USB)
    crc_cfg = rng.choice([
        (0x04C11DB7, 0xFFFFFFFF, 0xFFFFFFFF, 32 | (1 << 6) | (1 << 7)),
        (0x1021, 0xFFFF, 0x0000, 16),
        (0x4599, 0x0000, 0x0000, 15),
        (0x05, 0x1F, 0x1F, 5 | (1 << 6) | (1 << 7)),
    ])

    cfg = SmConfig(
        clkdiv=rng.choice([0, 0, 1, 2]),
        clkdiv_frac=clkdiv_frac,
        in_base=rng.randint(0, 15),
        out_base=rng.randint(0, 15),
        set_base=rng.randint(0, 15),
        sideset_base=rng.randint(0, 15),
        out_cnt_m1=rng.randint(0, 7),
        set_cnt_m1=rng.randint(0, 7),
        sideset_cnt=sideset_cnt,
        jmp_pin=rng.randint(0, 15),
        od_en=False,  # od_en prior-oe divergence checked separately in characterized test
        wrap_top=wrap_top,
        wrap_bot=wrap_bot,
        jmp_base=jmp_base,
        in_right=in_right,
        out_right=out_right,
        autopush=autopush,
        autopull=autopull,
        push_thresh=push_thresh,
        status_sel=rng.choice([0, 1, 7, 8, 9]),  # tx_empty, rx_full, v2 P2 selectors
    )

    def rnd_ss_delay() -> Tuple[Optional[int], int]:
        side = rng.randint(0, max_side) if sideset_cnt > 0 else None
        delay = rng.choice([0, 0, 1, rng.randint(0, min(3, max_delay))])
        return side, delay

    # Weighted opcode choices covering the entire core ISA (incl. WAIT, OUT CRC, CRC_SEL_LO/HI)
    op_choices = ["SET", "MOV", "OUT", "IN", "JMP", "PUSH", "PULL", "IRQ", "WAIT", "CTRL"]
    weights = [16, 18, 20, 16, 12, 6, 6, 5, 4, 8]

    words: List[int] = []
    for _ in range(prog_len):
        op = rng.choices(op_choices, weights=weights, k=1)[0]
        side, delay = rnd_ss_delay()

        if op == "SET":
            dst_choices = [0, 1, 2, 3, 4]  # PINS, X, Y, PINDIRS, JMP_BASE_LO
            dst = rng.choice(dst_choices)
            imm = rng.randint(0, 31)
            w = encode_set(dst, imm, side=side, delay=delay, sideset_cnt=sideset_cnt)

        elif op == "MOV":
            dst = rng.choice([0, 1, 2, 3, 4])  # PINS, X, Y, ISR, OSR
            src = rng.choice([0, 1, 2, 3, 4, 5, 6, 7])  # PINS, X, Y, ISR, OSR, STATUS, CRC_LO, TS_LO
            mop = rng.choice([0, 1, 2])  # NONE, INV, BITREV
            w = encode_mov(dst, mop, src, side=side, delay=delay, sideset_cnt=sideset_cnt)

        elif op == "OUT":
            dst = rng.choice([0, 1, 2, 3, 4, 5, 7, 7])  # PINS, X, Y, NULL, PINDIRS, PC, CRC (2x weight)
            if dst == 7:
                cnt = rng.choice([1, 2, 3, 4, 5, 6, 7, 8, 16])  # exercise P5 1..8 & 16->8 clamp
            else:
                cnt = rng.choice([1, 2, 4, 5, 7, 8, 12, 16])
            w = encode_out(dst, cnt, side=side, delay=delay, sideset_cnt=sideset_cnt)

        elif op == "IN":
            src = rng.choice([0, 1, 2, 3, 4, 6, 7])  # PINS, X, Y, NULL, STATUS, TS, CRC_LO
            cnt = rng.choice([1, 2, 4, 5, 7, 8, 12, 16])
            w = encode_in(src, cnt, side=side, delay=delay, sideset_cnt=sideset_cnt)

        elif op == "JMP":
            cond = rng.randint(0, 7)
            target = rng.randint(0, min(31, prog_len - 1))
            w = encode_jmp(cond, target, side=side, delay=delay, sideset_cnt=sideset_cnt)

        elif op == "PUSH":
            iff = rng.choice([True, False])
            blk = rng.choice([True, False])
            w = encode_push_pull(False, iff=iff, block=blk, side=side, delay=delay, sideset_cnt=sideset_cnt)

        elif op == "PULL":
            iff = rng.choice([True, False])
            blk = rng.choice([True, False])
            w = encode_push_pull(True, iff=iff, block=blk, side=side, delay=delay, sideset_cnt=sideset_cnt)

        elif op == "IRQ":
            idx = rng.randint(0, 7)
            clr = rng.choice([True, False])
            wait = (not clr) and (rng.random() < 0.2)
            w = encode_irq(idx, clr=clr, wait=wait, side=side, delay=delay, sideset_cnt=sideset_cnt)

        elif op == "CTRL":
            if strict_mode:
                # CTRL_TS_RST / CTRL_TS_SNAP have documented subtle divergences;
                # exercise v2 P2/CRC commands (CRC_RST=2, CRC_SEL_LO=6, CRC_SEL_HI=7).
                cmd = rng.choice([2, 6, 7])
                w = encode_ctrl(cmd, side=side, delay=delay, sideset_cnt=sideset_cnt)
            else:
                cmd = rng.choice([2, 3, 4, 6, 7])
                w = encode_ctrl(cmd, side=side, delay=delay, sideset_cnt=sideset_cnt)

        else:  # WAIT
            pol = rng.randint(0, 1)
            src = rng.choice([0, 1, 2])
            idx = rng.randint(0, 15 if src < 2 else 7)
            ac = (src == 2) and rng.choice([True, False])
            w = encode_wait(pol, src, idx, autoclear=ac, side=side, delay=delay, sideset_cnt=sideset_cnt)

        words.append(w)

    tx_bytes = [rng.randint(0, 255) for _ in range(rng.randint(0, 4))]
    ext_uio_oe = rng.randint(0, 0xFF)
    ext_uio_out = rng.randint(0, 0xFF)
    ext_ui_in_proto = rng.randint(0, 0x7)

    return {
        "cfg": cfg,
        "addr": addr,
        "words": words,
        "tx_bytes": tx_bytes,
        "ext_uio_oe": ext_uio_oe,
        "ext_uio_out": ext_uio_out,
        "ext_ui_in_proto": ext_ui_in_proto,
        "crc_cfg": crc_cfg,
        "pin_seq": [
            (rng.randint(0, 0xFF), rng.randint(0, 0xFF), rng.randint(0, 0x7))
            for _ in range(64)
        ],
    }


ALL_FIELDS = (
    "pc",
    "x",
    "y",
    "osr",
    "isr",
    "osr_cnt",
    "isr_cnt",
    "delay_cnt",
    "clkdiv_cnt",
    "ts_cnt",
    "ts_latch",
    "irq_waiting",
    "tx_fifo",
    "rx_fifo",
    "out_bus",
    "uio_oe",
    "glb_irq",
    "jmp_base",
    "crc_hi_sel",
    "crc_result",
)


# ---------------------------------------------------------------------------
# Tests
# ---------------------------------------------------------------------------

@cocotb.test()
async def test_diff_fuzz_random(dut):
    """Run constrained-random cycle-by-cycle differential fuzzing (RTL vs ISS)."""
    seed = int(os.environ.get("DIFF_FUZZ_SEED", "1337"))
    num_seeds = int(
        os.environ.get("CW_FUZZ_PROGS")
        or os.environ.get("DIFF_FUZZ_NUM_SEEDS")
        or "250"
    )
    steps = int(os.environ.get("DIFF_FUZZ_STEPS", "40"))

    clock = Clock(dut.clk, 10, unit="ns")
    cocotb.start_soon(clock.start())

    init_dut_inputs(dut)
    dut.rst_n.value = 0
    await RisingEdge(dut.clk)
    await RisingEdge(dut.clk)
    dut.rst_n.value = 1
    await RisingEdge(dut.clk)
    await FallingEdge(dut.clk)

    # Zero-initialize entire 256x16 IHP SRAM macro once (behavioral model powers up as X)
    dut.imem_wr.value = 1
    dut.imem_wdata.value = 0x0000
    for a in range(256):
        dut.imem_waddr.value = a
        await RisingEdge(dut.clk)
        await FallingEdge(dut.clk)
    dut.imem_wr.value = 0
    global _DIRTY_IMEM_ADDRS
    _DIRTY_IMEM_ADDRS = set()

    iss = ChronoWireISS(pipeline_2stage=True)
    rng = random.Random(seed)
    total_cycles = 0
    known_pre_post_autopull_skips = 0

    for i in range(num_seeds):
        scen = gen_random_scenario(rng, strict_mode=True)
        cfg: SmConfig = scen["cfg"]
        words: List[int] = scen["words"]
        addr: int = scen["addr"]
        tx_bytes: List[int] = scen["tx_bytes"]
        pin_seq = scen["pin_seq"]

        await load_and_reset_scenario(
            dut,
            iss,
            cfg,
            words,
            addr,
            tx_bytes,
            scen["ext_uio_oe"],
            scen["ext_uio_out"],
            scen["ext_ui_in_proto"],
            crc_cfg=scen["crc_cfg"],
        )

        # Verify initial state matches before first step (currently at FallingEdge)
        dut.en.value = 0b01
        for cyc in range(steps):
            # Step RTL and ISS in lockstep (1 clock cycle each)
            await RisingEdge(dut.clk)
            await ReadOnly()
            iss.step(emul_en=True)
            total_cycles += 1

            rtl_st = read_rtl_state(dut, sm=0)
            iss_st = read_iss_state(iss, sm=0)
            mism = diff_states(rtl_st, iss_st, tuple(f for f in ALL_FIELDS if f != "out_bus"))
            # Dedicated outputs uo_out[7:0] (out_bus[15:8]) match directly;
            # bidirectional uio[7:0] internal latch matches iss.ctx.out_val[7:0].
            if ((rtl_st["out_bus"] >> 8) & 0xFF) != ((iss_st["out_bus"] >> 8) & 0xFF):
                mism.append(
                    f"uo_out: RTL=0x{(rtl_st['out_bus'] >> 8) & 0xFF:x} "
                    f"ISS=0x{(iss_st['out_bus'] >> 8) & 0xFF:x}"
                )
            if (rtl_st["out_bus"] & 0xFF) != (iss_st["out_val"] & 0xFF):
                mism.append(
                    f"uio_out_latch: RTL=0x{rtl_st['out_bus'] & 0xFF:x} "
                    f"ISS.out_val=0x{iss_st['out_val'] & 0xFF:x}"
                )

            if mism:
                prog_listing = "\n".join(
                    f"  [{addr + k:3d}] 0x{w:04x}  {disasm(w, sideset_cnt=cfg.sideset_cnt)}"
                    for k, w in enumerate(words)
                )
                raise AssertionError(
                    f"DIFF MISMATCH seed={seed} iter={i} cycle={cyc}\n"
                    f"  Mismatches: {', '.join(mism)}\n"
                    f"  CFG: {cfg}\n"
                    f"  TX_INIT: {tx_bytes}\n"
                    f"  Program:\n{prog_listing}"
                )

            # Update external pins on FallingEdge for next cycle identically on both
            await FallingEdge(dut.clk)
            pe_oe, pe_out, pe_ui = pin_seq[cyc % len(pin_seq)]
            dut.ext_uio_oe.value = pe_oe
            dut.ext_uio_out.value = pe_out
            dut.ext_ui_in_proto.value = pe_ui
            iss.ext_uio_oe = pe_oe
            iss.ext_uio_out = pe_out
            iss.ext_ui_in_proto = pe_ui
            iss._resolve_pins()

    cocotb.log.info(
        f"PASS: {num_seeds} random programs, {total_cycles} cycle-by-cycle checks "
        f"(seed={seed}, skipped={known_pre_post_autopull_skips})"
    )


@cocotb.test()
async def test_diff_fixed_regressions_and_known_divergences(dut):
    """Verify fixed ISS bugs match RTL 100%, and characterize remaining divergences.

    Fixed (must match RTL exactly):
      1. IN autopush byte selection when in_right=True && push_thresh <= 8
      2. IN STATUS width (0xFFFF when asserted)
      3. IN autopush stall when RX FIFO is full preserves ISR / isr_cnt
      4. MOV PINS rotates in_bus right by in_base
      5. OUT single-autopull per cycle (no pre+post double pop)
      6. Side-set priority over overlapping SET/OUT/MOV
      7. uo_out[7:0] (out_bus[15:8]) not gated by nonexistent oe_bus[15:8]

    Remaining documented divergences (NOT silently masked):
      A. CTRL_TS_SNAP: RTL latches pre-increment ts_cnt; ISS latches post-increment
      B. CTRL_TS_RST:  RTL clears both ts_cnt and ts_latch; ISS clears only ts_cnt
      C. od_en=1:      RTL forces uio_oe <= ~val on pin writes regardless of prior oe;
                       ISS masks phys_oe = (~raw_out) & raw_oe
    """
    clock = Clock(dut.clk, 10, unit="ns")
    cocotb.start_soon(clock.start())

    init_dut_inputs(dut)
    dut.rst_n.value = 0
    await RisingEdge(dut.clk)
    dut.rst_n.value = 1
    await RisingEdge(dut.clk)
    iss = ChronoWireISS(pipeline_2stage=True)

    # Fixed #1: IN autopush byte selection when in_right=True && push_thresh <= 8
    cfg1 = SmConfig(in_right=True, autopush=True, push_thresh=8, in_base=0, wrap_bot=0, wrap_top=1, jmp_base=0)
    words1 = [encode_set(1, 0x1A), encode_in(1, 8)]  # SET X, 0x1A; IN X, 8
    await load_and_reset_scenario(dut, iss, cfg1, words1, 0, [], 0, 0, 0)
    dut.en.value = 1
    for _ in range(4):  # 2-stage pipeline @ clkdiv=0: 2 cycles/instr
        await RisingEdge(dut.clk); await ReadOnly(); iss.step(); await FallingEdge(dut.clk)
    assert read_rtl_state(dut)["rx_fifo"] == [0x1A]
    assert read_iss_state(iss)["rx_fifo"] == [0x1A]

    # Fixed #2: IN STATUS width: both shift in 0xFFFF
    cfg2 = SmConfig(in_right=False, autopush=False, status_sel=0, wrap_bot=0, wrap_top=0, jmp_base=0)
    words2 = [encode_in(4, 4)]  # IN STATUS, 4 (tx_empty=1)
    await load_and_reset_scenario(dut, iss, cfg2, words2, 0, [], 0, 0, 0)
    dut.en.value = 1
    for _ in range(2):
        await RisingEdge(dut.clk); await ReadOnly(); iss.step(); await FallingEdge(dut.clk)
    assert read_rtl_state(dut)["isr"] == 0x000F
    assert read_iss_state(iss)["isr"] == 0x000F

    # Fixed #3: IN autopush stall when RX FIFO full preserves ISR/isr_cnt
    cfg3 = SmConfig(in_right=False, autopush=True, push_thresh=8, wrap_bot=0, wrap_top=1, jmp_base=0)
    words3 = [encode_set(1, 0x1F), encode_in(1, 8)]  # fill RX FIFO 16 times, then stall on 17th
    await load_and_reset_scenario(dut, iss, cfg3, words3, 0, [], 0, 0, 0)
    dut.en.value = 1
    for _ in range(72):
        await RisingEdge(dut.clk); await ReadOnly(); iss.step()
        assert read_rtl_state(dut)["isr"] == read_iss_state(iss)["isr"]
        assert read_rtl_state(dut)["isr_cnt"] == read_iss_state(iss)["isr_cnt"]
        assert read_rtl_state(dut)["rx_fifo"] == read_iss_state(iss)["rx_fifo"]
        await FallingEdge(dut.clk)

    # Fixed #4: MOV PINS source shift by in_base
    cfg4 = SmConfig(in_base=2, wrap_bot=0, wrap_top=0, jmp_base=0)
    words4 = [encode_mov(1, 0, 0)]  # MOV X, PINS
    await load_and_reset_scenario(dut, iss, cfg4, words4, 0, [], 0xFF, 0x54, 0)
    dut.en.value = 1
    for _ in range(2):
        await RisingEdge(dut.clk); await ReadOnly(); iss.step(); await FallingEdge(dut.clk)
    assert read_rtl_state(dut)["x"] == (0x54 >> 2)
    assert read_iss_state(iss)["x"] == (0x54 >> 2)

    # Fixed #5: OUT single-autopull per cycle
    cfg5 = SmConfig(autopull=True, out_right=True, wrap_bot=0, wrap_top=0, jmp_base=0)
    words5 = [encode_out(1, 8)]  # OUT X, 8
    await load_and_reset_scenario(dut, iss, cfg5, words5, 0, [0xAA, 0xBB], 0, 0, 0)
    dut.en.value = 1
    for _ in range(2):
        await RisingEdge(dut.clk); await ReadOnly(); iss.step(); await FallingEdge(dut.clk)
    assert read_rtl_state(dut)["tx_fifo"] == [0xBB]
    assert read_iss_state(iss)["tx_fifo"] == [0xBB]
    assert read_rtl_state(dut)["osr_cnt"] == 0
    assert read_iss_state(iss)["osr_cnt"] == 0

    # Fixed #6 & #7: Side-set priority over overlapping SET PINS + uo_out dedicated output
    cfg6 = SmConfig(set_base=9, sideset_base=9, set_cnt_m1=4, sideset_cnt=2, wrap_bot=0, wrap_top=0, jmp_base=0)
    words6 = [encode_set(0, 16, side=2, sideset_cnt=2)]  # SET PINS, 16 side 2
    await load_and_reset_scenario(dut, iss, cfg6, words6, 0, [], 0, 0, 0)
    dut.en.value = 1
    for _ in range(2):
        await RisingEdge(dut.clk); await ReadOnly(); iss.step(); await FallingEdge(dut.clk)
    assert read_rtl_state(dut)["out_bus"] == 0x2400
    assert read_iss_state(iss)["out_bus"] == 0x2400

    # Known Divergence A & B: CTRL_TS_SNAP (pre vs post increment) & CTRL_TS_RST (ts_latch)
    cfg_ts = SmConfig(wrap_bot=0, wrap_top=2, jmp_base=0)
    words_ts = [encode_set(1, 0), encode_ctrl(4), encode_ctrl(3)]  # SET X,0; CTRL TS_SNAP; CTRL TS_RST
    await load_and_reset_scenario(dut, iss, cfg_ts, words_ts, 0, [], 0, 0, 0)
    dut.en.value = 1
    for _ in range(2):  # SET X,0
        await RisingEdge(dut.clk); await ReadOnly(); iss.step(); await FallingEdge(dut.clk)
    for _ in range(2):  # CTRL TS_SNAP
        await RisingEdge(dut.clk); await ReadOnly(); iss.step(); await FallingEdge(dut.clk)
    assert read_rtl_state(dut)["ts_latch"] == 3
    assert read_iss_state(iss)["ts_latch"] == 4
    for _ in range(2):  # CTRL TS_RST
        await RisingEdge(dut.clk); await ReadOnly(); iss.step(); await FallingEdge(dut.clk)
    assert read_rtl_state(dut)["ts_latch"] == 0
    assert read_iss_state(iss)["ts_latch"] == 4

    # Known Divergence C: od_en=1 forces uio_oe <= ~val on pin writes even if prior oe==0
    cfg_od = SmConfig(od_en=True, set_base=0, set_cnt_m1=0, wrap_bot=0, wrap_top=0, jmp_base=0)
    words_od = [encode_set(0, 0)]  # SET PINS, 0 without prior SET PINDIRS, 1
    await load_and_reset_scenario(dut, iss, cfg_od, words_od, 0, [], 0, 0, 0)
    dut.en.value = 1
    for _ in range(2):
        await RisingEdge(dut.clk); await ReadOnly(); iss.step(); await FallingEdge(dut.clk)
    assert read_rtl_state(dut)["uio_oe"] == 0x01
    assert read_iss_state(iss)["uio_oe"] == 0x00

    cocotb.log.info(
        "PASS: 7 ISS bug fixes verified against RTL; 3 remaining divergences characterized."
    )


@cocotb.test()
async def test_diff_v2_features(dut):
    """Verify v2 P2/P5/P6 and 256x16 upper-bank SRAM match ISS cycle-by-cycle."""
    clock = Clock(dut.clk, 10, unit="ns")
    cocotb.start_soon(clock.start())

    init_dut_inputs(dut)
    dut.rst_n.value = 0
    await RisingEdge(dut.clk)
    await RisingEdge(dut.clk)
    dut.rst_n.value = 1
    await RisingEdge(dut.clk)
    iss = ChronoWireISS(pipeline_2stage=True)

    async def step_and_check(steps: int, label: str) -> None:
        dut.en.value = 0b01
        for cyc in range(steps):
            await RisingEdge(dut.clk)
            await ReadOnly()
            iss.step(emul_en=True)
            rtl_st = read_rtl_state(dut, sm=0)
            iss_st = read_iss_state(iss, sm=0)
            mism = diff_states(rtl_st, iss_st, ALL_FIELDS)
            if mism:
                raise AssertionError(f"v2 {label} mismatch at cycle {cyc}: {', '.join(mism)}")
            await FallingEdge(dut.clk)

    # 1. Upper-bank 256x16 SRAM execution @ addr=192 + SET JMP_BASE_LO preserves [7:5]
    cfg_hi = SmConfig(wrap_bot=192, wrap_top=195, jmp_base=192, clkdiv=0, clkdiv_frac=64)
    words_hi = [
        encode_set(4, 2),          # SET JMP_BASE_LO, 2 -> jmp_base = 194 (0xC2)
        encode_set(1, 13),         # SET X, 13
        encode_set(2, 29),         # SET Y, 29
        encode_jmp(0, 0),          # JMP 0 -> 194 (0xC2)
    ]
    await load_and_reset_scenario(dut, iss, cfg_hi, words_hi, 192, [], 0, 0, 0)
    await step_and_check(24, "sram_upper_frac_clkdiv")
    assert read_rtl_state(dut)["jmp_base"] == 194
    assert read_rtl_state(dut)["pc"] == 194

    # 2. P2 CRC_SEL_LO/HI + P5 OUT CRC, 8 (LSB-first IEEE CRC-32) + CTRL CRC_RST
    crc32_cfg = (0x04C11DB7, 0xFFFFFFFF, 0xFFFFFFFF, 32 | (1 << 6) | (1 << 7))
    cfg_c32 = SmConfig(
        wrap_bot=160, wrap_top=168, jmp_base=160, out_right=True, in_right=False, autopull=False
    )
    words_c32 = [
        encode_ctrl(2),            # CTRL CRC_RST
        encode_push_pull(True, iff=False, block=True),   # PULL BLOCK
        encode_out(7, 8),          # OUT CRC, 8
        encode_ctrl(7),            # CTRL CRC_SEL_HI
        encode_mov(1, 0, 6),       # MOV X, CRC_LO (reads [31:16])
        encode_ctrl(6),            # CTRL CRC_SEL_LO
        encode_mov(2, 0, 6),       # MOV Y, CRC_LO (reads [15:0])
        encode_ctrl(2),            # CTRL CRC_RST (clears crc_hi_sel)
        encode_jmp(0, 8),          # hold
    ]
    await load_and_reset_scenario(dut, iss, cfg_c32, words_c32, 160, [0x31], 0, 0, 0, crc_cfg=crc32_cfg)
    await step_and_check(24, "crc32_sel_hi_lo_out8")
    assert read_rtl_state(dut)["crc_hi_sel"] == 0

    # 3. P5 OUT CRC, 8 (MSB-first) + OUT CRC, 3 + OUT CRC, 16 (clamped to 8)
    ccitt_cfg = (0x1021, 0xFFFF, 0x0000, 16)
    cfg_msb = SmConfig(wrap_bot=200, wrap_top=206, jmp_base=200, out_right=False)
    words_msb = [
        encode_ctrl(2),            # CTRL CRC_RST
        encode_push_pull(True, iff=False, block=True),
        encode_out(7, 8),          # OUT CRC, 8 (MSB-first)
        encode_push_pull(True, iff=False, block=True),
        encode_out(7, 3),          # OUT CRC, 3 (sub-byte MSB-first)
        encode_out(7, 16),         # OUT CRC, 16 (clamps to 8 bits in RTL)
        encode_jmp(0, 6),
    ]
    await load_and_reset_scenario(dut, iss, cfg_msb, words_msb, 200, [0xA5, 0x5E], 0, 0, 0, crc_cfg=ccitt_cfg)
    await step_and_check(24, "crc_msb_subbyte_clamp")

    cocotb.log.info("PASS: v2 features (256x16 upper SRAM, frac clkdiv, CRC_SEL_HI/LO, OUT CRC 3/8/16) match ISS 100%!")
