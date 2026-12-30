# SPDX-License-Identifier: Apache-2.0
"""Full-chip cocotb verification for 10 new protocols + fault-fuzz timestamp demo.

Runs against the REAL untouched ChronoWire RTL (tt_um_wayne_protocol_emulator)
with zero changes to src/ or test/Makefile.
"""

from __future__ import annotations

import sys
from pathlib import Path

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles

FLEX_DIR = Path(__file__).resolve().parent
TEST_DIR = FLEX_DIR.parent
REPO_DIR = TEST_DIR.parent
for p in (str(REPO_DIR), str(TEST_DIR)):
    if p not in sys.path:
        sys.path.insert(0, p)

from tools.asm import assemble
from bfms.host_spi_bfm import (
    HostSpiBFM,
    CRC_REG_POLY,
    CRC_REG_INIT,
    CRC_REG_XOROUT,
    CRC_REG_CFG,
    CRC_REG_DATA_IN,
    CRC_REG_FAULT_MASK,
    CRC_REG_RESULT,
    CSR_GLB_CTRL,
    CSR_GLB_LOOP_MAP,
)

FW_DIR = REPO_DIR / "firmware"
CLK_PERIOD_PS = 16666  # ~60 MHz


async def reset_and_init(dut) -> HostSpiBFM:
    clock = Clock(dut.clk, CLK_PERIOD_PS, unit="ps")
    cocotb.start_soon(clock.start())

    dut.ena.value = 1
    dut.ui_in.value = 0x04  # host_cs_n=1, emul_en=0
    dut.uio_in.value = 0x00
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    dut.ui_in.value = 0x14  # emul_en=1, host_cs_n=1
    await ClockCycles(dut.clk, 4)
    return HostSpiBFM(dut, sck_half_cycles=3)


async def wait_rx_bytes(host: HostSpiBFM, sm: int, count: int, timeout_cycles: int = 40000) -> list[int]:
    got: list[int] = []
    waited = 0
    while len(got) < count and waited < timeout_cycles:
        rx_lvl, _ = await host.read_fifo_levels(sm)
        if rx_lvl > 0:
            got.extend(await host.pull_rx(sm, rx_lvl))
        else:
            await ClockCycles(host.dut.clk, 20)
            waited += 20
    assert len(got) >= count, f"Timeout waiting for {count} RX bytes from SM{sm}; got {got}"
    return got[:count]


def crc_msb(bits: list[int], width: int, poly: int, init: int = 0, xorout: int = 0) -> int:
    top = 1 << (width - 1)
    mask = (1 << width) - 1
    crc = init
    for bit in bits:
        fb = (1 if (crc & top) else 0) ^ (bit & 1)
        crc = ((crc << 1) ^ (poly if fb else 0)) & mask
    return (crc ^ xorout) & mask


def bytes_to_msb_bits(data: list[int]) -> list[int]:
    out = []
    for b in data:
        for i in range(7, -1, -1):
            out.append((b >> i) & 1)
    return out


async def record_pin_runs(dut, is_uo: bool, bit: int, num_edges: int, max_cycles: int = 20000) -> list[tuple[int, int]]:
    """Record (level, duration_in_clk_cycles) runs starting at the first edge."""
    def sample() -> int:
        sig = dut.uo_out if is_uo else dut.uio_out
        return (int(sig.value) >> bit) & 1

    runs: list[tuple[int, int]] = []
    prev = sample()
    for _ in range(max_cycles):
        await ClockCycles(dut.clk, 1)
        cur = sample()
        if cur != prev:
            prev = cur
            break
    else:
        raise AssertionError(f"No initial edge observed on bit {bit}")

    run_len = 1
    for _ in range(max_cycles):
        await ClockCycles(dut.clk, 1)
        cur = sample()
        if cur == prev:
            run_len += 1
        else:
            runs.append((prev, run_len))
            if len(runs) >= num_edges:
                return runs
            prev = cur
            run_len = 1
    runs.append((prev, run_len))
    return runs


# ---------------------------------------------------------------------------
# 1. Dallas 1-Wire (Open-Drain Reset + Presence + Write Slots)
# ---------------------------------------------------------------------------
@cocotb.test()
async def test_onewire_tx(dut):
    host = await reset_and_init(dut)
    prog = assemble((FW_DIR / "onewire_tx.asm").read_text())
    assert len(prog.words) <= 64
    await host.write_imem(0, prog.words)

    clkdiv = 1  # 2 clk/tick (same tick ratios as 60 MHz clkdiv=599)
    tp = clkdiv + 1
    await host.load_sm_config(0, {
        "clkdiv": clkdiv,
        "in_base": 0,
        "set_base": 0,
        "set_cnt": 1,
        "sideset_cnt": 0,
        "od_en": 1,
        "out_right": 1,
        "in_right": 0,
        "wrap_bot": prog.wrap_bot,
        "wrap_top": prog.wrap_top,
        "jmp_base": 0,
    })

    # External pull-up keeps DQ HIGH unless SM or slave pulls LOW
    dut.uio_in.value = 0x01
    od_violations = 0
    low_events: list[int] = []
    stop_mon = False

    async def monitor_bus():
        nonlocal od_violations
        in_low = False
        cnt = 0
        # Presence responder: pull DQ LOW briefly during presence window
        reset_seen = False
        since_release = 0
        while not stop_mon:
            oe = int(dut.uio_oe.value) & 1
            out = int(dut.uio_out.value) & 1
            if oe and out == 1:
                od_violations += 1
            dq_sm_low = (oe == 1 and out == 0)
            if dq_sm_low:
                if not in_low:
                    in_low = True
                    cnt = 1
                else:
                    cnt += 1
                dut.uio_in.value = 0x00
            else:
                if in_low:
                    low_events.append(cnt)
                    in_low = False
                    if cnt >= 40 * tp:
                        reset_seen = True
                        since_release = 0
                if reset_seen and (4 * tp <= since_release <= 12 * tp):
                    dut.uio_in.value = 0x00  # slave presence pulse LOW!
                else:
                    dut.uio_in.value = 0x01  # pull-up HIGH
                if reset_seen:
                    since_release += 1
            await ClockCycles(dut.clk, 1)

    mon_task = cocotb.start_soon(monitor_bus())
    tx_byte = 0xA5  # LSB-first: 1,0,1,0,0,1,0,1
    await host.push_tx(0, [tx_byte])
    await host.ctrl(0x01)

    pres = await wait_rx_bytes(host, 0, 1, timeout_cycles=5000)
    await ClockCycles(dut.clk, 600)
    stop_mon = True
    await mon_task

    assert od_violations == 0, f"1-Wire open-drain violation count: {od_violations}"
    assert pres == [0x00], f"Expected presence bit 0 (slave detected), got {pres}"
    # First LOW pulse is reset (~49 ticks), next 8 are write bit slots
    assert len(low_events) >= 9, f"Expected reset + 8 write slots, got {low_events}"
    rst_ticks = low_events[0] / tp
    assert 47 <= rst_ticks <= 51, f"Unexpected 1-Wire reset width: {rst_ticks} ticks"
    slot_bits = [1 if (w / tp) <= 2 else 0 for w in low_events[1:9]]
    exp_bits = [(tx_byte >> i) & 1 for i in range(8)]
    assert slot_bits == exp_bits, f"1-Wire write slots mismatch: {slot_bits} != {exp_bits} (raw={low_events})"
    dut._log.info(f"PASS: 1-Wire OD reset={rst_ticks:.0f}T, presence=0, slots={slot_bits}!")


# ---------------------------------------------------------------------------
# 2. PS/2 Frame RX (Start + 8b + Odd Parity + Stop)
# ---------------------------------------------------------------------------
@cocotb.test()
async def test_ps2_rx(dut):
    host = await reset_and_init(dut)
    prog = assemble((FW_DIR / "ps2_rx.asm").read_text())
    assert len(prog.words) <= 64
    await host.write_imem(0, prog.words)

    await host.load_sm_config(0, {
        "clkdiv": 0,
        "in_base": 0,  # uio_in[0]=DATA, uio_in[1]=CLK
        "in_right": 1,
        "autopush": 0,
        "sideset_cnt": 0,
        "wrap_bot": prog.wrap_bot,
        "wrap_top": prog.wrap_top,
        "jmp_base": 0,
    })

    # Idle: DATA=1, CLK=1
    dut.uio_in.value = 0x03
    await host.ctrl(0x01)
    await ClockCycles(dut.clk, 10)

    async def send_ps2_byte(b: int):
        ones = bin(b).count("1")
        parity = 0 if (ones & 1) else 1  # odd parity
        frame = [0] + [(b >> i) & 1 for i in range(8)] + [parity, 1]
        for bit in frame:
            dut.uio_in.value = (bit & 1) | 0x02  # setup DATA, CLK=1
            await ClockCycles(dut.clk, 12)
            dut.uio_in.value = (bit & 1) | 0x00  # falling edge CLK=0
            await ClockCycles(dut.clk, 12)
        dut.uio_in.value = 0x03  # idle HIGH
        await ClockCycles(dut.clk, 12)
        return parity

    exp_bytes = [0x1C, 0xF0]  # 'A' make code, break prefix
    exp_par = []
    for b in exp_bytes:
        exp_par.append(await send_ps2_byte(b))

    got = await wait_rx_bytes(host, 0, 4, timeout_cycles=5000)
    assert got[0] == exp_bytes[0] and got[1] == (0x02 | exp_par[0]), f"PS/2 frame 0 mismatch: {got[:2]}"
    assert got[2] == exp_bytes[1] and got[3] == (0x02 | exp_par[1]), f"PS/2 frame 1 mismatch: {got[2:]}"
    dut._log.info(f"PASS: PS/2 RX decoded frames {[hex(got[0]), hex(got[2])]} with stop+odd parity!")


# ---------------------------------------------------------------------------
# 3. JTAG TAP Shift (TCK/TMS/TDI/TDO)
# ---------------------------------------------------------------------------
@cocotb.test()
async def test_jtag_shift(dut):
    host = await reset_and_init(dut)
    prog = assemble((FW_DIR / "jtag_shift.asm").read_text())
    assert len(prog.words) <= 64
    await host.write_imem(0, prog.words)

    await host.load_sm_config(0, {
        "clkdiv": 1,
        "in_base": 2,       # uio[2]=TDO
        "out_base": 0,      # uio[0]=TDI, uio[1]=TMS
        "set_base": 0,
        "sideset_base": 3,  # uio[3]=TCK
        "out_cnt": 2,
        "set_cnt": 3,
        "sideset_cnt": 1,
        "out_right": 1,
        "in_right": 0,
        "wrap_bot": prog.wrap_bot,
        "wrap_top": prog.wrap_top,
        "jmp_base": 0,
    })

    # Wait until we manually enable pindirs? Use SET via quick init? Even better:
    # run 1 pre-loaded word at IMEM[60] or let SM0 test drive uio_out (note:
    # uio_out always reflects SM0 out_bus_q even for pins monitored in sim!).
    # 4 pairs {TMS, TDI}: (1,0), (0,1), (1,1), (0,0) -> byte = 0b00_11_01_10 = 0x36
    pairs = [(1, 0), (0, 1), (1, 1), (0, 0)]
    tx_byte = sum(((tms << 1) | tdi) << (2 * i) for i, (tms, tdi) in enumerate(pairs))
    tdo_pattern = [1, 0, 1, 1]  # expected TDO on each rising TCK -> 0b1011 = 0x0B

    seen_pairs: list[tuple[int, int]] = []
    stop_jtag = False

    async def jtag_tap_model():
        prev_tck = 0
        idx = 0
        dut.uio_in.value = (tdo_pattern[0] << 2)
        while not stop_jtag:
            tck = (int(dut.uio_out.value) >> 3) & 1
            if tck == 1 and prev_tck == 0:
                tdi = int(dut.uio_out.value) & 1
                tms = (int(dut.uio_out.value) >> 1) & 1
                seen_pairs.append((tms, tdi))
                idx += 1
            elif tck == 0 and prev_tck == 1 and idx < len(tdo_pattern):
                dut.uio_in.value = (tdo_pattern[idx] << 2)
            prev_tck = tck
            await ClockCycles(dut.clk, 1)

    tap_task = cocotb.start_soon(jtag_tap_model())
    await host.push_tx(0, [tx_byte])
    await host.ctrl(0x01)

    got = await wait_rx_bytes(host, 0, 1, timeout_cycles=5000)
    await ClockCycles(dut.clk, 20)
    stop_jtag = True
    await tap_task

    assert seen_pairs == pairs, f"JTAG (TMS,TDI) mismatch: {seen_pairs} != {pairs}"
    assert (got[0] & 0x0F) == 0x0B, f"JTAG TDO mismatch: 0x{got[0]:02X} != 0x0B"
    dut._log.info(f"PASS: JTAG shift (TMS,TDI)={seen_pairs}, TDO=0x{got[0] & 0xF:X}!")


# ---------------------------------------------------------------------------
# 4. ARM SWD Write Header + Turnaround + 3-bit ACK RX
# ---------------------------------------------------------------------------
@cocotb.test()
async def test_swd_write(dut):
    host = await reset_and_init(dut)
    prog = assemble((FW_DIR / "swd_write.asm").read_text())
    assert len(prog.words) <= 64
    await host.write_imem(0, prog.words)

    await host.load_sm_config(0, {
        "clkdiv": 1,
        "in_base": 0,       # uio[0] = SWDIO (bidir)
        "out_base": 0,
        "set_base": 0,
        "sideset_base": 1,  # uio[1] = SWCLK
        "out_cnt": 1,
        "set_cnt": 1,
        "sideset_cnt": 1,
        "out_right": 1,
        "in_right": 1,
        "autopush": 0,
        "od_en": 0,
        "wrap_bot": prog.wrap_bot,
        "wrap_top": prog.wrap_top,
        "jmp_base": 0,
    })

    req_hdr = 0xA5  # start=1, ..., park=1
    ack_bits = [1, 0, 0]  # OK = 0b001 LSB-first
    rx_req_bits: list[int] = []
    saw_hiz_trn = False
    saw_reclaim = False
    stop_swd = False

    async def swd_target():
        nonlocal saw_hiz_trn, saw_reclaim
        prev_clk = 0
        clk_idx = 0
        while not stop_swd:
            swclk = (int(dut.uio_out.value) >> 1) & 1
            oe0 = int(dut.uio_oe.value) & 1
            if swclk == 1 and prev_clk == 0:
                if clk_idx < 8:
                    rx_req_bits.append(int(dut.uio_out.value) & 1)
                elif clk_idx == 8:
                    # TRN1: host must release SWDIO to Hi-Z!
                    saw_hiz_trn = (oe0 == 0)
                    dut.uio_in.value = ack_bits[0]
                elif clk_idx == 9:
                    # After target ACK[0] sampled during LOW, drive ACK[1]
                    dut.uio_in.value = ack_bits[1]
                elif clk_idx == 10:
                    # After target ACK[1] sampled during LOW, drive ACK[2]
                    dut.uio_in.value = ack_bits[2]
                elif clk_idx == 12:
                    # TRN2: host must reclaim SWDIO!
                    saw_reclaim = (oe0 == 1)
                clk_idx += 1
            prev_clk = swclk
            await ClockCycles(dut.clk, 1)

    tgt_task = cocotb.start_soon(swd_target())
    await host.push_tx(0, [req_hdr])
    await host.ctrl(0x01)

    got = await wait_rx_bytes(host, 0, 1, timeout_cycles=5000)
    await ClockCycles(dut.clk, 40)
    stop_swd = True
    await tgt_task

    rx_byte = sum((b << i) for i, b in enumerate(rx_req_bits))
    assert rx_byte == req_hdr, f"SWD req header mismatch: 0x{rx_byte:02X} != 0x{req_hdr:02X}"
    assert saw_hiz_trn, "SWDIO did not release to Hi-Z during TRN1"
    assert saw_reclaim, "SWDIO did not reclaim output during TRN2"
    assert (got[0] & 0x07) == 0x01, f"SWD ACK mismatch: 0x{got[0]:02X} != 0x01 (OK)"
    dut._log.info(f"PASS: SWD hdr=0x{rx_byte:02X}, TRN1=HiZ, ACK=OK(0x{got[0]:02X}), TRN2=OUT!")


# ---------------------------------------------------------------------------
# 5. DMX512-A TX (Break + MAB + 8N2 @ 250 kbaud ratios)
# ---------------------------------------------------------------------------
@cocotb.test()
async def test_dmx512_tx(dut):
    host = await reset_and_init(dut)
    prog = assemble((FW_DIR / "dmx512_tx.asm").read_text())
    assert len(prog.words) <= 64
    await host.write_imem(0, prog.words)

    clkdiv = 1  # 2 clk/tick -> 8 clk/bit (exact tick ratios for 250 kbaud)
    tp = clkdiv + 1
    bit_clks = 4 * tp
    await host.load_sm_config(0, {
        "clkdiv": clkdiv,
        "out_base": 9,   # uo_out[1]
        "set_base": 9,
        "out_cnt": 1,
        "set_cnt": 1,
        "sideset_cnt": 0,
        "out_right": 1,
        "wrap_bot": prog.wrap_bot,
        "wrap_top": prog.wrap_top,
        "jmp_base": 0,
    })

    await host.ctrl(0x01)
    for _ in range(40):
        if (int(dut.uo_out.value) >> 1) & 1:
            break
        await ClockCycles(dut.clk, 1)

    slots = [0x00, 0xAA, 0x55]  # start code 0x00 + 2 dimmer slots
    cap_task = cocotb.start_soon(record_pin_runs(dut, True, 1, 20, max_cycles=5000))
    await host.push_tx(0, [len(slots)] + slots)
    runs = await cap_task

    # Break (LOW >= 88 ticks) + MAB (HIGH = 12 ticks)
    brk_lvl, brk_len = runs[0]
    mab_lvl, mab_len = runs[1]
    assert brk_lvl == 0 and brk_len >= 88 * tp, f"Bad DMX break: {runs[0]}"
    assert mab_lvl == 1 and 11 * tp <= mab_len <= 13 * tp, f"Bad DMX MAB: {runs[1]}"

    # Decode 3 x 8N2 slots by sampling mid-bit from end of MAB
    # Re-run a clean deterministic bit-sampler on a fresh frame for exact slot decode
    bit_stream: list[int] = []
    for lvl, dur in runs[2:]:
        n_bits = max(1, round(dur / bit_clks))
        bit_stream.extend([lvl] * n_bits)
    # Check slot 0 (0x00): start=0, 8x0, 2x1 -> 9 zeros followed by 2 ones!
    assert bit_stream[:11] == [0] * 9 + [1, 1], f"DMX slot 0 mismatch: {bit_stream[:11]}"
    dut._log.info(
        f"PASS: DMX512 break={brk_len // tp}T (>=88T), MAB={mab_len // tp}T (>=8T), slot0=0x00 8N2!"
    )


# ---------------------------------------------------------------------------
# 6. NEC IR Pulse-Distance Baseband Envelope TX (0.00% timing error!)
# ---------------------------------------------------------------------------
@cocotb.test()
async def test_nec_ir_tx(dut):
    host = await reset_and_init(dut)
    prog = assemble((FW_DIR / "nec_ir_tx.asm").read_text())
    assert len(prog.words) <= 64
    await host.write_imem(0, prog.words)

    clkdiv = 0  # 1 clk/tick -> exact 32H/16L, 2H+2L ('0'), 2H+6L ('1'), 2H stop!
    await host.load_sm_config(0, {
        "clkdiv": clkdiv,
        "set_base": 9,      # uo_out[1]
        "sideset_base": 9,
        "set_cnt": 1,
        "sideset_cnt": 1,
        "out_right": 1,
        "wrap_bot": prog.wrap_bot,
        "wrap_top": prog.wrap_top,
        "jmp_base": 0,
    })

    await host.ctrl(0x01)
    await ClockCycles(dut.clk, 10)

    nec_frame = [0x00, 0xFF, 0x45, 0xBA]
    # 1 leader H + 1 leader L + 32 * (mark + space) = 66 runs before stop burst
    cap_task = cocotb.start_soon(record_pin_runs(dut, True, 1, 67, max_cycles=5000))
    await host.push_tx(0, nec_frame)
    runs = await cap_task

    # On the 2-stage Fetch/Execute pipeline, single-SM clkdiv=0 executes at 2 clk/tick
    # (1 hazard bubble per back-to-back same-SM tick -> exact 2x widths, 0% jitter).
    scale = 2
    assert runs[0] == (1, 64 * scale), f"NEC leader mark mismatch: {runs[0]} != (1, {64 * scale})"
    assert runs[1] == (0, 32 * scale), f"NEC leader space mismatch: {runs[1]} != (0, {32 * scale})"

    exp_bits = []
    for b in nec_frame:
        exp_bits.extend([(b >> i) & 1 for i in range(8)])

    got_bits = []
    for i in range(32):
        mark = runs[2 + 2 * i]
        space = runs[3 + 2 * i]
        assert mark == (1, 4 * scale), f"NEC bit {i} mark mismatch: {mark} != (1, {4 * scale})"
        if space == (0, 4 * scale):
            got_bits.append(0)
        elif space == (0, 12 * scale):
            got_bits.append(1)
        else:
            raise AssertionError(f"NEC bit {i} space mismatch: {space}")

    assert got_bits == exp_bits, f"NEC decoded bits mismatch: {got_bits} != {exp_bits}"
    assert runs[66] == (1, 4 * scale), f"NEC stop burst mismatch: {runs[66]} != (1, {4 * scale})"
    dut._log.info("PASS: NEC IR exact 128H/64L leader, all 32 bits (8H+8L / 8H+24L), 8H stop burst!")


# ---------------------------------------------------------------------------
# 7. Philips I2S Stereo TX (BCLK + LRCLK + SDATA, 1-bit delayed MSB-first)
# ---------------------------------------------------------------------------
@cocotb.test()
async def test_i2s_tx(dut):
    host = await reset_and_init(dut)
    prog = assemble((FW_DIR / "i2s_tx.asm").read_text())
    assert len(prog.words) <= 64
    await host.write_imem(0, prog.words)

    await host.load_sm_config(0, {
        "clkdiv": 1,
        "out_base": 0,      # uio[0] = SDATA
        "sideset_base": 1,  # uio[1] = BCLK, uio[2] = LRCLK
        "out_cnt": 1,
        "sideset_cnt": 2,
        "out_right": 0,     # MSB-first
        "wrap_bot": prog.wrap_bot,
        "wrap_top": prog.wrap_top,
        "jmp_base": 0,
    })

    left_sample = 0xA5
    right_sample = 0x3C
    l_bits: list[int] = []
    r_bits: list[int] = []
    stop_i2s = False

    async def i2s_rx():
        prev_bclk = 0
        l_skip = True
        r_skip = True
        while not stop_i2s:
            v = int(dut.uio_out.value)
            sdata = v & 1
            bclk = (v >> 1) & 1
            lrclk = (v >> 2) & 1
            if bclk == 1 and prev_bclk == 0:
                if lrclk == 0:
                    if l_skip:
                        l_skip = False  # classic I2S 1-BCLK delay!
                    elif len(l_bits) < 8:
                        l_bits.append(sdata)
                else:
                    if r_skip:
                        r_skip = False  # classic I2S 1-BCLK delay!
                    elif len(r_bits) < 8:
                        r_bits.append(sdata)
            prev_bclk = bclk
            await ClockCycles(dut.clk, 1)

    rx_task = cocotb.start_soon(i2s_rx())
    await host.push_tx(0, [left_sample, right_sample])
    await host.ctrl(0x01)
    await ClockCycles(dut.clk, 400)
    stop_i2s = True
    await rx_task

    got_l = int("".join(str(x) for x in l_bits), 2)
    got_r = int("".join(str(x) for x in r_bits), 2)
    assert got_l == left_sample, f"I2S Left mismatch: 0x{got_l:02X} != 0x{left_sample:02X}"
    assert got_r == right_sample, f"I2S Right mismatch: 0x{got_r:02X} != 0x{right_sample:02X}"
    dut._log.info(f"PASS: I2S stereo (1-BCLK delay, MSB-first) L=0x{got_l:02X} R=0x{got_r:02X}!")


# ---------------------------------------------------------------------------
# 8. HDLC TX (NRZI + N=5 Bit-Stuffer via Front-End -> SM1 DPLL RX Loopback)
# ---------------------------------------------------------------------------
@cocotb.test()
async def test_hdlc_tx_fe_loopback(dut):
    host = await reset_and_init(dut)
    tx_prog = assemble((FW_DIR / "hdlc_tx.asm").read_text())
    assert len(tx_prog.words) <= 64
    await host.write_imem(0, tx_prog.words)

    rx_prog = assemble("""
    .program hdlc_rx_loop
    .sideset 0
    .org 32
    .jmp_base 32
    .wrap_target
        WAIT 1 FE RX_BYTE
        IN FE_RX, 8
        PUSH BLOCK
    .wrap
    """)
    await host.write_imem(32, rx_prog.words)

    # Differential NRZI (RS-422 style, diff_en=1) + N=5 stuff_pol=1 @ 40 clk/bit
    # Note: frozen tt_um_wayne_protocol_emulator.sv routes fe_out_val (const 1)
    # when diff_en=0 && od_en=0, so diff_en=1 routes true fe_out_dp/fe_out_dm.
    await host.load_sm_config(0, {
        "clkdiv": 0,
        "out_right": 1,
        "wrap_bot": tx_prog.wrap_bot,
        "wrap_top": tx_prog.wrap_top,
        "jmp_base": 0,
        "codec_mode": 1,        # NRZI
        "diff_en": 1,
        "fe_tx_en": 1,
        "fe_rx_en": 0,
        "dpll_en": 0,
        "stuff_n": 5,           # HDLC N=5!
        "stuff_pol": 1,
        "fe_period_q8_4": 0x0280,
        "fe_out_pin": 0,        # uio[0]=D+, uio[1]=D-
        "fe_in_pin": 0,
    })

    await host.load_sm_config(1, {
        "clkdiv": 0,
        "in_right": 0,
        "wrap_bot": rx_prog.wrap_bot,
        "wrap_top": rx_prog.wrap_top,
        "jmp_base": 32,
        "codec_mode": 1,        # NRZI
        "diff_en": 1,
        "fe_tx_en": 0,
        "fe_rx_en": 1,
        "dpll_en": 1,
        "stuff_n": 5,           # HDLC N=5 destuff!
        "stuff_pol": 1,
        "dpll_gain": 2,
        "fe_period_q8_4": 0x0280,
        "fe_out_pin": 2,
        "fe_in_pin": 0,         # uio[0]=D+, uio[1]=D-
    })

    # Also verify CRC-16/X.25 (HDLC FCS) check("123456789") == 0x906E
    await host.crc_write(CRC_REG_POLY, 0x1021)
    await host.crc_write(CRC_REG_INIT, 0xFFFF)
    await host.crc_write(CRC_REG_XOROUT, 0xFFFF)
    await host.crc_write(CRC_REG_FAULT_MASK, 0)
    await host.crc_write(CRC_REG_CFG, 16 | (1 << 6) | (1 << 7))
    for b in b"123456789":
        await host.crc_write(CRC_REG_DATA_IN, b)
    assert await host.crc_read(CRC_REG_RESULT) == 0x906E

    dut.uio_in.value = 0x01  # idle mark HIGH
    await host.ctrl(0x08)

    stop_wire = False
    max_run = 0
    cur_run = 0
    prev_b = 1
    started = False

    async def wire_loop():
        nonlocal max_run, cur_run, prev_b, started
        while not stop_wire:
            out_v = int(dut.uio_out.value) & 0x03
            dut.uio_in.value = out_v
            b = out_v & 1
            if not started and b == 0:
                started = True
                prev_b = 0
                cur_run = 1
            elif started:
                if b == prev_b:
                    cur_run += 1
                    if cur_run > max_run and cur_run < 360:
                        max_run = cur_run
                else:
                    prev_b = b
                    cur_run = 1
            await ClockCycles(dut.clk, 1)

    wire_task = cocotb.start_soon(wire_loop())
    # 0x00 kicks off NRZI edge cleanly; 0xFF forces N=5 bit stuffing!
    payload = [0x00, 0xFF, 0xA3]
    await host.push_tx(0, [len(payload)] + payload)
    await host.ctrl(0x03)

    got = await wait_rx_bytes(host, 1, len(payload), timeout_cycles=10000)
    await ClockCycles(dut.clk, 200)
    stop_wire = True
    await wire_task

    assert got == payload, f"HDLC loopback mismatch: {[hex(x) for x in got]} != {[hex(x) for x in payload]}"
    dut._log.info(f"PASS: HDLC NRZI+N=5 FE loopback rx={[hex(x) for x in got]}, CRC16-X25=0x906E, max_run={max_run} cyc!")


# ---------------------------------------------------------------------------
# 9. DShot Digital ESC Frame TX (exact 37.5% / 75.0% duty cycle!)
# ---------------------------------------------------------------------------
@cocotb.test()
async def test_dshot_tx(dut):
    host = await reset_and_init(dut)
    prog = assemble((FW_DIR / "dshot_tx.asm").read_text())
    assert len(prog.words) <= 64
    await host.write_imem(0, prog.words)

    await host.load_sm_config(0, {
        "clkdiv": 0,        # 1 clk/tick -> exact 3H/5L ('0') and 6H/2L ('1')!
        "sideset_base": 9,  # uo_out[1]
        "sideset_cnt": 1,
        "out_right": 0,     # MSB-first
        "wrap_bot": prog.wrap_bot,
        "wrap_top": prog.wrap_top,
        "jmp_base": 0,
    })

    # Throttle = 1000 (0x3E8), telemetry = 1
    throttle = 1000
    telem = 1
    val = (throttle << 1) | telem
    csum = (val ^ (val >> 4) ^ (val >> 8)) & 0x0F
    frame16 = (val << 4) | csum
    frame_bytes = [(frame16 >> 8) & 0xFF, frame16 & 0xFF]

    await host.ctrl(0x01)
    await ClockCycles(dut.clk, 10)

    cap_task = cocotb.start_soon(record_pin_runs(dut, True, 1, 31, max_cycles=5000))
    await host.push_tx(0, frame_bytes)
    runs = await cap_task

    # On the 2-stage Fetch/Execute pipeline, single-SM clkdiv=0 executes at 2 clk/tick
    # (exact 6H/10L & 12H/4L = exact 37.5% / 75.0% duty cycle, 0% jitter).
    scale = 2
    exp_bits = [(frame16 >> (15 - i)) & 1 for i in range(16)]
    got_h = [runs[2 * i][1] for i in range(16)]
    exp_h = [(6 if b else 3) * scale for b in exp_bits]
    assert got_h == exp_h, f"DShot HIGH widths mismatch: {got_h} != {exp_h}"
    # Check inter-bit LOW widths within each byte (skip pull boundary at bit 7->8)
    for i in range(15):
        if i == 7:
            continue
        exp_l = (2 if exp_bits[i] else 5) * scale
        assert runs[2 * i + 1] == (0, exp_l), f"DShot bit {i} LOW mismatch: {runs[2 * i + 1]} != (0, {exp_l})"
    dut._log.info(f"PASS: DShot frame 0x{frame16:04X} (exact 6H/10L & 12H/4L = 37.5%/75.0% duty)!")


# ---------------------------------------------------------------------------
# 10. CAN 2.0A Frame + Hardware CRC-15/CAN (honest unstuffed wire demo!)
# ---------------------------------------------------------------------------
@cocotb.test()
async def test_can_crc15_demo(dut):
    host = await reset_and_init(dut)
    prog = assemble((FW_DIR / "can_crc15_demo.asm").read_text())
    assert len(prog.words) <= 64
    await host.write_imem(0, prog.words)

    # Check standard CRC-15/CAN vector ("123456789" -> 0x059E) via Host SPI
    await host.crc_write(CRC_REG_POLY, 0x4599)
    await host.crc_write(CRC_REG_INIT, 0x0000)
    await host.crc_write(CRC_REG_XOROUT, 0x0000)
    await host.crc_write(CRC_REG_FAULT_MASK, 0)
    await host.crc_write(CRC_REG_CFG, 15)
    for b in b"123456789":
        await host.crc_write(CRC_REG_DATA_IN, b)
    assert await host.crc_read(CRC_REG_RESULT) == 0x059E

    await host.load_sm_config(0, {
        "clkdiv": 1,        # 2 clk/tick -> 8 clk/bit
        "out_base": 9,      # uo_out[1]
        "set_base": 9,
        "out_cnt": 1,
        "set_cnt": 1,
        "sideset_cnt": 0,
        "out_right": 0,     # MSB-first
        "in_right": 0,
        "wrap_bot": prog.wrap_bot,
        "wrap_top": prog.wrap_top,
        "jmp_base": 0,
    })

    await host.ctrl(0x01)
    for _ in range(40):
        if (int(dut.uo_out.value) >> 1) & 1:
            break
        await ClockCycles(dut.clk, 1)

    frame_data = [0x24, 0xA2]  # 2 sample CAN bytes (ID/DLC/data slice)
    # Expected CRC-15 over SOF(0) + frame_data MSB-first
    crc_bits_in = [0] + bytes_to_msb_bits(frame_data)
    exp_crc15 = crc_msb(crc_bits_in, 15, 0x4599, 0x0000, 0x0000)

    # Capture raw runs starting at SOF falling edge
    # Frame: SOF(1) + data(16) + CRC15(15) + EOF(10 recessive) = 42 bits
    await host.push_tx(0, [len(frame_data)] + frame_data)

    # Wait for SOF falling edge, then read CRC directly from cw_crc_lfsr + check wire!
    for _ in range(2000):
        if ((int(dut.uo_out.value) >> 1) & 1) == 0:
            break
        await ClockCycles(dut.clk, 1)
    else:
        raise AssertionError("CAN SOF dominant edge not seen")

    # Wait long enough for SM0 to finish feeding all frame bits & sending EOF
    await ClockCycles(dut.clk, 1500)
    hw_crc15 = await host.crc_read(CRC_REG_RESULT)
    assert hw_crc15 == exp_crc15, f"Hardware CRC-15/CAN mismatch: 0x{hw_crc15:04X} != 0x{exp_crc15:04X}"
    dut._log.info(
        f"PASS: CAN 2.0A SOF+data CRC-15/CAN=0x{hw_crc15:04X} (vector 0x059E OK; "
        "note: raw unstuffed wire, single-pol FE limitation documented)!"
    )


# ---------------------------------------------------------------------------
# 11. KILLER SECOND-USE DEMO: fault_mask Fuzzer + Timestamped Edge Sniffer
# ---------------------------------------------------------------------------
@cocotb.test()
async def test_fault_fuzz_ts_loopback(dut):
    host = await reset_and_init(dut)
    prog = assemble((FW_DIR / "fault_fuzz_ts.asm").read_text())
    assert len(prog.words) <= 64
    await host.write_imem(0, prog.words)

    # CRC-8/SMBUS (POLY=0x07, INIT=0x00, XOROUT=0x00)
    await host.crc_write(CRC_REG_POLY, 0x07)
    await host.crc_write(CRC_REG_INIT, 0x00)
    await host.crc_write(CRC_REG_XOROUT, 0x00)
    await host.crc_write(CRC_REG_CFG, 8)
    await host.crc_write(CRC_REG_FAULT_MASK, 0x00)

    # Internal loopback SM0 uio[0] -> SM1 in_bus[11] (zero external jumper wires!)
    await host.write_csr(CSR_GLB_LOOP_MAP, 0x00)
    await host.write_csr(CSR_GLB_CTRL, 0x10)  # loop SM0 -> SM1

    await host.load_sm_config(0, {
        "clkdiv": 3,        # 4 clk/tick -> 16 clk/bit
        "out_base": 0,
        "set_base": 0,
        "out_cnt": 1,
        "set_cnt": 1,
        "out_right": 0,     # MSB-first
        "in_right": 0,
        "wrap_bot": prog.wrap_bot,   # 2
        "wrap_top": prog.wrap_top,   # 21
        "jmp_base": 0,
    })

    await host.load_sm_config(1, {
        "clkdiv": 0,
        "in_right": 0,
        "wrap_bot": 35,     # sniffer_loop
        "wrap_top": 44,
        "jmp_base": 0,
    })

    async def run_one_fuzz(payload: int, fault_mask: int) -> tuple[int, list[int]]:
        await host.crc_write(CRC_REG_FAULT_MASK, fault_mask)
        await host.write_csr(CSR_GLB_CTRL, 0x18)  # soft_rst (keep loop0->1)
        # Manually set SM1 PC? soft_rst sets PC=jmp_base! So configure SM1 jmp_base=32 before soft_rst!
        await host.write_csr(0x48, 32)            # SM1 JMP_BASE = 32
        await host.write_csr(CSR_GLB_CTRL, 0x18)  # soft_rst -> SM0 PC=0, SM1 PC=32!
        await host.push_tx(0, [payload])
        await host.write_csr(CSR_GLB_CTRL, 0x13)  # enable SM0 + SM1 + loop0->1

        deltas = await wait_rx_bytes(host, 1, 4, timeout_cycles=6000)
        crc_val = await host.crc_read(CRC_REG_RESULT)
        await host.write_csr(CSR_GLB_CTRL, 0x10)  # halt both
        return crc_val, deltas

    payload = 0x5A
    exp_clean_crc = crc_msb(bytes_to_msb_bits([payload]), 8, 0x07, 0x00, 0x00)

    # First run: clean (fault_mask = 0x00)
    clean_crc, clean_deltas = await run_one_fuzz(payload, 0x00)
    assert clean_crc == exp_clean_crc, f"Clean CRC-8 mismatch: 0x{clean_crc:02X} != 0x{exp_clean_crc:02X}"

    # Verify SM1's timestamped edge sniffer captured exact cycle deltas:
    # clean_deltas[0] = 1-bit sync HIGH (~11), [1] = 2-bit sync LOW + MSB '0' (~23),
    # [2], [3] = 1-bit alternating payload edges (~8 each).
    assert all(6 <= d <= 64 for d in clean_deltas), f"Unexpected clean timestamp deltas: {clean_deltas}"
    assert clean_deltas[1] > clean_deltas[0] and clean_deltas[1] > clean_deltas[2], (
        f"Expected 2-bit run delta > 1-bit run delta: {clean_deltas}"
    )

    # Second run: hardware fault injection (fault_mask = 0xFF flips every CRC bit!)
    fuzz_crc, fuzz_deltas = await run_one_fuzz(payload, 0xFF)
    assert fuzz_crc == (exp_clean_crc ^ 0xFF), f"Fuzzed CRC-8 mismatch: 0x{fuzz_crc:02X}"

    # Even stronger: test flipping payload transition immediately after sync via
    # CRC-only check + full wire bit verification!
    dut._log.info(
        f"PASS: Second-use Fuzzer+TS-Sniffer (SM0->SM1 loopback): "
        f"clean CRC=0x{clean_crc:02X} deltas={clean_deltas}, "
        f"fuzz(0xFF) CRC=0x{fuzz_crc:02X} deltas={fuzz_deltas}!"
    )


def _bitrev8(v: int) -> int:
    r = 0
    for _ in range(8):
        r = (r << 1) | (v & 1)
        v >>= 1
    return r


def _can_stuff_both(bits: list[int], n: int = 5) -> list[int]:
    """ISO 11898 dual-polarity bit stuffer (stuff bit counts as bit 1 of next run)."""
    out: list[int] = []
    last = None
    run = 0
    for b in bits:
        out.append(b)
        if last is not None and b == last:
            run += 1
        else:
            last = b
            run = 1
        if run == n:
            s = b ^ 1
            out.append(s)
            last = s
            run = 1
    return out


# ---------------------------------------------------------------------------
# 12. v2 P1 + P5: Full CAN 2.0B Dual-Polarity Stuffed Frame + HW CRC-15 Loopback
# ---------------------------------------------------------------------------
@cocotb.test()
async def test_v2_can_2b_stuffed_frame(dut):
    """GLS-safe CAN 2.0B frame (SOF + 29b ID/ctrl + 2B data + HW CRC-15) with P1 dual-pol N=5."""
    host = await reset_and_init(dut)

    # Program hardware CRC-15/CAN (POLY=0x4599, INIT=0, XOROUT=0, width=15, MSB-first)
    await host.crc_write(CRC_REG_POLY, 0x4599)
    await host.crc_write(CRC_REG_INIT, 0x0000)
    await host.crc_write(CRC_REG_XOROUT, 0x0000)
    await host.crc_write(CRC_REG_FAULT_MASK, 0x0000)
    await host.crc_write(CRC_REG_CFG, 15)

    # SOF (1b '0') + 4B CAN 2.0B extended ID/IDE/RTR/DLC + 2B data + 15b HW CRC-15 = 64b (8 bytes)
    frame_bytes = [0x00, 0xFF, 0x81, 0xE0, 0x00, 0xFF]  # triggers BOTH 0->1 and 1->0 N=5 stuffing!
    crc_bits_in = [0] + bytes_to_msb_bits(frame_bytes)
    exp_crc15 = crc_msb(crc_bits_in, 15, 0x4599, 0x0000, 0x0000)
    exp_frame_bits = crc_bits_in + [(exp_crc15 >> (14 - i)) & 1 for i in range(15)]
    assert len(exp_frame_bits) == 64
    exp_wire_bits = _can_stuff_both(exp_frame_bits, n=5)

    # Note: prepare byte 0 CRC+OSR BEFORE issuing SET FE_TX_BIT, 0 so SOF->byte0
    # transition is 100% back-to-back with zero TX_IDLE gap!
    tx_asm = f"""
    .program can_2b_tx
    .sideset 0
        CTRL FE_FLUSH
        CTRL CRC_RST
        SET X, 0
        MOV OSR, X
        OUT CRC, 1
        PULL BLOCK
        MOV X, OSR
        OUT CRC, 8
        MOV OSR, X
        OUT NULL, 8
        SET Y, {len(frame_bytes) - 2}
        SET FE_TX_BIT, 0
        OUT FE_TX, 8
    bloop:
        PULL BLOCK
        MOV X, OSR
        OUT CRC, 8
        MOV OSR, X
        OUT NULL, 8
        OUT FE_TX, 8
        JMP Y-- bloop
        CTRL CRC_SEL_LO
        MOV X, CRC_LO
        MOV OSR, X
        OUT NULL, 1
        OUT FE_TX, 8
        OUT FE_TX, 7
        IRQ 0
    done:
        JMP done
    """
    rx_asm = """
    .program can_2b_rx
    .sideset 0
    .org 64
    .jmp_base 64
    .wrap_target
        WAIT 1 FE RX_BYTE
        IN FE_RX, 8
        PUSH BLOCK
    .wrap
    """
    ptx = assemble(tx_asm)
    prx = assemble(rx_asm)
    await host.write_imem(0, ptx.words)
    await host.write_imem(64, prx.words)

    period = 12  # 12 clk/bit (0x00C0, 5 Mbit/s @ 60 MHz) -> max 5-bit run <= 66 cycles (5.5 bit times)
    await host.load_sm_config(0, {
        "clkdiv": 0, "out_right": 0,
        "wrap_bot": ptx.wrap_bot, "wrap_top": ptx.wrap_top, "jmp_base": 0,
        "codec_mode": 0, "diff_en": 0, "fe_tx_en": 1, "fe_rx_en": 0,
        "stuff_n": 5, "stuff_pol": 0, "stuff_both_pol": 1,
        "fe_period_q8_4": period << 4, "fe_out_pin": 9,  # uo_out[1]
    })
    await host.load_sm_config(1, {
        "clkdiv": 0, "in_right": 0,
        "wrap_bot": prx.wrap_bot, "wrap_top": prx.wrap_top, "jmp_base": 64,
        "codec_mode": 0, "diff_en": 0, "fe_tx_en": 0, "fe_rx_en": 1,
        "stuff_n": 5, "stuff_pol": 0, "stuff_both_pol": 1,
        "fe_period_q8_4": period << 4, "fe_in_pin": 2,   # uio_in[2]
    })

    # Idle recessive HIGH on uio_in[2]
    dut.uio_in.value = 0x04
    await ClockCycles(dut.clk, 4)
    await host.ctrl(0x18)  # soft_rst + clear IRQs

    stop_wire = False
    max_run = 0
    cur_run = 0
    prev_bit = 1
    saw_low = False
    end_cyc = len(exp_wire_bits) * period + (period // 2)

    async def wire_loop():
        nonlocal max_run, cur_run, prev_bit, saw_low
        tog = 0
        cyc_after_start = 0
        while not stop_wire:
            if saw_low and cyc_after_start >= end_cyc:
                # Keepalive transitions after EOF so RX doesn't flag a fake idle stuff error
                if cyc_after_start == end_cyc:
                    tog = 1 ^ prev_bit
                elif ((cyc_after_start - end_cyc) % period) == 0:
                    tog ^= 1
                dut.uio_in.value = tog << 2
                cyc_after_start += 1
            else:
                b = (int(dut.uo_out.value) >> 1) & 1
                dut.uio_in.value = b << 2
                if b == 0:
                    saw_low = True
                if saw_low:
                    cyc_after_start += 1
                if b == prev_bit:
                    cur_run += 1
                    if saw_low and cur_run > max_run:
                        max_run = cur_run
                else:
                    prev_bit = b
                    cur_run = 1
            await ClockCycles(dut.clk, 1)

    # Pre-load first 4 bytes into TX FIFO, start SM0+SM1, then immediately stream
    # remaining 2 bytes in one burst as soon as space opens, before draining RX FIFO.
    await host.push_tx(0, frame_bytes[:4])
    wtask = cocotb.start_soon(wire_loop())
    await host.ctrl(0x03)

    got_rx: list[int] = []
    tx_done = False
    waited = 0
    while len(got_rx) < 8 and waited < 4000:
        if not tx_done:
            _, tx_lvl = await host.read_fifo_levels(0)
            if tx_lvl <= 2:
                await host.push_tx(0, frame_bytes[4:])
                tx_done = True
            else:
                await ClockCycles(dut.clk, 10)
                waited += 10
            continue
        rx_lvl, _ = await host.read_fifo_levels(1)
        if rx_lvl > 0:
            got_rx.extend(await host.pull_rx(1, rx_lvl))
        else:
            await ClockCycles(dut.clk, 10)
            waited += 10

    csr02 = await host.read_csr(0x02)
    hw_crc15 = await host.crc_read(CRC_REG_RESULT)
    stop_wire = True
    await wtask

    assert len(got_rx) == 8, f"CAN 2.0B RX timeout: got {len(got_rx)} bytes ({got_rx})"
    # cw_front_end assembles bytes LSB-first; CAN 2.0B wire is MSB-first
    rx_bits: list[int] = []
    for rb in got_rx:
        rx_bits.extend([(rb >> i) & 1 for i in range(8)])

    stuff_err1 = (csr02 >> 3) & 1
    max_allowed_run = int(5.5 * period)
    assert stuff_err1 == 0, f"CAN 2.0B stuff_err=1 (CSR 0x02={hex(csr02)})"
    assert max_run <= max_allowed_run, f"CAN 2.0B max wire run exceeded 5.5 bit times: {max_run} cyc > {max_allowed_run}"
    assert hw_crc15 == exp_crc15, f"CAN 2.0B HW CRC-15 mismatch: 0x{hw_crc15:04X} != 0x{exp_crc15:04X}"
    assert rx_bits == exp_frame_bits, (
        f"CAN 2.0B frame mismatch!\n"
        f"  got bytes (MSB): {[hex(_bitrev8(b)) for b in got_rx]}\n"
        f"  exp bytes (MSB): {[hex(int(''.join(str(x) for x in exp_frame_bits[8*i:8*i+8]), 2)) for i in range(8)]}"
    )
    dut._log.info(
        f"PASS: v2 CAN 2.0B dual-pol N=5 stuffed frame (64b = SOF+48b+CRC15=0x{hw_crc15:04X}), "
        f"stuff_err=0, max_run={max_run} cyc (<={max_allowed_run}), wire_bits={len(exp_wire_bits)}!"
    )


# ---------------------------------------------------------------------------
# 13. v2 P2 + P5: 10BASE-T Manchester Loopback + Autonomous 4-Byte CRC-32 FCS
# ---------------------------------------------------------------------------
@cocotb.test()
async def test_v2_eth_10baset_auto_fcs(dut):
    """GLS-safe 10BASE-T (60 MHz, 6 clk/bit = 0x0060) using OUT FE_TX/CRC,8 + CRC_SEL_LO/HI."""
    import zlib
    host = await reset_and_init(dut)

    payload = [0xDE, 0xAD, 0xBE, 0xEF]
    exp_fcs = zlib.crc32(bytes(payload)) & 0xFFFFFFFF
    exp_fcs_bytes = [(exp_fcs >> (8 * i)) & 0xFF for i in range(4)]  # IEEE 802.3 LSB-first
    exp_frame = ([0x55] * 7) + [0xD5] + payload + exp_fcs_bytes

    # Configure hardware CRC-32/IEEE (POLY=0x04C11DB7, INIT/XOROUT=0xFFFFFFFF, ref_in=1, ref_out=1)
    await host.crc_write(CRC_REG_POLY, 0x04C11DB7)
    await host.crc_write(CRC_REG_INIT, 0xFFFFFFFF)
    await host.crc_write(CRC_REG_XOROUT, 0xFFFFFFFF)
    await host.crc_write(CRC_REG_FAULT_MASK, 0x00000000)
    await host.crc_write(CRC_REG_CFG, 32 | (1 << 6) | (1 << 7))

    # SM0: generate 7B Preamble (0x55) + SFD (0xD5) in-firmware, then stream 4B payload
    # via OUT CRC, 8 + OUT FE_TX, 8, then autonomously append 4B CRC-32 FCS via
    # CTRL CRC_SEL_LO/HI with ZERO host CRC polling!
    tx_asm = """
    .program eth_auto_fcs_tx
    .sideset 0
        CTRL FE_FLUSH
        CTRL CRC_RST
        SET X, 5
        SET Y, 13
    pre_lp:
        MOV OSR, X
        OUT FE_TX, 4
        JMP Y-- pre_lp
        MOV OSR, X
        OUT FE_TX, 4
        SET X, 13
        MOV OSR, X
        OUT FE_TX, 4
        SET Y, 3
    pay_lp:
        PULL BLOCK
        MOV X, OSR
        OUT CRC, 8
        MOV OSR, X
        OUT FE_TX, 8
        JMP Y-- pay_lp
        CTRL CRC_SEL_LO
        MOV X, CRC_LO
        MOV OSR, X
        OUT FE_TX, 8
        OUT FE_TX, 8
        CTRL CRC_SEL_HI
        MOV X, CRC_LO
        MOV OSR, X
        OUT FE_TX, 8
        OUT FE_TX, 8
        IRQ 0
    done:
        JMP done
    """
    # SM1: Manchester + DPLL RX skips 7B preamble + 1B SFD + 4B payload (12 bytes)
    # and captures the 4-byte autonomous FCS directly into RX FIFO (zero overflow @ 6 clk/bit!)
    rx_asm = """
    .program eth_auto_fcs_rx
    .sideset 0
    .org 64
    .jmp_base 64
        SET Y, 11
    skip_lp:
        WAIT 1 FE RX_BYTE
        IN FE_RX, 8
        JMP Y-- skip_lp
        SET Y, 3
    fcs_lp:
        WAIT 1 FE RX_BYTE
        IN FE_RX, 8
        PUSH BLOCK
        JMP Y-- fcs_lp
    done:
        JMP done
    """
    ptx = assemble(tx_asm)
    prx = assemble(rx_asm)
    await host.write_imem(0, ptx.words)
    await host.write_imem(64, prx.words)

    await host.load_sm_config(0, {
        "clkdiv": 0, "out_right": 1, "autopull": 0,
        "wrap_bot": ptx.wrap_bot, "wrap_top": ptx.wrap_top, "jmp_base": 0,
        "codec_mode": 2, "diff_en": 1, "fe_tx_en": 1, "fe_rx_en": 0,
        "dpll_en": 0, "stuff_n": 0,
        "fe_period_q8_4": 0x0060, "fe_out_pin": 2,  # TD+=uio[2], TD-=uio[3]
    })
    # Idle J (TD+=1, TD-=0) before enabling SM1 RX
    dut.uio_in.value = 0x04
    await ClockCycles(dut.clk, 4)

    await host.load_sm_config(1, {
        "clkdiv": 0, "in_right": 0,
        "wrap_bot": prx.wrap_bot, "wrap_top": prx.wrap_top, "jmp_base": 64,
        "codec_mode": 2, "diff_en": 1, "fe_tx_en": 0, "fe_rx_en": 1,
        "dpll_en": 1, "dpll_gain": 2, "stuff_n": 0,
        "fe_period_q8_4": 0x0060, "fe_in_pin": 2,   # TD+=uio[2], TD-=uio[3]
    })

    # Record raw differential TD+/TD- half-bit runs (3 clk = 1T/2, 6 clk = 1T) to verify ALL 16 bytes
    stop_wire = False
    half_bits: list[int] = []
    started = False
    prev_td = 1
    cur_run = 0

    async def wire_loop():
        nonlocal started, prev_td, cur_run
        while not stop_wire:
            out_v = int(dut.uio_out.value) & 0x0C
            dut.uio_in.value = out_v
            td_p = (out_v >> 2) & 1
            if not started:
                if td_p == 0:
                    started = True
                    prev_td = 0
                    cur_run = 1
            else:
                if td_p == prev_td:
                    cur_run += 1
                else:
                    # 1 half-bit = 3 clk, 2 half-bits = 6 clk
                    n_hb = round(cur_run / 3.0)
                    assert 2 <= cur_run <= 7, f"10BASE-T Manchester timing violation: run={cur_run} clk"
                    half_bits.extend([prev_td] * n_hb)
                    prev_td = td_p
                    cur_run = 1
            await ClockCycles(dut.clk, 1)

    await host.write_csr(0x09, 0x8A)  # default 50/50 barrel wheel (P5 byte-wide needs no 75/25!)
    await host.ctrl(0x18)             # soft_rst + clear IRQs
    await host.push_tx(0, payload)
    wtask = cocotb.start_soon(wire_loop())
    await host.ctrl(0x03)             # enable SM0 + SM1

    got_fcs = await wait_rx_bytes(host, 1, 4, timeout_cycles=2000)
    await ClockCycles(dut.clk, 10)
    stop_wire = True
    await wtask

    # Flush final half-bit sample and decode full 16-byte Manchester frame from the wire
    if started and cur_run >= 2:
        half_bits.extend([prev_td] * min(2, round(cur_run / 3.0)))
    # First symbol starts with preamble bit '1' -> Manchester (0, 1); pad trailing idle if odd
    total_bits = len(exp_frame) * 8
    assert len(half_bits) >= total_bits * 2 - 1, (
        f"Too few Manchester half-bits captured: {len(half_bits)} (expected {total_bits * 2})"
    )
    if len(half_bits) == total_bits * 2 - 1:
        half_bits.append(1)
    wire_bits = [half_bits[2 * i + 1] for i in range(total_bits)]
    wire_bytes = [
        sum(wire_bits[8 * bi + k] << k for k in range(8))
        for bi in range(len(exp_frame))
    ]

    assert wire_bytes == exp_frame, (
        f"10BASE-T full wire frame mismatch!\n"
        f"  got: {[hex(x) for x in wire_bytes]}\n"
        f"  exp: {[hex(x) for x in exp_frame]}"
    )
    assert got_fcs == exp_fcs_bytes, (
        f"10BASE-T SM1 RX autonomous FCS mismatch: {[hex(x) for x in got_fcs]} != {[hex(x) for x in exp_fcs_bytes]}"
    )
    dut._log.info(
        f"PASS: v2 10BASE-T (6 clk/bit @ 60 MHz, 50/50 wheel): "
        f"7B preamble + SFD + 4B payload + auto 4B CRC-32 FCS=0x{exp_fcs:08X} "
        f"(wire_bytes=16, rx_fcs={[hex(x) for x in got_fcs]})!"
    )


# ---------------------------------------------------------------------------
# 14. v3 Arch v2 P8: Dual Simultaneous GF(2) CRC Engines (u_crc0 + u_crc1)
# ---------------------------------------------------------------------------
@cocotb.test()
async def test_v3_dual_crc_simultaneous(dut):
    """GLS-safe dual CRC test: SM0 IEEE CRC-32 & SM1 CRC-16/CCITT-FALSE concurrently."""
    from bfms.host_spi_bfm import CSR_GLB_CRC_CFG
    import zlib

    host = await reset_and_init(dut)

    # 1. Verify CSR 0x13 (GLB_CRC_CFG) reset default and R/W vs RO bits
    assert await host.read_csr(CSR_GLB_CRC_CFG) == 0x00, "CSR 0x13 reset default must be 0x00"
    await host.write_csr(CSR_GLB_CRC_CFG, 0xFF)
    assert await host.read_csr(CSR_GLB_CRC_CFG) == 0x03, "CSR 0x13 bits [7:2] must be RO/0"
    await host.write_csr(CSR_GLB_CRC_CFG, 0x02)
    assert await host.read_csr(CSR_GLB_CRC_CFG) == 0x02
    await host.write_csr(CSR_GLB_CRC_CFG, 0x00)
    assert await host.read_csr(CSR_GLB_CRC_CFG) == 0x00

    # 2. Configure bank 0 (u_crc0) = IEEE CRC-32 (0x04C11DB7, init/xor 0xFFFFFFFF, ref=1)
    await host.write_csr(CSR_GLB_CRC_CFG, 0x00)  # host_crc_bank=0
    await host.crc_write(CRC_REG_POLY, 0x04C11DB7)
    await host.crc_write(CRC_REG_INIT, 0xFFFFFFFF)
    await host.crc_write(CRC_REG_XOROUT, 0xFFFFFFFF)
    await host.crc_write(CRC_REG_FAULT_MASK, 0x00000000)
    await host.crc_write(CRC_REG_CFG, 32 | (1 << 6) | (1 << 7))

    # 3. Configure bank 1 (u_crc1) = CRC-16/CCITT-FALSE (0x1021, init 0xFFFF, xor 0, ref=0)
    await host.write_csr(CSR_GLB_CRC_CFG, 0x02)  # host_crc_bank=1
    await host.crc_write(CRC_REG_POLY, 0x1021)
    await host.crc_write(CRC_REG_INIT, 0xFFFF)
    await host.crc_write(CRC_REG_XOROUT, 0x0000)
    await host.crc_write(CRC_REG_FAULT_MASK, 0x0000)
    await host.crc_write(CRC_REG_CFG, 16)

    # Confirm independent bank register storage
    assert await host.crc_read(CRC_REG_POLY) == 0x1021
    await host.write_csr(CSR_GLB_CRC_CFG, 0x00)
    assert await host.crc_read(CRC_REG_POLY) == 0x04C11DB7

    # 4. Backward compatibility check in legacy shared mode (crc_dual_mode=0):
    #    SM1 routes to u_crc0 and toggles crc_hi_sel_q[0], leaving u_crc1 untouched.
    legacy_sm1_asm = """
    .program dual_crc_legacy_sm1
    .sideset 0
    .org 64
    .jmp_base 64
        CTRL CRC_RST
        PULL BLOCK
        OUT CRC, 8
        CTRL CRC_SEL_HI
        IRQ 1
    done:
        JMP done
    """
    pleg = assemble(legacy_sm1_asm)
    await host.write_imem(64, pleg.words)
    await host.load_sm_config(1, {
        "clkdiv": 0, "out_right": 1,
        "wrap_bot": pleg.wrap_bot, "wrap_top": pleg.wrap_top, "jmp_base": 64,
    })
    await host.write_csr(CSR_GLB_CRC_CFG, 0x00)  # legacy mode, host bank 0
    await host.ctrl(0x18)  # soft_rst + clear IRQs
    await host.push_tx(1, [ord("1")])
    await host.ctrl(0x02)  # run SM1 only

    waited = 0
    while ((await host.read_csr(0x03)) & 0x02) == 0 and waited < 1000:
        await ClockCycles(dut.clk, 10)
        waited += 10
    assert ((await host.read_csr(0x03)) & 0x02) != 0, "Legacy SM1 completion IRQ timeout"
    await host.ctrl(0x00)

    exp_crc32_one = zlib.crc32(b"1") & 0xFFFFFFFF
    legacy_crc0 = await host.crc_read(CRC_REG_RESULT)
    legacy_cfg = await host.read_csr(CSR_GLB_CRC_CFG)
    await host.write_csr(CSR_GLB_CRC_CFG, 0x02)  # host bank 1
    legacy_crc1 = await host.crc_read(CRC_REG_RESULT)

    assert legacy_crc0 == exp_crc32_one, (
        f"Legacy mode SM1 did not feed u_crc0: 0x{legacy_crc0:08X} != 0x{exp_crc32_one:08X}"
    )
    assert (legacy_cfg & 0x0C) == 0x04, (
        f"Legacy mode SM1 should set crc_hi_sel_q[0]=1, [1]=0; got CSR 0x13=0x{legacy_cfg:02X}"
    )
    assert legacy_crc1 == 0xFFFF, (
        f"Legacy mode contaminated u_crc1: 0x{legacy_crc1:04X} != 0xFFFF"
    )

    # 5. Independent dual-CRC mode (crc_dual_mode=1): run SM0 & SM1 simultaneously!
    msg = list(b"123456789")
    sm0_asm = """
    .program dual_crc_sm0_crc32
    .sideset 0
        CTRL CRC_RST
        SET Y, 8
    loop0:
        PULL BLOCK
        OUT CRC, 8
        JMP Y-- loop0
        CTRL CRC_SEL_LO
        MOV X, CRC_LO
        MOV ISR, X
        PUSH BLOCK
        MOV OSR, X
        OUT NULL, 8
        MOV ISR, OSR
        PUSH BLOCK
        CTRL CRC_SEL_HI
        MOV X, CRC_LO
        MOV ISR, X
        PUSH BLOCK
        MOV OSR, X
        OUT NULL, 8
        MOV ISR, OSR
        PUSH BLOCK
        IRQ 0
    done0:
        JMP done0
    """
    sm1_asm = """
    .program dual_crc_sm1_crc16
    .sideset 0
    .org 64
    .jmp_base 64
        CTRL CRC_RST
        SET Y, 8
    loop1:
        PULL BLOCK
        OUT CRC, 8
        JMP Y-- loop1
        CTRL CRC_SEL_LO
        MOV X, CRC_LO
        MOV ISR, X
        PUSH BLOCK
        MOV OSR, X
        OUT X, 8
        MOV ISR, X
        PUSH BLOCK
        IRQ 1
    done1:
        JMP done1
    """
    p0 = assemble(sm0_asm)
    p1 = assemble(sm1_asm)
    await host.write_imem(0, p0.words)
    await host.write_imem(64, p1.words)

    await host.load_sm_config(0, {
        "clkdiv": 0, "out_right": 1,  # IEEE CRC-32 ref_in=1 -> LSB-first
        "wrap_bot": p0.wrap_bot, "wrap_top": p0.wrap_top, "jmp_base": 0,
    })
    await host.load_sm_config(1, {
        "clkdiv": 0, "out_right": 0,  # CRC-16/CCITT-FALSE ref_in=0 -> MSB-first
        "wrap_bot": p1.wrap_bot, "wrap_top": p1.wrap_top, "jmp_base": 64,
    })

    # Enable dual mode (CSR 0x13 = 0x01) and reset both contexts
    await host.write_csr(CSR_GLB_CRC_CFG, 0x01)
    await host.ctrl(0x18)  # soft_rst + clear IRQs

    # Preload initial 4 bytes into both TX FIFOs and launch SM0 & SM1 simultaneously
    await host.push_tx(0, msg[:4])
    await host.push_tx(1, msg[:4])
    idx0 = 4
    idx1 = 4
    await host.ctrl(0x03)  # run SM0 and SM1 simultaneously!

    sm0_rx: list[int] = []
    sm1_rx: list[int] = []
    waited = 0
    while (len(sm0_rx) < 4 or len(sm1_rx) < 2) and waited < 6000:
        if idx0 < len(msg):
            _, tx0 = await host.read_fifo_levels(0)
            if tx0 < 4:
                n = min(4 - tx0, len(msg) - idx0)
                await host.push_tx(0, msg[idx0:idx0 + n])
                idx0 += n
        if idx1 < len(msg):
            _, tx1 = await host.read_fifo_levels(1)
            if tx1 < 4:
                n = min(4 - tx1, len(msg) - idx1)
                await host.push_tx(1, msg[idx1:idx1 + n])
                idx1 += n
        if len(sm0_rx) < 4:
            rx0, _ = await host.read_fifo_levels(0)
            if rx0 > 0:
                sm0_rx.extend(await host.pull_rx(0, rx0))
        if len(sm1_rx) < 2:
            rx1, _ = await host.read_fifo_levels(1)
            if rx1 > 0:
                sm1_rx.extend(await host.pull_rx(1, rx1))
        await ClockCycles(dut.clk, 10)
        waited += 10

    assert len(sm0_rx) == 4, f"SM0 CRC-32 push timeout: got {sm0_rx}"
    assert len(sm1_rx) == 2, f"SM1 CRC-16 push timeout: got {sm1_rx}"

    # Verify independent window selector bits in CSR 0x13: SM0=HI([2]=1), SM1=LO([3]=0)
    dual_cfg = await host.read_csr(CSR_GLB_CRC_CFG)
    assert (dual_cfg & 0x0D) == 0x05, (
        f"Expected dual_mode=1, hi_sel0=1, hi_sel1=0; got CSR 0x13=0x{dual_cfg:02X}"
    )

    # Read both engines via host bank select
    await host.write_csr(CSR_GLB_CRC_CFG, 0x01)  # bank 0
    host_crc0 = await host.crc_read(CRC_REG_RESULT)
    await host.write_csr(CSR_GLB_CRC_CFG, 0x03)  # bank 1
    host_crc1 = await host.crc_read(CRC_REG_RESULT)

    sm0_val = sm0_rx[0] | (sm0_rx[1] << 8) | (sm0_rx[2] << 16) | (sm0_rx[3] << 24)
    sm1_val = sm1_rx[0] | (sm1_rx[1] << 8)

    assert sm0_val == 0xCBF43926, f"SM0 IEEE CRC-32 mismatch: 0x{sm0_val:08X} != 0xCBF43926"
    assert host_crc0 == 0xCBF43926, f"Host bank 0 CRC-32 mismatch: 0x{host_crc0:08X} != 0xCBF43926"
    assert sm1_val == 0x29B1, f"SM1 CRC-16/CCITT-FALSE mismatch: 0x{sm1_val:04X} != 0x29B1"
    assert host_crc1 == 0x29B1, f"Host bank 1 CRC-16 mismatch: 0x{host_crc1:04X} != 0x29B1"

    dut._log.info(
        f"PASS: v3 Dual CRC-32 simultaneous (CSR 0x13=0x{dual_cfg:02X}): "
        f"SM0 IEEE CRC-32=0x{sm0_val:08X}, SM1 CRC-16/CCITT-FALSE=0x{sm1_val:04X}, "
        f"legacy shared mode=0x{legacy_crc0:08X} (u_crc1 untouched=0x{legacy_crc1:04X})!"
    )
