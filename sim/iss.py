#!/usr/bin/env python3
"""Cycle-accurate Python golden model (ISS) for ChronoWire.

Strictly matches docs/architecture.md (v1.0 frozen contract) and src/cw_pkg.sv.
Dependency-free Python 3 (stdlib only).

Designed for both standalone firmware verification and future cocotb
cycle-by-cycle differential fuzzing against RTL.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
from typing import Deque, Dict, List, Optional, Sequence, Tuple

# ---------------------------------------------------------------------------
# Constants (mirror docs/architecture.md & src/cw_pkg.sv)
# ---------------------------------------------------------------------------

IMEM_DEPTH = 256
NUM_SM = 2
FIFO_DEPTH = 16

# Opcodes
OP_JMP = 0b000
OP_WAIT = 0b001
OP_IN = 0b010
OP_OUT = 0b011
OP_PUSH_PULL = 0b100
OP_MOV = 0b101
OP_IRQ_CTRL = 0b110
OP_SET = 0b111

# Line Codec modes
CODEC_RAW = 0
CODEC_NRZI = 1
CODEC_MANCH = 2

# Global CSR addresses
CSR_GLB_CTRL = 0x00
CSR_GLB_STATUS = 0x01
CSR_GLB_STATUS2 = 0x02
CSR_GLB_IRQ = 0x03
CSR_GLB_LOOP_MAP = 0x04
CSR_SM0_PC = 0x05
CSR_SM1_PC = 0x06
CSR_FIFO_LVL_0 = 0x07
CSR_FIFO_LVL_1 = 0x08

# Per-SM CSR bases & offsets
CSR_SM0_BASE = 0x20
CSR_SM1_BASE = 0x40
CSR_SM0_CLKDIV_FRAC = 0x30
CSR_SM1_CLKDIV_FRAC = 0x50
OFF_CLKDIV_LO = 0x00
OFF_CLKDIV_HI = 0x01
OFF_PIN_BASE = 0x02
OFF_PIN_BASE2 = 0x03
OFF_PIN_CNT = 0x04
OFF_PIN_JMP = 0x05
OFF_EXEC_WRAP = 0x06
OFF_EXEC_WRAP2 = 0x07
OFF_JMP_BASE = 0x08
OFF_SHIFT_CTRL = 0x09
OFF_FE_CFG0 = 0x0A
OFF_FE_CFG1 = 0x0B
OFF_FE_PERIOD_LO = 0x0C
OFF_FE_PERIOD_HI = 0x0D
OFF_FE_PIN = 0x0E
OFF_STATUS_CFG = 0x0F

# Shared CRC register indices
CRC_REG_POLY = 0x00
CRC_REG_INIT = 0x01
CRC_REG_XOROUT = 0x02
CRC_REG_CFG = 0x03
CRC_REG_DATA_IN = 0x04
CRC_REG_FAULT_MASK = 0x05
CRC_REG_RESULT = 0x06
CRC_REG_RAW_STATE = 0x07


def bitrev(val: int, width: int) -> int:
    """Reverse the lowest `width` bits of `val`."""
    res = 0
    for _ in range(width):
        res = (res << 1) | (val & 1)
        val >>= 1
    return res


# ---------------------------------------------------------------------------
# FIFO (4 x 8-bit)
# ---------------------------------------------------------------------------

class Fifo:
    def __init__(self, depth: int = FIFO_DEPTH) -> None:
        self.depth = depth
        self._q: Deque[int] = deque()

    def clear(self) -> None:
        self._q.clear()

    @property
    def count(self) -> int:
        return len(self._q)

    @property
    def empty(self) -> bool:
        return len(self._q) == 0

    @property
    def full(self) -> bool:
        return len(self._q) >= self.depth

    def push(self, val: int) -> bool:
        if self.full:
            return False
        self._q.append(val & 0xFF)
        return True

    def pop(self) -> Optional[int]:
        if self.empty:
            return None
        return self._q.popleft()

    def contents(self) -> List[int]:
        return list(self._q)


# ---------------------------------------------------------------------------
# Shared GF(2) CRC / LFSR / PRBS Engine
# ---------------------------------------------------------------------------

@dataclass
class CrcEngine:
    """Configurable GF(2) CRC / LFSR engine (width 1..32)."""

    poly: int = 0
    init: int = 0
    xorout: int = 0
    width: int = 16
    ref_in: bool = False
    ref_out: bool = False
    lfsr_mode: bool = False
    fault_mask: int = 0
    state: int = 0
    sm_word_pend: bool = False
    sm_word_data: int = 0
    sm_word_cnt_m1: int = 0

    @property
    def _mask(self) -> int:
        w = max(1, min(32, self.width))
        return (1 << w) - 1

    def configure(
        self,
        *,
        width: int,
        poly: int,
        init: int = 0,
        ref_in: bool = False,
        ref_out: bool = False,
        xorout: int = 0,
        lfsr_mode: bool = False,
        fault_mask: int = 0,
    ) -> None:
        if not (1 <= width <= 32):
            raise ValueError(f"CRC width must be 1..32, got {width}")
        self.width = width
        self.poly = poly & self._mask
        self.init = init & self._mask
        self.ref_in = bool(ref_in)
        self.ref_out = bool(ref_out)
        self.xorout = xorout & self._mask
        self.lfsr_mode = bool(lfsr_mode)
        self.fault_mask = fault_mask & self._mask
        self.reset()

    def reset(self) -> None:
        self.state = self.init & self._mask
        self.sm_word_pend = False
        self.sm_word_data = 0
        self.sm_word_cnt_m1 = 0

    def step_sm_cycle(
        self,
        *,
        sm_rst: bool = False,
        sm_bit_valid: bool = False,
        sm_bit: int = 0,
        sm_word_valid: bool = False,
        sm_word_data: int = 0,
        sm_word_cnt_m1: int = 0,
    ) -> None:
        """Advance SM CRC feed pipeline 1 clock cycle (matches cw_crc_lfsr.sv)."""
        if sm_rst:
            self.reset()
        elif self.sm_word_pend:
            for k in range(self.sm_word_cnt_m1 + 1):
                self.feed_bit((self.sm_word_data >> k) & 1)
            if sm_word_valid:
                self.sm_word_pend = True
                self.sm_word_data = sm_word_data & 0xFF
                self.sm_word_cnt_m1 = sm_word_cnt_m1 & 0x7
            elif sm_bit_valid:
                self.sm_word_pend = True
                self.sm_word_data = sm_bit & 1
                self.sm_word_cnt_m1 = 0
            else:
                self.sm_word_pend = False
        elif sm_bit_valid:
            self.feed_bit(sm_bit & 1)
            if sm_word_valid:
                self.sm_word_pend = True
                self.sm_word_data = sm_word_data & 0xFF
                self.sm_word_cnt_m1 = sm_word_cnt_m1 & 0x7
        elif sm_word_valid:
            self.sm_word_pend = True
            self.sm_word_data = sm_word_data & 0xFF
            self.sm_word_cnt_m1 = sm_word_cnt_m1 & 0x7

    def feed_bit(self, bit: int) -> None:
        w = max(1, min(32, self.width))
        mask = self._mask
        b = bit & 1
        top = (self.state >> (w - 1)) & 1
        self.state = (self.state << 1) & mask
        if self.lfsr_mode:
            if top ^ b:
                self.state ^= self.poly & mask
        else:
            if top ^ b:
                self.state ^= self.poly & mask

    def feed_byte(self, byte: int) -> None:
        b = byte & 0xFF
        if self.ref_in:
            b = bitrev(b, 8)
        for shift in range(7, -1, -1):
            self.feed_bit((b >> shift) & 1)

    def feed_bytes(self, data: bytes | Sequence[int]) -> None:
        for byte in data:
            self.feed_byte(byte)

    def feed_data(self, val: int, nbits: int) -> None:
        """Feed `nbits` bits of `val` respecting `ref_in` ordering."""
        if nbits == 8:
            self.feed_byte(val)
            return
        if self.ref_in:
            for i in range(nbits):
                self.feed_bit((val >> i) & 1)
        else:
            for i in range(nbits - 1, -1, -1):
                self.feed_bit((val >> i) & 1)

    @property
    def result(self) -> int:
        w = max(1, min(32, self.width))
        mask = self._mask
        out = bitrev(self.state & mask, w) if self.ref_out else (self.state & mask)
        return (out ^ self.xorout ^ self.fault_mask) & mask

    def write_reg(self, reg: int, val: int) -> None:
        val &= 0xFFFFFFFF
        if reg == CRC_REG_POLY:
            self.poly = val
        elif reg == CRC_REG_INIT:
            self.init = val
            self.reset()
        elif reg == CRC_REG_XOROUT:
            self.xorout = val
        elif reg == CRC_REG_CFG:
            raw_w = val & 0x3F
            self.width = 32 if (raw_w == 0 or raw_w > 32) else raw_w
            self.ref_in = bool((val >> 6) & 1)
            self.ref_out = bool((val >> 7) & 1)
            self.lfsr_mode = bool((val >> 8) & 1)
            self.reset()
        elif reg == CRC_REG_DATA_IN:
            self.feed_byte(val & 0xFF)
        elif reg == CRC_REG_FAULT_MASK:
            self.fault_mask = val
        else:
            raise ValueError(f"Unknown or read-only CRC reg 0x{reg:02X}")

    def read_reg(self, reg: int) -> int:
        if reg == CRC_REG_POLY:
            return self.poly & 0xFFFFFFFF
        if reg == CRC_REG_INIT:
            return self.init & 0xFFFFFFFF
        if reg == CRC_REG_XOROUT:
            return self.xorout & 0xFFFFFFFF
        if reg == CRC_REG_CFG:
            return (
                (self.width & 0x3F)
                | ((1 if self.ref_in else 0) << 6)
                | ((1 if self.ref_out else 0) << 7)
                | ((1 if self.lfsr_mode else 0) << 8)
            )
        if reg == CRC_REG_FAULT_MASK:
            return self.fault_mask & 0xFFFFFFFF
        if reg == CRC_REG_RESULT:
            return self.result
        if reg == CRC_REG_RAW_STATE:
            return self.state & self._mask
        raise ValueError(f"Unknown CRC reg 0x{reg:02X}")


# ---------------------------------------------------------------------------
# Bit-Stuffer / Destuffer & Line Codec Helpers
# ---------------------------------------------------------------------------

class BitStuffer:
    """Programmable bit-stuffer / destuffer.

    Spec mode (`both_pol=False`): after `n` consecutive bits matching `pol`,
    insert/expect `1 ^ pol` (covers USB N=6, pol=1 and HDLC N=5, pol=1).

    Optional CAN mode (`both_pol=True`): after `n` consecutive identical bits
    (either all 0s or all 1s), insert/expect the opposite bit.
    Note: docs/architecture.md v1.0 FE_CFG1 currently has only `stuff_n` and
    `stuff_pol` (no `stuff_both` bit); flagged as an ISA/FE enhancement note.
    """

    def __init__(self, n: int = 0, pol: int = 1, both_pol: bool = False) -> None:
        self.n = n
        self.pol = pol & 1
        self.both_pol = both_pol
        self.reset()

    def reset(self) -> None:
        self.tx_run = 0
        self.tx_last: Optional[int] = None
        self.rx_run = 0
        self.rx_last: Optional[int] = None
        self.expect_stuff = False
        self.stuff_bit_expected = 0
        self.stuff_err = False

    def encode_bit(self, bit: int) -> List[int]:
        b = bit & 1
        if self.n == 0:
            return [b]
        out = [b]
        if self.both_pol:
            if self.tx_last is not None and b == self.tx_last:
                self.tx_run += 1
            else:
                self.tx_last = b
                self.tx_run = 1
            if self.tx_run == self.n:
                stuff = b ^ 1
                out.append(stuff)
                self.tx_last = stuff
                self.tx_run = 1
        else:
            if b == self.pol:
                self.tx_run += 1
                if self.tx_run == self.n:
                    out.append(self.pol ^ 1)
                    self.tx_run = 0
            else:
                self.tx_run = 0
        return out

    def encode_bits(self, bits: Sequence[int]) -> List[int]:
        out: List[int] = []
        for b in bits:
            out.extend(self.encode_bit(b))
        return out

    def decode_bit(self, bit: int) -> Optional[int]:
        b = bit & 1
        if self.n == 0:
            return b
        if self.expect_stuff:
            self.expect_stuff = False
            if b != self.stuff_bit_expected:
                self.stuff_err = True
            if self.both_pol:
                self.rx_last = b
                self.rx_run = 1
            else:
                self.rx_run = 0
            return None
        if self.both_pol:
            if self.rx_last is not None and b == self.rx_last:
                self.rx_run += 1
            else:
                self.rx_last = b
                self.rx_run = 1
            if self.rx_run == self.n:
                self.expect_stuff = True
                self.stuff_bit_expected = b ^ 1
        else:
            if b == self.pol:
                self.rx_run += 1
                if self.rx_run == self.n:
                    self.expect_stuff = True
                    self.stuff_bit_expected = self.pol ^ 1
            else:
                self.rx_run = 0
        return b

    def decode_bits(self, bits: Sequence[int]) -> List[int]:
        out: List[int] = []
        for b in bits:
            d = self.decode_bit(b)
            if d is not None:
                out.append(d)
        return out


def nrzi_encode(bits: Sequence[int], init_state: int = 1, inv: bool = False) -> List[int]:
    """USB/HDLC NRZI encoder (0 = transition, 1 = hold)."""
    state = init_state & 1
    out: List[int] = []
    for b in bits:
        if (b & 1) == 0:
            state ^= 1
        out.append(state ^ (1 if inv else 0))
    return out


def nrzi_decode(symbols: Sequence[int], init_state: int = 1, inv: bool = False) -> List[int]:
    """USB/HDLC NRZI decoder."""
    prev = init_state & 1
    out: List[int] = []
    for s in symbols:
        cur = (s & 1) ^ (1 if inv else 0)
        out.append(1 if cur == prev else 0)
        prev = cur
    return out


def manch_encode(bits: Sequence[int], inv: bool = False) -> List[int]:
    """IEEE 802.3 Manchester encoder: 0 -> (1, 0), 1 -> (0, 1)."""
    out: List[int] = []
    mask = 1 if inv else 0
    for b in bits:
        b &= 1
        out.append((1 - b) ^ mask)
        out.append(b ^ mask)
    return out


def manch_decode(half_bits: Sequence[int], inv: bool = False) -> List[int]:
    """IEEE 802.3 Manchester decoder (expects even number of half-bits)."""
    if len(half_bits) % 2 != 0:
        raise ValueError("Manchester stream must have an even number of half-bits")
    mask = 1 if inv else 0
    out: List[int] = []
    for i in range(0, len(half_bits), 2):
        h0 = (half_bits[i] & 1) ^ mask
        h1 = (half_bits[i + 1] & 1) ^ mask
        if h0 == h1:
            raise ValueError(f"Manchester violation at symbol {i // 2}: ({h0}, {h1})")
        out.append(h1)
    return out


# ---------------------------------------------------------------------------
# Per-SM Configuration & Context
# ---------------------------------------------------------------------------

@dataclass
class SmConfig:
    clkdiv: int = 0
    clkdiv_frac: int = 0
    in_base: int = 0
    out_base: int = 0
    set_base: int = 0
    sideset_base: int = 0
    out_cnt_m1: int = 0
    set_cnt_m1: int = 0
    sideset_cnt: int = 0
    jmp_pin: int = 0
    od_en: bool = False
    wrap_top: int = IMEM_DEPTH - 1
    wrap_bot: int = 0
    jmp_base: int = 0
    in_right: bool = True
    out_right: bool = True
    autopush: bool = False
    autopull: bool = False
    push_thresh: int = 8  # 0 means 16
    codec_mode: int = CODEC_RAW
    diff_en: bool = False
    inv_tx: bool = False
    inv_rx: bool = False
    fe_tx_en: bool = False
    fe_rx_en: bool = False
    dpll_en: bool = False
    stuff_n: int = 0
    stuff_pol: int = 1
    stuff_both_pol: bool = False
    dpll_gain: int = 2
    fe_period_q8_4: int = 0x0040  # default 4 cycles/bit
    fe_out_pin: int = 0
    fe_in_pin: int = 0
    status_sel: int = 0

    @property
    def eff_push_thresh(self) -> int:
        return 16 if self.push_thresh == 0 else self.push_thresh


@dataclass
class SmCtx:
    pc: int = 0
    x: int = 0
    y: int = 0
    osr: int = 0
    isr: int = 0
    osr_cnt: int = 0
    isr_cnt: int = 0
    delay_cnt: int = 0
    clkdiv_cnt: int = 0
    ts_cnt: int = 0
    ts_latch: int = 0
    irq_waiting: bool = False
    # Pin output latch owned by this SM (before open-drain transform)
    out_val: int = 0
    out_oe: int = 0
    stalled: bool = False
    last_instr: int = 0


# ---------------------------------------------------------------------------
# Front-End Slice (Codec + Stuffer + Micro-DPLL + SE0/EOP)
# ---------------------------------------------------------------------------

class FrontEndSlice:
    """Per-SM programmable bit-conditioning front-end slice."""

    def __init__(self) -> None:
        self.reset()

    def reset(self) -> None:
        self.tx_bits: Deque[int] = deque()  # queued raw (pre-stuff) bits
        self.tx_sym_q: Deque[int] = deque()  # queued line symbols (half-bits for Manchester)
        self.tx_phase: int = 0
        self.rx_phase: int = 0
        self.tx_nrzi: int = 1
        self.rx_nrzi_prev: int = 1
        self.prev_dp: int = 1
        self.tx_cur_val: int = 1
        self.tx_eop_active: bool = False
        self.tx_eop_syms_left: int = 0
        self.stuffer = BitStuffer()
        self.manch_half_idx: int = 0
        self.manch_h0: int = 0
        self.rx_byte_shift: int = 0
        self.rx_byte_cnt: int = 0
        self.rx_bit_data: int = 0
        self.rx_byte_data: int = 0
        # Event flags
        self.rx_bit_valid: bool = False
        self.rx_byte_valid: bool = False
        self.se0_det: bool = False
        self.edge_det: bool = False
        self.stuff_err: bool = False
        self.dpll_lock: bool = False
        self.dpll_unlock: bool = False
        self.rx_eop: bool = False
        self._prev_se0: bool = False

    def flush(self) -> None:
        self.tx_bits.clear()
        self.tx_sym_q.clear()
        self.tx_phase = 0
        self.rx_phase = 0
        self.tx_nrzi = 1
        self.rx_nrzi_prev = 1
        self.tx_eop_active = False
        self.tx_eop_syms_left = 0
        self.manch_half_idx = 0
        self.rx_byte_shift = 0
        self.rx_byte_cnt = 0
        self.stuffer.reset()

    def clear_errors(self) -> None:
        self.stuff_err = False
        self.dpll_unlock = False
        self.stuffer.stuff_err = False
        self.rx_eop = False

    @property
    def tx_ready(self) -> bool:
        return len(self.tx_bits) == 0 and len(self.tx_sym_q) <= 1 and not self.tx_eop_active

    def enqueue_tx_bits(self, val: int, count: int) -> None:
        for i in range(count):
            self.tx_bits.append((val >> i) & 1)

    def trigger_eop(self) -> None:
        self.tx_eop_active = True
        self.tx_eop_syms_left = 2  # USB SE0 is 2 bit times

    def _sync_stuffer_cfg(self, cfg: SmConfig) -> None:
        self.stuffer.n = cfg.stuff_n
        self.stuffer.pol = cfg.stuff_pol & 1
        self.stuffer.both_pol = bool(cfg.stuff_both_pol)

    def _encode_one_data_bit(self, bit: int, cfg: SmConfig) -> None:
        self._sync_stuffer_cfg(cfg)
        wire_bits = self.stuffer.encode_bit(bit)
        for wb in wire_bits:
            if cfg.codec_mode == CODEC_RAW:
                self.tx_sym_q.append(wb ^ (1 if cfg.inv_tx else 0))
            elif cfg.codec_mode == CODEC_NRZI:
                if wb == 0:
                    self.tx_nrzi ^= 1
                self.tx_sym_q.append(self.tx_nrzi ^ (1 if cfg.inv_tx else 0))
            elif cfg.codec_mode == CODEC_MANCH:
                inv = 1 if cfg.inv_tx else 0
                self.tx_sym_q.append((1 - wb) ^ inv)
                self.tx_sym_q.append(wb ^ inv)
            else:
                self.tx_sym_q.append(wb ^ (1 if cfg.inv_tx else 0))

    def _decode_wire_bit(self, wb: int, cfg: SmConfig) -> None:
        self._sync_stuffer_cfg(cfg)
        data_bit = self.stuffer.decode_bit(wb)
        if self.stuffer.stuff_err:
            self.stuff_err = True
        if data_bit is None:
            return
        self.rx_bit_data = data_bit
        self.rx_bit_valid = True
        self.rx_byte_shift = ((self.rx_byte_shift >> 1) | (data_bit << 7)) & 0xFF
        self.rx_byte_cnt += 1
        if self.rx_byte_cnt >= 8:
            self.rx_byte_data = self.rx_byte_shift
            self.rx_byte_valid = True
            self.rx_byte_cnt = 0

    def step(self, cfg: SmConfig, in_bus: int) -> Tuple[int, int, int, int]:
        """Advance front-end slice by 1 clk cycle.

        Returns (tx_out_mask, tx_out_val, tx_oe_mask, tx_oe_val) in 16-bit out_bus space.
        """
        period = max(16, cfg.fe_period_q8_4)  # at least 1.0 clk cycle (Q8.4)
        half_step = period >> 1 if cfg.codec_mode == CODEC_MANCH else period

        # ---- TX path ----
        if cfg.fe_tx_en:
            self.tx_phase += 16
            if self.tx_phase >= half_step:
                self.tx_phase -= half_step
                if not self.tx_sym_q and self.tx_bits:
                    self._encode_one_data_bit(self.tx_bits.popleft(), cfg)
                if self.tx_sym_q:
                    self.tx_cur_val = self.tx_sym_q.popleft()
                elif self.tx_eop_active:
                    if self.tx_eop_syms_left > 0:
                        self.tx_eop_syms_left -= 1
                    else:
                        self.tx_eop_active = False
                        self.tx_nrzi = 1
                        self.tx_cur_val = 1 ^ (1 if cfg.inv_tx else 0)

        # ---- RX path ----
        dp = (in_bus >> (cfg.fe_in_pin & 0xF)) & 1
        dm = (in_bus >> ((cfg.fe_in_pin + 1) & 0xF)) & 1
        self.edge_det = dp != self.prev_dp
        self.prev_dp = dp

        se0_now = cfg.diff_en and (dp == 0 and dm == 0)
        self.se0_det = se0_now
        if self._prev_se0 and not se0_now:
            self.rx_eop = True
        self._prev_se0 = se0_now

        if cfg.fe_rx_en:
            self.rx_phase += 16
            if cfg.dpll_en and self.edge_det:
                if self.rx_phase < (period >> 1):
                    err = self.rx_phase
                else:
                    err = self.rx_phase - period
                nudge = (err * cfg.dpll_gain) >> 3
                self.rx_phase = max(0, self.rx_phase - nudge)
                self.dpll_lock = abs(err) <= (period >> 2)

            if cfg.codec_mode == CODEC_MANCH:
                sample_step = max(16, period >> 1)
                if self.rx_phase >= sample_step:
                    self.rx_phase -= sample_step
                    sample = dp ^ (1 if cfg.inv_rx else 0)
                    if self.manch_half_idx == 0:
                        self.manch_h0 = sample
                        self.manch_half_idx = 1
                    else:
                        self.manch_half_idx = 0
                        if self.manch_h0 != sample:
                            self._decode_wire_bit(sample, cfg)
            else:
                if self.rx_phase >= period:
                    self.rx_phase -= period
                    if not se0_now:
                        sample = dp ^ (1 if cfg.inv_rx else 0)
                        if cfg.codec_mode == CODEC_NRZI:
                            wb = 1 if sample == self.rx_nrzi_prev else 0
                            self.rx_nrzi_prev = sample
                        else:
                            wb = sample
                        self._decode_wire_bit(wb, cfg)

        # ---- Output pin masks ----
        out_mask = 0
        out_val = 0
        oe_mask = 0
        oe_val = 0
        if cfg.fe_tx_en:
            p0 = cfg.fe_out_pin & 0xF
            p1 = (cfg.fe_out_pin + 1) & 0xF
            if cfg.diff_en:
                out_mask = (1 << p0) | (1 << p1)
                oe_mask = out_mask
                oe_val = out_mask
                if self.tx_eop_active:
                    # SE0: {D+, D-} = 2'b00
                    out_val = 0
                else:
                    d_plus = self.tx_cur_val & 1
                    d_minus = d_plus ^ 1
                    out_val = (d_plus << p0) | (d_minus << p1)
            else:
                out_mask = 1 << p0
                oe_mask = out_mask
                oe_val = out_mask
                out_val = (self.tx_cur_val & 1) << p0
        return out_mask, out_val, oe_mask, oe_val

    def get_event(self, idx: int) -> int:
        idx &= 0x7
        if idx == 0:
            return 1 if self.rx_bit_valid else 0
        if idx == 1:
            return 1 if self.rx_byte_valid else 0
        if idx == 2:
            return 1 if self.se0_det else 0
        if idx == 3:
            return 1 if self.edge_det else 0
        if idx == 4:
            return 1 if self.stuff_err else 0
        if idx == 5:
            return 1 if self.dpll_lock else 0
        if idx == 6:
            return 1 if self.tx_ready else 0
        if idx == 7:
            return 1 if self.rx_eop else 0
        return 0

    def pop_rx_bit(self) -> int:
        self.rx_bit_valid = False
        return self.rx_bit_data

    def pop_rx_byte(self) -> int:
        self.rx_byte_valid = False
        return self.rx_byte_data


# ---------------------------------------------------------------------------
# ChronoWire Cycle-Accurate ISS
# ---------------------------------------------------------------------------

class ChronoWireISS:
    """Cycle-accurate golden ISS for the 2-SM ChronoWire ASIC."""

    def __init__(self, *, pipeline_2stage: bool = False) -> None:
        self.pipeline_2stage: bool = pipeline_2stage
        self.imem: List[int] = [0] * IMEM_DEPTH
        self.cfg: List[SmConfig] = [SmConfig(), SmConfig()]
        self.ctx: List[SmCtx] = [SmCtx(), SmCtx()]
        self.tx_fifo: List[Fifo] = [Fifo(), Fifo()]
        self.rx_fifo: List[Fifo] = [Fifo(), Fifo()]
        self.fe: List[FrontEndSlice] = [FrontEndSlice(), FrontEndSlice()]
        self.crc = CrcEngine()
        self.crc_hi_sel: bool = False
        # Global CSRs
        self.sm_en: List[bool] = [False, False]
        self.loop_0_to_1: bool = False
        self.loop_1_to_0: bool = False
        self.uo0_as_proto: bool = False
        self.loop_map: List[int] = [0, 0]
        self.glb_irq: int = 0  # 8-bit
        # 2-stage Fetch/Execute barrel scheduler state (mirrors cw_sm_barrel.sv)
        self.wheel_cfg: int = 0b1010
        self.auto_skip: bool = True
        self._init_pipeline_state()
        # External pin environment
        self.ext_ui_in_proto: int = 0  # ui_in[7:5] (3 bits)
        self.ext_uio_out: int = 0  # 8 bits
        self.ext_uio_oe: int = 0  # 8 bits (1 = external driving pin)
        self.uio_pullup: int = 0xFF  # pull-up state for undriven uio pins
        # Resolved pin buses
        self.uio_in: int = 0xFF
        self.uio_out: int = 0
        self.uio_oe: int = 0
        self.uo_out: int = 0
        self.out_bus: List[int] = [0, 0]  # per-SM physical out_bus
        self.oe_bus: List[int] = [0, 0]  # per-SM physical oe_bus
        self.cycle: int = 0
        self._resolve_pins()

    def _init_pipeline_state(self) -> None:
        self.slot_q: int = 0
        self.pend_step_q: List[bool] = [False, False]
        self.clkdiv_zero_q: List[bool] = [True, True]
        self.frac_acc_q: List[int] = [0, 0]
        self.exec_valid_q: bool = False
        self.exec_is_step_q: bool = False
        self.act_sm_q: int = 0
        self.ir_q: int = 0
        self._crc_sm_rst: bool = False
        self._crc_sm_bit_v: bool = False
        self._crc_sm_bit: int = 0
        self._crc_sm_word_v: bool = False
        self._crc_sm_word_data: int = 0
        self._crc_sm_word_cnt_m1: int = 0

    # ------------------------------------------------------------------
    # Reset / Program loading / FIFO host interface
    # ------------------------------------------------------------------

    def reset(self, clear_imem: bool = True) -> None:
        if clear_imem:
            self.imem = [0] * IMEM_DEPTH
        self.cfg = [SmConfig(), SmConfig()]
        self.ctx = [SmCtx(), SmCtx()]
        for i in range(NUM_SM):
            self.tx_fifo[i].clear()
            self.rx_fifo[i].clear()
            self.fe[i].reset()
        self.crc = CrcEngine()
        self.crc_hi_sel = False
        self.sm_en = [False, False]
        self.loop_0_to_1 = False
        self.loop_1_to_0 = False
        self.uo0_as_proto = False
        self.loop_map = [0, 0]
        self.glb_irq = 0
        self.crc_hi_sel = False
        self.out_bus = [0, 0]
        self.oe_bus = [0, 0]
        self.uio_out = 0
        self.uio_oe = 0
        self.uo_out = 0
        self.cycle = 0
        self._init_pipeline_state()
        self._resolve_pins()

    def soft_reset(self) -> None:
        """Reset runtime state & FIFOs while preserving IMEM and CSR config."""
        for i in range(NUM_SM):
            self.ctx[i] = SmCtx(pc=self.cfg[i].jmp_base)
            self.tx_fifo[i].clear()
            self.rx_fifo[i].clear()
            self.fe[i].reset()
        self.glb_irq = 0
        self.crc_hi_sel = False
        self.out_bus = [0, 0]
        self.oe_bus = [0, 0]
        self._init_pipeline_state()
        self._resolve_pins()

    def load_program(
        self,
        words: Sequence[int],
        *,
        addr: int = 0,
        sm: Optional[int] = None,
        wrap_bot: Optional[int] = None,
        wrap_top: Optional[int] = None,
        sideset_cnt: Optional[int] = None,
        jmp_base: Optional[int] = None,
    ) -> None:
        for i, w in enumerate(words):
            if not (0 <= addr + i < IMEM_DEPTH):
                raise ValueError(f"IMEM overflow at {addr + i}")
            self.imem[addr + i] = w & 0xFFFF
        if sm is not None:
            c = self.cfg[sm]
            if wrap_bot is not None:
                c.wrap_bot = wrap_bot & 0xFF
                self.ctx[sm].pc = c.wrap_bot
            else:
                self.ctx[sm].pc = addr & 0xFF
            if wrap_top is not None:
                c.wrap_top = wrap_top & 0xFF
            if sideset_cnt is not None:
                c.sideset_cnt = sideset_cnt & 0x3
            if jmp_base is not None:
                c.jmp_base = jmp_base & 0xFF

    def push_tx(self, sm: int, data: int | Sequence[int] | bytes) -> bool:
        if isinstance(data, int):
            return self.tx_fifo[sm].push(data)
        ok = True
        for b in data:
            ok = self.tx_fifo[sm].push(b) and ok
        return ok

    def pull_rx(self, sm: int) -> Optional[int]:
        return self.rx_fifo[sm].pop()

    # ------------------------------------------------------------------
    # CSR Read / Write (matches Section 6 of docs/architecture.md)
    # ------------------------------------------------------------------

    def write_csr(self, addr: int, val: int) -> None:
        addr &= 0xFF
        val &= 0xFF
        if addr == CSR_GLB_CTRL:
            self.sm_en[0] = bool(val & 0x01)
            self.sm_en[1] = bool(val & 0x02)
            step_pulse = bool(val & 0x04)
            if val & 0x08:
                self.soft_reset()
            self.loop_0_to_1 = bool(val & 0x10)
            self.loop_1_to_0 = bool(val & 0x20)
            self.uo0_as_proto = bool(val & 0x40)
            if step_pulse:
                self.step(emul_en=True, force_step=True)
        elif addr == CSR_GLB_IRQ:
            # RW1C
            self.glb_irq &= (~val) & 0xFF
        elif addr == CSR_GLB_LOOP_MAP:
            self.loop_map[0] = val & 0x0F
            self.loop_map[1] = (val >> 4) & 0x0F
        elif addr == CSR_SM0_CLKDIV_FRAC:
            self.cfg[0].clkdiv_frac = val & 0xFF
        elif addr == CSR_SM1_CLKDIV_FRAC:
            self.cfg[1].clkdiv_frac = val & 0xFF
        elif CSR_SM0_BASE <= addr < CSR_SM0_BASE + 0x10:
            self._write_sm_csr(0, addr - CSR_SM0_BASE, val)
        elif CSR_SM1_BASE <= addr < CSR_SM1_BASE + 0x10:
            self._write_sm_csr(1, addr - CSR_SM1_BASE, val)
        else:
            raise ValueError(f"Unknown or read-only CSR 0x{addr:02X}")

    def _write_sm_csr(self, sm: int, off: int, val: int) -> None:
        c = self.cfg[sm]
        if off == OFF_CLKDIV_LO:
            c.clkdiv = (c.clkdiv & 0xFF00) | val
        elif off == OFF_CLKDIV_HI:
            c.clkdiv = (c.clkdiv & 0x00FF) | (val << 8)
        elif off == OFF_PIN_BASE:
            c.in_base = val & 0x0F
            c.out_base = (val >> 4) & 0x0F
        elif off == OFF_PIN_BASE2:
            c.set_base = val & 0x0F
            c.sideset_base = (val >> 4) & 0x0F
        elif off == OFF_PIN_CNT:
            c.out_cnt_m1 = val & 0x07
            c.set_cnt_m1 = (val >> 3) & 0x07
            c.sideset_cnt = (val >> 6) & 0x03
        elif off == OFF_PIN_JMP:
            c.jmp_pin = val & 0x0F
            c.od_en = bool((val >> 4) & 1)
        elif off == OFF_EXEC_WRAP:
            c.wrap_top = val & 0xFF
        elif off == OFF_EXEC_WRAP2:
            c.wrap_bot = val & 0xFF
        elif off == OFF_JMP_BASE:
            c.jmp_base = val & 0xFF
        elif off == OFF_SHIFT_CTRL:
            c.in_right = bool(val & 0x01)
            c.out_right = bool(val & 0x02)
            c.autopush = bool(val & 0x04)
            c.autopull = bool(val & 0x08)
            c.push_thresh = (val >> 4) & 0x0F
        elif off == OFF_FE_CFG0:
            c.codec_mode = val & 0x03
            c.diff_en = bool((val >> 2) & 1)
            c.inv_tx = bool((val >> 3) & 1)
            c.inv_rx = bool((val >> 4) & 1)
            c.fe_tx_en = bool((val >> 5) & 1)
            c.fe_rx_en = bool((val >> 6) & 1)
            c.dpll_en = bool((val >> 7) & 1)
        elif off == OFF_FE_CFG1:
            c.stuff_n = val & 0x07
            c.stuff_pol = (val >> 3) & 1
            c.dpll_gain = (val >> 4) & 0x07
            c.stuff_both_pol = bool((val >> 7) & 1)
        elif off == OFF_FE_PERIOD_LO:
            c.fe_period_q8_4 = (c.fe_period_q8_4 & 0xFF00) | val
        elif off == OFF_FE_PERIOD_HI:
            c.fe_period_q8_4 = (c.fe_period_q8_4 & 0x00FF) | (val << 8)
        elif off == OFF_FE_PIN:
            c.fe_out_pin = val & 0x0F
            c.fe_in_pin = (val >> 4) & 0x0F
        elif off == OFF_STATUS_CFG:
            c.status_sel = val & 0x0F
        else:
            raise ValueError(f"Unknown SM CSR offset 0x{off:02X}")

    def read_csr(self, addr: int) -> int:
        addr &= 0xFF
        if addr == CSR_GLB_CTRL:
            return (
                (1 if self.sm_en[0] else 0)
                | ((1 if self.sm_en[1] else 0) << 1)
                | ((1 if self.loop_0_to_1 else 0) << 4)
                | ((1 if self.loop_1_to_0 else 0) << 5)
                | ((1 if self.uo0_as_proto else 0) << 6)
            )
        if addr == CSR_GLB_STATUS:
            return (
                (1 if self.sm_en[0] else 0)
                | ((1 if self.sm_en[1] else 0) << 1)
                | ((1 if self.tx_fifo[0].full else 0) << 2)
                | ((1 if self.tx_fifo[1].full else 0) << 3)
                | ((1 if self.tx_fifo[0].empty else 0) << 4)
                | ((1 if self.tx_fifo[1].empty else 0) << 5)
                | ((1 if self.rx_fifo[0].empty else 0) << 6)
                | ((1 if self.rx_fifo[1].empty else 0) << 7)
            )
        if addr == CSR_GLB_STATUS2:
            return (
                (1 if self.rx_fifo[0].full else 0)
                | ((1 if self.rx_fifo[1].full else 0) << 1)
                | ((1 if self.fe[0].stuff_err else 0) << 2)
                | ((1 if self.fe[1].stuff_err else 0) << 3)
                | ((1 if self.fe[0].se0_det else 0) << 4)
                | ((1 if self.fe[1].se0_det else 0) << 5)
                | ((1 if self.fe[0].rx_byte_valid else 0) << 6)
                | ((1 if self.fe[1].rx_byte_valid else 0) << 7)
            )
        if addr == CSR_GLB_IRQ:
            return self.glb_irq & 0xFF
        if addr == CSR_GLB_LOOP_MAP:
            return (self.loop_map[0] & 0xF) | ((self.loop_map[1] & 0xF) << 4)
        if addr == CSR_SM0_PC:
            return self.ctx[0].pc & 0xFF
        if addr == CSR_SM1_PC:
            return self.ctx[1].pc & 0xFF
        if addr == CSR_FIFO_LVL_0:
            tx_sat = min(self.tx_fifo[0].count, 0xF)
            rx_sat = min(self.rx_fifo[0].count, 0xF)
            return ((rx_sat & 0xF) << 4) | (tx_sat & 0xF)
        if addr == CSR_FIFO_LVL_1:
            tx_sat = min(self.tx_fifo[1].count, 0xF)
            rx_sat = min(self.rx_fifo[1].count, 0xF)
            return ((rx_sat & 0xF) << 4) | (tx_sat & 0xF)
        if addr == 0x0E:
            return self.tx_fifo[0].count & 0x1F
        if addr == 0x0F:
            return self.rx_fifo[0].count & 0x1F
        if addr == 0x10:
            return self.tx_fifo[1].count & 0x1F
        if addr == 0x11:
            return self.rx_fifo[1].count & 0x1F
        if addr == CSR_SM0_CLKDIV_FRAC:
            return self.cfg[0].clkdiv_frac & 0xFF
        if addr == CSR_SM1_CLKDIV_FRAC:
            return self.cfg[1].clkdiv_frac & 0xFF
        if CSR_SM0_BASE <= addr < CSR_SM0_BASE + 0x10:
            return self._read_sm_csr(0, addr - CSR_SM0_BASE)
        if CSR_SM1_BASE <= addr < CSR_SM1_BASE + 0x10:
            return self._read_sm_csr(1, addr - CSR_SM1_BASE)
        raise ValueError(f"Unknown CSR 0x{addr:02X}")

    def _read_sm_csr(self, sm: int, off: int) -> int:
        c = self.cfg[sm]
        if off == OFF_CLKDIV_LO:
            return c.clkdiv & 0xFF
        if off == OFF_CLKDIV_HI:
            return (c.clkdiv >> 8) & 0xFF
        if off == OFF_PIN_BASE:
            return (c.in_base & 0xF) | ((c.out_base & 0xF) << 4)
        if off == OFF_PIN_BASE2:
            return (c.set_base & 0xF) | ((c.sideset_base & 0xF) << 4)
        if off == OFF_PIN_CNT:
            return (c.out_cnt_m1 & 0x7) | ((c.set_cnt_m1 & 0x7) << 3) | ((c.sideset_cnt & 0x3) << 6)
        if off == OFF_PIN_JMP:
            return (c.jmp_pin & 0xF) | ((1 if c.od_en else 0) << 4)
        if off == OFF_EXEC_WRAP:
            return c.wrap_top & 0xFF
        if off == OFF_EXEC_WRAP2:
            return c.wrap_bot & 0xFF
        if off == OFF_JMP_BASE:
            return c.jmp_base & 0xFF
        if off == OFF_SHIFT_CTRL:
            return (
                (1 if c.in_right else 0)
                | ((1 if c.out_right else 0) << 1)
                | ((1 if c.autopush else 0) << 2)
                | ((1 if c.autopull else 0) << 3)
                | ((c.push_thresh & 0xF) << 4)
            )
        if off == OFF_FE_CFG0:
            return (
                (c.codec_mode & 0x3)
                | ((1 if c.diff_en else 0) << 2)
                | ((1 if c.inv_tx else 0) << 3)
                | ((1 if c.inv_rx else 0) << 4)
                | ((1 if c.fe_tx_en else 0) << 5)
                | ((1 if c.fe_rx_en else 0) << 6)
                | ((1 if c.dpll_en else 0) << 7)
            )
        if off == OFF_FE_CFG1:
            return (
                (c.stuff_n & 0x7)
                | ((c.stuff_pol & 1) << 3)
                | ((c.dpll_gain & 0x7) << 4)
                | ((1 if c.stuff_both_pol else 0) << 7)
            )
        if off == OFF_FE_PERIOD_LO:
            return c.fe_period_q8_4 & 0xFF
        if off == OFF_FE_PERIOD_HI:
            return (c.fe_period_q8_4 >> 8) & 0xFF
        if off == OFF_FE_PIN:
            return (c.fe_out_pin & 0xF) | ((c.fe_in_pin & 0xF) << 4)
        if off == OFF_STATUS_CFG:
            return c.status_sel & 0xF
        raise ValueError(f"Unknown SM CSR offset 0x{off:02X}")

    # ------------------------------------------------------------------
    # Pin / Open-Drain / Loopback Resolution
    # ------------------------------------------------------------------

    def _sm_in_bus(self, sm: int) -> int:
        # in_bus[15:0] = {4'b0, loopback_bit, ui_in[7:5], uio_in[7:0]}
        loop_bit = 0
        if sm == 1 and self.loop_0_to_1:
            loop_bit = (self.out_bus[0] >> self.loop_map[0]) & 1
        elif sm == 0 and self.loop_1_to_0:
            loop_bit = (self.out_bus[1] >> self.loop_map[1]) & 1
        return ((loop_bit & 1) << 11) | ((self.ext_ui_in_proto & 0x7) << 8) | (self.uio_in & 0xFF)

    def _apply_pin_write(self, sm: int, base: int, count: int, value: int) -> None:
        ctx = self.ctx[sm]
        for i in range(count):
            pin = (base + i) & 0xF
            bit = (value >> i) & 1
            mask = 1 << pin
            ctx.out_val = (ctx.out_val & ~mask) | (bit << pin)

    def _apply_pindir_write(self, sm: int, base: int, count: int, value: int) -> None:
        ctx = self.ctx[sm]
        for i in range(count):
            pin = (base + i) & 0xF
            bit = (value >> i) & 1
            mask = 1 << pin
            ctx.out_oe = (ctx.out_oe & ~mask) | (bit << pin)

    def _compute_sm_bus(self, sm: int, fe_tuple: Tuple[int, int, int, int] = (0, 0, 0, 0)) -> Tuple[int, int]:
        """Compute physical (out_bus, oe_bus) for one SM after OD/FE transforms."""
        c = self.cfg[sm]
        ctx = self.ctx[sm]
        raw_out = ctx.out_val & 0xFFFF
        raw_oe = ctx.out_oe & 0xFFFF

        fe_omask, fe_oval, fe_oemask, fe_oeval = fe_tuple
        if fe_omask:
            raw_out = (raw_out & ~fe_omask) | (fe_oval & fe_omask)
        if fe_oemask:
            raw_oe = (raw_oe & ~fe_oemask) | (fe_oeval & fe_oemask)

        if c.od_en:
            # Open-drain: out=0, oe=~val for pins controlled by SM (where raw_oe=1 or FE)
            phys_out = 0
            phys_oe = (~raw_out) & raw_oe
            return phys_out, phys_oe
        return raw_out, raw_oe

    def _resolve_pins(self, fe_tuples: Optional[List[Tuple[int, int, int, int]]] = None) -> None:
        if fe_tuples is None:
            fe_tuples = [(0, 0, 0, 0), (0, 0, 0, 0)]
        for sm in range(NUM_SM):
            self.out_bus[sm], self.oe_bus[sm] = self._compute_sm_bus(sm, fe_tuples[sm])

        # Resolve uio[7:0] (wired-AND when multiple drivers active; pullup when none)
        comb_oe = 0
        comb_out = 0
        resolved_in = 0
        for bit in range(8):
            drivers: List[int] = []
            sm_oe_any = False
            sm_val = 0
            for sm in range(NUM_SM):
                if (self.oe_bus[sm] >> bit) & 1:
                    v = (self.out_bus[sm] >> bit) & 1
                    drivers.append(v)
                    sm_oe_any = True
                    sm_val = v
            if sm_oe_any:
                comb_oe |= 1 << bit
                comb_out |= (0 if 0 in drivers else 1) << bit
            if (self.ext_uio_oe >> bit) & 1:
                drivers.append((self.ext_uio_out >> bit) & 1)
            if drivers:
                resolved_in |= (0 if 0 in drivers else 1) << bit
            else:
                resolved_in |= ((self.uio_pullup >> bit) & 1) << bit

        self.uio_oe = comb_oe
        self.uio_out = comb_out
        self.uio_in = resolved_in

        # Resolve uo_out[7:0] = combined out_bus[15:8] (dedicated outputs; no OE gate;
        # matches tt_um_wayne_protocol_emulator.sv where pins 15:8 have no uio_oe register)
        self.uo_out = ((self.out_bus[0] | self.out_bus[1]) >> 8) & 0xFF

    # ------------------------------------------------------------------
    # Status helper
    # ------------------------------------------------------------------

    def _status_bit(self, sm: int) -> int:
        sel = self.cfg[sm].status_sel & 0xF
        if sel == 0:
            return 1 if self.tx_fifo[sm].empty else 0
        if sel == 1:
            return 1 if self.rx_fifo[sm].full else 0
        if sel == 2:
            return 1 if self.fe[sm].rx_byte_valid else 0
        if sel == 3:
            return 1 if self.fe[sm].tx_ready else 0
        if sel == 4:
            return 1 if self.fe[sm].se0_det else 0
        if sel == 5:
            return 1 if self.fe[sm].stuff_err else 0
        if sel == 6:
            return 1 if self.fe[sm].dpll_lock else 0
        if sel == 7:
            return 1 if self.fe[sm].rx_bit_data else 0
        if sel == 8:
            return 1 if self.fe[sm].dpll_unlock else 0
        if sel == 9:
            return 1 if self.fe[sm].rx_bit_valid else 0
        return 0

    # ------------------------------------------------------------------
    # Core execution step (1 clock cycle @ 60 MHz)
    # ------------------------------------------------------------------

    def step(self, emul_en: bool = True, force_step: bool = False) -> None:
        """Advance the entire ChronoWire chip by 1 clock cycle."""
        self.cycle += 1
        if self.pipeline_2stage:
            self._step_pipeline_2stage(emul_en=emul_en, force_step=force_step)
            return
        if not emul_en and not force_step:
            return

        fe_tuples: List[Tuple[int, int, int, int]] = [(0, 0, 0, 0), (0, 0, 0, 0)]
        in_buses = [self._sm_in_bus(0), self._sm_in_bus(1)]

        for sm in range(NUM_SM):
            if not (self.sm_en[sm] or force_step):
                continue
            self.ctx[sm].ts_cnt = (self.ctx[sm].ts_cnt + 1) & 0xFFFF
            fe_tuples[sm] = self.fe[sm].step(self.cfg[sm], in_buses[sm])
            self._step_sm(sm, in_buses[sm])

        self._resolve_pins(fe_tuples)

    def _step_pipeline_2stage(self, emul_en: bool = True, force_step: bool = False) -> None:
        """2-stage Fetch/Execute barrel step mirroring cw_sm_barrel.sv exactly."""
        en = [emul_en and self.sm_en[0], emul_en and self.sm_en[1]]
        in_buses = [self._sm_in_bus(0), self._sm_in_bus(1)]

        # Stage 1: Fetch arbitration (single IMEM port, 1-cycle same-SM hazard)
        busy = [self.exec_valid_q and (self.act_sm_q == s) for s in (0, 1)]
        rdy_run = [en[s] and self.clkdiv_zero_q[s] for s in (0, 1)]
        rdy_step = [(not en[s]) and (force_step or self.pend_step_q[s]) for s in (0, 1)]
        rdy = [(rdy_run[s] or rdy_step[s]) and (not busy[s]) for s in (0, 1)]

        slot_pref = (self.wheel_cfg >> self.slot_q) & 1
        fetch_valid = False
        fetch_sm = slot_pref
        if rdy[0] or rdy[1]:
            other = 1 - slot_pref
            if rdy[slot_pref]:
                fetch_sm = slot_pref
                fetch_valid = True
            elif self.auto_skip and rdy[other]:
                fetch_sm = other
                fetch_valid = True
        fetch_is_step = (not en[fetch_sm]) and rdy_step[fetch_sm]
        fetched_ir = self.imem[self.ctx[fetch_sm].pc & 0xFF] if fetch_valid else 0

        # Stage 2: Execute registered instruction (squash if halted run instr)
        exec_valid = self.exec_valid_q and (self.exec_is_step_q or en[self.act_sm_q])
        act_sm = self.act_sm_q
        self._crc_sm_rst = False
        self._crc_sm_bit_v = False
        self._crc_sm_bit = 0
        self._crc_sm_word_v = False
        self._crc_sm_word_data = 0
        self._crc_sm_word_cnt_m1 = 0
        fe_tuples: List[Tuple[int, int, int, int]] = [(0, 0, 0, 0), (0, 0, 0, 0)]
        for s in (0, 1):
            self.ctx[s].stalled = False
            if en[s] or (exec_valid and act_sm == s):
                self.ctx[s].ts_cnt = (self.ctx[s].ts_cnt + 1) & 0xFFFF
            if en[s] or force_step:
                fe_tuples[s] = self.fe[s].step(self.cfg[s], in_buses[s])

        if exec_valid:
            if self.ctx[act_sm].delay_cnt > 0:
                self.ctx[act_sm].delay_cnt -= 1
            else:
                self._exec_instr(act_sm, self.ir_q, in_buses[act_sm])

        # Advance shared CRC engine SM pipeline (matches cw_crc_lfsr.sv)
        self.crc.step_sm_cycle(
            sm_rst=self._crc_sm_rst,
            sm_bit_valid=self._crc_sm_bit_v,
            sm_bit=self._crc_sm_bit,
            sm_word_valid=self._crc_sm_word_v,
            sm_word_data=self._crc_sm_word_data,
            sm_word_cnt_m1=self._crc_sm_word_cnt_m1,
        )

        # Sequential pipeline / wheel / pending-step / Q16.8 clkdiv updates
        self.exec_valid_q = fetch_valid
        if fetch_valid:
            self.exec_is_step_q = fetch_is_step
            self.act_sm_q = fetch_sm
            self.ir_q = fetched_ir
        self.slot_q = 0 if (not en[0] and not en[1]) else ((self.slot_q + 1) & 3)
        for s in (0, 1):
            fsel = fetch_valid and (fetch_sm == s)
            if en[s]:
                self.pend_step_q[s] = False
            elif force_step:
                self.pend_step_q[s] = not fsel
            elif fsel:
                self.pend_step_q[s] = False
            if fsel:
                base_div = self.cfg[s].clkdiv & 0xFFFF
                frac_sum = (self.frac_acc_q[s] & 0xFF) + (self.cfg[s].clkdiv_frac & 0xFF)
                reload = (base_div + 1) if (frac_sum >= 256 and base_div != 0xFFFF) else base_div
                self.ctx[s].clkdiv_cnt = reload
                self.clkdiv_zero_q[s] = (reload == 0)
                self.frac_acc_q[s] = frac_sum & 0xFF
            elif en[s] and not self.clkdiv_zero_q[s]:
                self.ctx[s].clkdiv_cnt = (self.ctx[s].clkdiv_cnt - 1) & 0xFFFF
                self.clkdiv_zero_q[s] = (self.ctx[s].clkdiv_cnt == 0)

        self._resolve_pins(fe_tuples)

    def run(self, cycles: int, emul_en: bool = True) -> None:
        for _ in range(cycles):
            self.step(emul_en=emul_en)

    def _step_sm(self, sm: int, in_bus: int) -> None:
        c = self.cfg[sm]
        ctx = self.ctx[sm]
        ctx.stalled = False

        # Clock divider
        if ctx.clkdiv_cnt > 0:
            ctx.clkdiv_cnt -= 1
            return
        ctx.clkdiv_cnt = c.clkdiv & 0xFFFF

        # Post-instruction inline delay
        if ctx.delay_cnt > 0:
            ctx.delay_cnt -= 1
            return

        # Fetch
        instr = self.imem[ctx.pc & 0xFF]
        self._exec_instr(sm, instr, in_bus)

    def _exec_instr(self, sm: int, instr: int, in_bus: int) -> None:
        c = self.cfg[sm]
        ctx = self.ctx[sm]
        ctx.last_instr = instr
        op = (instr >> 13) & 0x7
        ss_del = (instr >> 8) & 0x1F
        payload = instr & 0xFF

        delay_bits = 5 - c.sideset_cnt
        instr_delay = ss_del & ((1 << delay_bits) - 1)
        side_val = (ss_del >> delay_bits) if c.sideset_cnt > 0 else 0

        stalled = False
        jumped = False
        next_pc = ctx.pc

        if op == OP_JMP:
            cond = (payload >> 5) & 0x7
            target = (c.jmp_base + (payload & 0x1F)) & 0xFF
            take = False
            if cond == 0:  # ALWAYS
                take = True
            elif cond == 1:  # !X
                take = (ctx.x == 0)
            elif cond == 2:  # X--
                take = (ctx.x != 0)
                ctx.x = (ctx.x - 1) & 0xFFFF
            elif cond == 3:  # !Y
                take = (ctx.y == 0)
            elif cond == 4:  # Y--
                take = (ctx.y != 0)
                ctx.y = (ctx.y - 1) & 0xFFFF
            elif cond == 5:  # X!=Y
                take = (ctx.x != ctx.y)
            elif cond == 6:  # PIN
                take = bool((in_bus >> (c.jmp_pin & 0xF)) & 1)
            elif cond == 7:  # !OSRE
                take = (ctx.osr_cnt != 0)
            if take:
                next_pc = target
                jumped = True

        elif op == OP_WAIT:
            pol = (payload >> 7) & 1
            src = (payload >> 5) & 0x3
            idx = payload & 0x1F
            val = 0
            if src == 0:  # GPIO
                val = (in_bus >> (idx & 0xF)) & 1
            elif src == 1:  # PIN
                val = (in_bus >> ((c.in_base + (idx & 0xF)) & 0xF)) & 1
            elif src == 2:  # IRQ
                irq_i = idx & 0x7
                val = (self.glb_irq >> irq_i) & 1
                if val == pol and (idx & 0x10):
                    self.glb_irq &= ~(1 << irq_i)
            elif src == 3:  # FE_EVENT
                val = self.fe[sm].get_event(idx & 0x7)
            if val != pol:
                stalled = True

        elif op == OP_IN:
            src = (payload >> 5) & 0x7
            cnt = payload & 0x1F
            cnt = 16 if cnt == 0 else cnt
            mask = (1 << cnt) - 1

            # If autopush is enabled and threshold already reached with RX FIFO full, stall
            if c.autopush and ctx.isr_cnt >= c.eff_push_thresh and self.rx_fifo[sm].full:
                stalled = True
            else:
                val = 0
                if src == 0:  # PINS
                    for i in range(cnt):
                        val |= ((in_bus >> ((c.in_base + i) & 0xF)) & 1) << i
                elif src == 1:  # X
                    val = ctx.x & mask
                elif src == 2:  # Y
                    val = ctx.y & mask
                elif src == 3:  # NULL
                    val = 0
                elif src == 4:  # STATUS (all-1s when asserted, matching MOV STATUS & RTL)
                    val = 0xFFFF if self._status_bit(sm) else 0
                elif src == 5:  # FE_RX
                    if cnt == 1:
                        val = self.fe[sm].pop_rx_bit() & 1
                    else:
                        val = self.fe[sm].pop_rx_byte() & mask
                elif src == 6:  # TIMESTAMP
                    val = ctx.ts_latch & mask
                elif src == 7:  # CRC_LO / CRC_HI (selected by CTRL CRC_SEL_LO/HI)
                    crc_win = ((self.crc.result >> 16) if self.crc_hi_sel else self.crc.result) & 0xFFFF
                    val = crc_win & mask

                if c.in_right:
                    new_isr = (((val & mask) << (16 - cnt)) | (ctx.isr >> cnt)) & 0xFFFF
                else:
                    new_isr = ((ctx.isr << cnt) | (val & mask)) & 0xFFFF
                new_isr_cnt = min(16, ctx.isr_cnt + cnt)

                if c.autopush and new_isr_cnt >= c.eff_push_thresh:
                    if self.rx_fifo[sm].full:
                        stalled = True
                    else:
                        push_byte = (
                            (new_isr >> 8) & 0xFF
                            if (c.in_right and c.eff_push_thresh <= 8)
                            else (new_isr & 0xFF)
                        )
                        self.rx_fifo[sm].push(push_byte)
                        ctx.isr = 0
                        ctx.isr_cnt = 0
                else:
                    ctx.isr = new_isr
                    ctx.isr_cnt = new_isr_cnt

        elif op == OP_OUT:
            dst = (payload >> 5) & 0x7
            cnt = payload & 0x1F
            cnt = 16 if cnt == 0 else cnt
            mask = (1 << cnt) - 1

            # Stall on OUT FE_TX when front-end is not ready (before pre-shift autopull)
            if dst == 6 and not self.fe[sm].tx_ready:
                stalled = True
            elif c.autopull and ctx.osr_cnt == 0 and self.tx_fifo[sm].empty:
                stalled = True
            else:
                # Pre-shift autopull when OSR is already empty
                did_pre_autopull = False
                if c.autopull and ctx.osr_cnt == 0:
                    popped = self.tx_fifo[sm].pop()
                    ctx.osr = (popped or 0) & 0xFF
                    ctx.osr_cnt = 8
                    did_pre_autopull = True

                if c.out_right:
                    val = ctx.osr & mask
                    ctx.osr = (ctx.osr >> cnt) & 0xFFFF
                else:
                    # MSB-first relative to valid bits in OSR[osr_cnt-1:0] (matches cw_sm_core.sv)
                    out_shift = (ctx.osr_cnt - cnt) if ctx.osr_cnt > cnt else 0
                    val = (ctx.osr >> out_shift) & mask
                    ctx.osr = 0 if out_shift == 0 else (ctx.osr & ((1 << out_shift) - 1))
                ctx.osr_cnt = max(0, ctx.osr_cnt - cnt)

                if dst == 0:  # PINS
                    self._apply_pin_write(sm, c.out_base, c.out_cnt_m1 + 1, val)
                elif dst == 1:  # X
                    ctx.x = val & 0xFFFF
                elif dst == 2:  # Y
                    ctx.y = val & 0xFFFF
                elif dst == 3:  # NULL
                    pass
                elif dst == 4:  # PINDIRS
                    self._apply_pindir_write(sm, c.out_base, c.out_cnt_m1 + 1, val)
                elif dst == 5:  # PC
                    next_pc = (c.jmp_base + (val & 0x1F)) & 0xFF
                    jumped = True
                elif dst == 6:  # FE_TX (clamped to 1..8 bits, ordered by out_right)
                    eff_cnt = 8 if cnt >= 8 else cnt
                    slice_v = val & ((1 << eff_cnt) - 1)
                    word_lsb = slice_v if c.out_right else bitrev(slice_v, eff_cnt)
                    self.fe[sm].enqueue_tx_bits(word_lsb, eff_cnt)
                elif dst == 7:  # CRC (clamped to 1..8 bits, ordered by out_right)
                    eff_cnt = 8 if cnt >= 8 else cnt
                    slice_v = val & ((1 << eff_cnt) - 1)
                    word_lsb = slice_v if c.out_right else bitrev(slice_v, eff_cnt)
                    if self.pipeline_2stage:
                        if eff_cnt == 1:
                            self._crc_sm_bit_v = True
                            self._crc_sm_bit = word_lsb & 1
                        else:
                            self._crc_sm_word_v = True
                            self._crc_sm_word_data = word_lsb & 0xFF
                            self._crc_sm_word_cnt_m1 = eff_cnt - 1
                    else:
                        for i in range(eff_cnt):
                            self.crc.feed_bit((word_lsb >> i) & 1)

                # Eager post-shift autopull (skipped if pre-shift autopull already ran this cycle)
                if not did_pre_autopull and c.autopull and ctx.osr_cnt == 0 and not self.tx_fifo[sm].empty:
                    popped = self.tx_fifo[sm].pop()
                    if popped is not None:
                        ctx.osr = popped & 0xFF
                        ctx.osr_cnt = 8

        elif op == OP_PUSH_PULL:
            is_pull = bool((payload >> 7) & 1)
            iff = bool((payload >> 6) & 1)
            blk = bool((payload >> 5) & 1)
            if not is_pull:
                # PUSH: ISR[7:0] -> RX FIFO, clear ISR
                if iff and ctx.isr_cnt < c.eff_push_thresh:
                    pass
                elif self.rx_fifo[sm].full:
                    if blk:
                        stalled = True
                    else:
                        ctx.isr = 0
                        ctx.isr_cnt = 0
                else:
                    self.rx_fifo[sm].push(ctx.isr & 0xFF)
                    ctx.isr = 0
                    ctx.isr_cnt = 0
            else:
                # PULL: TX FIFO -> OSR[7:0], osr_cnt = 8 (if empty & !blk, load X[7:0])
                if iff and ctx.osr_cnt != 0:
                    pass
                elif self.tx_fifo[sm].empty:
                    if blk:
                        stalled = True
                    else:
                        ctx.osr = ctx.x & 0xFF
                        ctx.osr_cnt = 8
                else:
                    popped = self.tx_fifo[sm].pop()
                    ctx.osr = (popped or 0) & 0xFF
                    ctx.osr_cnt = 8

        elif op == OP_MOV:
            dst = (payload >> 5) & 0x7
            mop = (payload >> 3) & 0x3
            src = payload & 0x7
            if src == 0:  # PINS (rotated right by in_base, matching RTL read_pins_shifted)
                val = (((in_bus << 16) | in_bus) >> (c.in_base & 0xF)) & 0xFFFF
            elif src == 1:  # X
                val = ctx.x & 0xFFFF
            elif src == 2:  # Y
                val = ctx.y & 0xFFFF
            elif src == 3:  # ISR
                val = ctx.isr & 0xFFFF
            elif src == 4:  # OSR
                val = ctx.osr & 0xFFFF
            elif src == 5:  # STATUS
                val = 0xFFFF if self._status_bit(sm) else 0
            elif src == 6:  # CRC_LO / CRC_HI (selected by CTRL CRC_SEL_LO/HI)
                val = ((self.crc.result >> 16) if self.crc_hi_sel else self.crc.result) & 0xFFFF
            elif src == 7:  # TS_LO
                val = ctx.ts_latch & 0xFFFF
            else:
                val = 0

            if mop == 1:  # INV
                val = (~val) & 0xFFFF
            elif mop == 2:  # BITREV
                val = bitrev(val, 16)

            if dst == 0:  # PINS
                self._apply_pin_write(sm, c.out_base, c.out_cnt_m1 + 1, val)
            elif dst == 1:  # X
                ctx.x = val & 0xFFFF
            elif dst == 2:  # Y
                ctx.y = val & 0xFFFF
            elif dst == 3:  # ISR
                ctx.isr = val & 0xFFFF
                ctx.isr_cnt = 0
            elif dst == 4:  # OSR
                ctx.osr = val & 0xFFFF
                ctx.osr_cnt = 16
            elif dst == 5:  # STATUS (RO)
                pass
            elif dst == 6:  # CRC_LO (RO)
                pass
            elif dst == 7:  # TS_LO (RO)
                pass

        elif op == OP_IRQ_CTRL:
            is_ctrl = bool((payload >> 7) & 1)
            if is_ctrl:
                cmd = payload & 0x1F
                if cmd == 0:  # FE_FLUSH
                    self.fe[sm].flush()
                elif cmd == 1:  # FE_EOP
                    self.fe[sm].trigger_eop()
                elif cmd == 2:  # CRC_RST
                    self.crc_hi_sel = False
                    if self.pipeline_2stage:
                        self._crc_sm_rst = True
                    else:
                        self.crc.reset()
                elif cmd == 3:  # TS_RST
                    ctx.ts_cnt = 0
                elif cmd == 4:  # TS_SNAP
                    ctx.ts_latch = ctx.ts_cnt
                elif cmd == 5:  # CLR_ERR
                    self.fe[sm].clear_errors()
                elif cmd == 6:  # CRC_SEL_LO
                    self.crc_hi_sel = False
                elif cmd == 7:  # CRC_SEL_HI
                    self.crc_hi_sel = True
            else:
                clr = bool((payload >> 6) & 1)
                wait = bool((payload >> 5) & 1)
                idx = payload & 0x7
                mask = 1 << idx
                if clr:
                    self.glb_irq &= ~mask
                    ctx.irq_waiting = False
                elif wait:
                    if not ctx.irq_waiting:
                        self.glb_irq |= mask
                        ctx.irq_waiting = True
                        stalled = True
                    elif self.glb_irq & mask:
                        stalled = True
                    else:
                        ctx.irq_waiting = False
                else:
                    self.glb_irq |= mask

        elif op == OP_SET:
            dst = (payload >> 5) & 0x7
            imm = payload & 0x1F
            if dst == 0:  # PINS
                self._apply_pin_write(sm, c.set_base, c.set_cnt_m1 + 1, imm)
            elif dst == 1:  # X
                ctx.x = imm & 0xFFFF
            elif dst == 2:  # Y
                ctx.y = imm & 0xFFFF
            elif dst == 3:  # PINDIRS
                self._apply_pindir_write(sm, c.set_base, c.set_cnt_m1 + 1, imm)
            elif dst == 4:  # JMP_BASE_LO (preserve upper 3 bits [7:5] for 8-bit IMEM)
                c.jmp_base = (c.jmp_base & 0xE0) | (imm & 0x1F)
            elif dst == 5:  # FE_TX_BIT
                if not self.fe[sm].tx_ready:
                    stalled = True
                else:
                    self.fe[sm].enqueue_tx_bits(imm & 1, 1)

        # Side-set applies immediately (even during stall cycles!) and takes
        # priority over OUT/SET/MOV on overlapping pins (matching cw_sm_exec.sv).
        if c.sideset_cnt > 0:
            self._apply_pin_write(sm, c.sideset_base, c.sideset_cnt, side_val)

        ctx.stalled = stalled
        if not stalled:
            if jumped:
                ctx.pc = next_pc & 0xFF
            elif ctx.pc == c.wrap_top:
                ctx.pc = c.wrap_bot & 0xFF
            else:
                ctx.pc = (ctx.pc + 1) & 0xFF
            ctx.delay_cnt = instr_delay

    # ------------------------------------------------------------------
    # State snapshot for cocotb differential fuzzing
    # ------------------------------------------------------------------

    def snapshot(self) -> Dict[str, object]:
        return {
            "cycle": self.cycle,
            "uio_in": self.uio_in,
            "uio_out": self.uio_out,
            "uio_oe": self.uio_oe,
            "uo_out": self.uo_out,
            "glb_irq": self.glb_irq,
            "crc_state": self.crc.state,
            "crc_result": self.crc.result,
            "crc_hi_sel": self.crc_hi_sel,
            "sm": [
                {
                    "pc": self.ctx[i].pc,
                    "x": self.ctx[i].x,
                    "y": self.ctx[i].y,
                    "osr": self.ctx[i].osr,
                    "isr": self.ctx[i].isr,
                    "osr_cnt": self.ctx[i].osr_cnt,
                    "isr_cnt": self.ctx[i].isr_cnt,
                    "delay_cnt": self.ctx[i].delay_cnt,
                    "clkdiv_cnt": self.ctx[i].clkdiv_cnt,
                    "ts_cnt": self.ctx[i].ts_cnt,
                    "ts_latch": self.ctx[i].ts_latch,
                    "stalled": self.ctx[i].stalled,
                    "tx_fifo": self.tx_fifo[i].contents(),
                    "rx_fifo": self.rx_fifo[i].contents(),
                }
                for i in range(NUM_SM)
            ],
        }
