# SPDX-License-Identifier: Apache-2.0
"""Async cocotb 2.x Host SPI Master BFM for ChronoWire.

Protocol contract (docs/architecture.md v1.0 & src/cw_pkg.sv):
- Mode 0 (CPOL=0, CPHA=0), MSB-first, framed by host_cs_n == 0.
- ui_in[0] = host_mosi, ui_in[1] = host_sck, ui_in[2] = host_cs_n.
- uo_out[0] = host_miso (valid while host_cs_n == 0).
- All writes to ui_in use read-modify-write so sibling bits ui_in[7:3] are preserved.
"""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from cocotb.triggers import ClockCycles

# Pin bit positions on ui_in / uo_out
BIT_MOSI = 0
BIT_SCK = 1
BIT_CS_N = 2
SPI_UI_MASK = (1 << BIT_MOSI) | (1 << BIT_SCK) | (1 << BIT_CS_N)
BIT_MISO = 0

# Host SPI command opcodes (must match src/cw_pkg.sv)
CMD_WRITE_IMEM = 0x01
CMD_READ_IMEM = 0x02
CMD_WRITE_CSR = 0x03
CMD_READ_CSR = 0x04
CMD_PUSH_TX = 0x05
CMD_PULL_RX = 0x06
CMD_CRC_WRITE = 0x07
CMD_CRC_READ = 0x08
CMD_CTRL = 0x0F

# Global CSR addresses (docs/architecture.md section 6)
CSR_GLB_CTRL = 0x00
CSR_GLB_STATUS = 0x01
CSR_GLB_STATUS2 = 0x02
CSR_GLB_IRQ = 0x03
CSR_GLB_LOOP_MAP = 0x04
CSR_SM0_PC = 0x05
CSR_SM1_PC = 0x06
CSR_FIFO_LVL_0 = 0x07
CSR_FIFO_LVL_1 = 0x08
CSR_EDGE_CAP_CTRL = 0x0A
CSR_EDGE_CAP_PIN = 0x0B
CSR_EDGE_CAP_DATA = 0x0C
CSR_EDGE_CAP_STAT = 0x0D
CSR_TX0_CNT_EX = 0x0E
CSR_RX0_CNT_EX = 0x0F
CSR_TX1_CNT_EX = 0x10
CSR_RX1_CNT_EX = 0x11
CSR_FE_ARB_LOST = 0x12
CSR_GLB_CRC_CFG = 0x13

# Per-SM CSR bases and offsets
CSR_SM0_BASE = 0x20
CSR_SM1_BASE = 0x40
CSR_SM0_CLKDIV_FRAC = 0x30
CSR_SM1_CLKDIV_FRAC = 0x50
CSR_SM_CLKDIV_LO = 0x00
CSR_SM_CLKDIV_HI = 0x01
CSR_SM_PIN_BASE = 0x02
CSR_SM_PIN_BASE2 = 0x03
CSR_SM_PIN_CNT = 0x04
CSR_SM_PIN_JMP = 0x05
CSR_SM_EXEC_WRAP = 0x06
CSR_SM_EXEC_WRAP2 = 0x07
CSR_SM_JMP_BASE = 0x08
CSR_SM_SHIFT_CTRL = 0x09
CSR_SM_FE_CFG0 = 0x0A
CSR_SM_FE_CFG1 = 0x0B
CSR_SM_FE_PERIOD_LO = 0x0C
CSR_SM_FE_PERIOD_HI = 0x0D
CSR_SM_FE_PIN = 0x0E
CSR_SM_STATUS_CFG = 0x0F

# Shared CRC/LFSR register indices
CRC_REG_POLY = 0x00
CRC_REG_INIT = 0x01
CRC_REG_XOROUT = 0x02
CRC_REG_CFG = 0x03
CRC_REG_DATA_IN = 0x04
CRC_REG_FAULT_MASK = 0x05
CRC_REG_RESULT = 0x06
CRC_REG_RAW_STATE = 0x07

# Line codec modes (must match src/cw_pkg.sv)
CODEC_RAW = 0
CODEC_NRZI = 1
CODEC_MANCH = 2

# Sizing constants (must match src/cw_pkg.sv)
IMEM_DEPTH = 256
NUM_SM = 2


def _safe_read_int(sig, default: int = 0) -> int:
    """Convert a cocotb LogicArray to int, replacing X/Z bits with default."""
    val = sig.value
    if val.is_resolvable:
        return val.to_unsigned()
    raw = str(val)
    out = 0
    for ch in raw:
        out = (out << 1) | (1 if ch == "1" else (default & 1))
    return out


class HostSpiBFM:
    """Mode 0 SPI master driving ChronoWire's oversampled host interface.

    Timing is expressed in cycles of ``dut.clk`` (60 MHz nominal):
    - ``sck_half_cycles=5`` produces a 6 MHz SCK (well under the 12 MHz limit).
    - Because the DUT oversamples ``ui_in[2:0]`` through 2-FF synchronizers,
      ``sck_half_cycles >= 3`` is recommended so every edge is cleanly captured.
    """

    def __init__(
        self,
        dut,
        sck_half_cycles: int = 5,
        cs_setup_cycles: int = 4,
        cs_hold_cycles: int = 4,
        inter_byte_cycles: int = 0,
        miso_sample_delay: int = 1,
    ) -> None:
        if sck_half_cycles < 1:
            raise ValueError("sck_half_cycles must be >= 1")
        if miso_sample_delay < 0 or miso_sample_delay > sck_half_cycles:
            raise ValueError("miso_sample_delay must be in [0, sck_half_cycles]")
        self.dut = dut
        self.sck_half_cycles = sck_half_cycles
        self.cs_setup_cycles = cs_setup_cycles
        self.cs_hold_cycles = cs_hold_cycles
        self.inter_byte_cycles = inter_byte_cycles
        self.miso_sample_delay = miso_sample_delay

    def _rmw_ui_spi(self, cs_n: int, sck: int, mosi: int) -> None:
        """Read-modify-write only ui_in[2:0] without disturbing ui_in[7:3]."""
        cur = _safe_read_int(self.dut.ui_in, default=0)
        new_spi = (
            ((mosi & 1) << BIT_MOSI)
            | ((sck & 1) << BIT_SCK)
            | ((cs_n & 1) << BIT_CS_N)
        )
        self.dut.ui_in.value = (cur & ~SPI_UI_MASK) | new_spi

    def _sample_miso(self) -> int:
        return (_safe_read_int(self.dut.uo_out, default=0) >> BIT_MISO) & 1

    async def init(self) -> None:
        """Deassert CS_N and park SCK/MOSI low without modifying ui_in[7:3]."""
        self._rmw_ui_spi(cs_n=1, sck=0, mosi=0)
        await ClockCycles(self.dut.clk, 1)

    async def transfer(self, tx_bytes: Sequence[int]) -> list[int]:
        """Execute one full CS_N-framed Mode 0 MSB-first SPI transaction."""
        rx_bytes: list[int] = []
        # Ensure idle SCK=0 before asserting CS_N
        self._rmw_ui_spi(cs_n=1, sck=0, mosi=0)
        await ClockCycles(self.dut.clk, 1)

        if not tx_bytes:
            return rx_bytes

        first_msb = (tx_bytes[0] >> 7) & 1
        self._rmw_ui_spi(cs_n=0, sck=0, mosi=first_msb)
        if self.cs_setup_cycles > 0:
            await ClockCycles(self.dut.clk, self.cs_setup_cycles)

        for byte_idx, tx_val in enumerate(tx_bytes):
            tx_byte = tx_val & 0xFF
            rx_byte = 0
            for bit_idx in range(7, -1, -1):
                mosi_bit = (tx_byte >> bit_idx) & 1
                self._rmw_ui_spi(cs_n=0, sck=0, mosi=mosi_bit)
                await ClockCycles(self.dut.clk, self.sck_half_cycles)

                # Rising edge of SCK (Mode 0 sample edge)
                self._rmw_ui_spi(cs_n=0, sck=1, mosi=mosi_bit)
                if self.miso_sample_delay > 0:
                    await ClockCycles(self.dut.clk, self.miso_sample_delay)
                rx_byte = (rx_byte << 1) | self._sample_miso()

                rem = self.sck_half_cycles - self.miso_sample_delay
                if rem > 0:
                    await ClockCycles(self.dut.clk, rem)

            rx_bytes.append(rx_byte)
            if self.inter_byte_cycles > 0 and byte_idx + 1 < len(tx_bytes):
                next_msb = (tx_bytes[byte_idx + 1] >> 7) & 1
                self._rmw_ui_spi(cs_n=0, sck=0, mosi=next_msb)
                await ClockCycles(self.dut.clk, self.inter_byte_cycles)

        self._rmw_ui_spi(cs_n=0, sck=0, mosi=0)
        if self.cs_hold_cycles > 0:
            await ClockCycles(self.dut.clk, self.cs_hold_cycles)
        self._rmw_ui_spi(cs_n=1, sck=0, mosi=0)
        if self.cs_hold_cycles > 0:
            await ClockCycles(self.dut.clk, self.cs_hold_cycles)

        return rx_bytes

    # ------------------------------------------------------------------
    # ChronoWire Host SPI commands (docs/architecture.md section 4)
    # ------------------------------------------------------------------

    async def write_imem(self, addr: int, words: Sequence[int]) -> None:
        """Auto-increment write of 16-bit instructions (hi byte, then lo byte)."""
        if not (0 <= addr < IMEM_DEPTH):
            raise ValueError(f"IMEM addr {addr} out of range 0..{IMEM_DEPTH - 1}")
        payload = [CMD_WRITE_IMEM, addr & 0xFF]
        for word in words:
            w = word & 0xFFFF
            payload.append((w >> 8) & 0xFF)
            payload.append(w & 0xFF)
        await self.transfer(payload)

    async def read_imem(self, addr: int, count: int) -> list[int]:
        """Auto-increment readback of ``count`` 16-bit instructions."""
        if not (0 <= addr < IMEM_DEPTH):
            raise ValueError(f"IMEM addr {addr} out of range 0..{IMEM_DEPTH - 1}")
        if count < 0:
            raise ValueError("count must be >= 0")
        payload = [CMD_READ_IMEM, addr & 0xFF] + [0x00] * (2 * count)
        rx = await self.transfer(payload)
        data = rx[2:]
        return [(data[2 * i] << 8) | data[2 * i + 1] for i in range(count)]

    async def write_csr(self, addr: int, val: int) -> None:
        """Write an 8-bit global or per-SM CSR."""
        await self.transfer([CMD_WRITE_CSR, addr & 0xFF, val & 0xFF])

    async def read_csr(self, addr: int) -> int:
        """Read an 8-bit global or per-SM CSR / status register."""
        rx = await self.transfer([CMD_READ_CSR, addr & 0xFF, 0x00])
        return rx[2]

    async def push_tx(self, sm: int, data_bytes: Sequence[int]) -> None:
        """Stream bytes into the selected SM's TX FIFO (sm in {0, 1})."""
        if sm not in (0, 1):
            raise ValueError(f"sm must be 0 or 1, got {sm}")
        payload = [CMD_PUSH_TX, sm & 0xFF] + [b & 0xFF for b in data_bytes]
        await self.transfer(payload)

    async def pull_rx(self, sm: int, count: int) -> list[int]:
        """Stream ``count`` bytes out of the selected SM's RX FIFO."""
        if sm not in (0, 1):
            raise ValueError(f"sm must be 0 or 1, got {sm}")
        if count < 0:
            raise ValueError("count must be >= 0")
        payload = [CMD_PULL_RX, sm & 0xFF] + [0x00] * count
        rx = await self.transfer(payload)
        return rx[2:]

    async def crc_write(self, reg: int, val32: int) -> None:
        """Write a 32-bit CRC/LFSR register MSB-first (b3, b2, b1, b0)."""
        v = val32 & 0xFFFFFFFF
        await self.transfer(
            [
                CMD_CRC_WRITE,
                reg & 0xFF,
                (v >> 24) & 0xFF,
                (v >> 16) & 0xFF,
                (v >> 8) & 0xFF,
                v & 0xFF,
            ]
        )

    async def crc_read(self, reg: int) -> int:
        """Read a 32-bit CRC/LFSR register MSB-first."""
        rx = await self.transfer([CMD_CRC_READ, reg & 0xFF, 0x00, 0x00, 0x00, 0x00])
        return (rx[2] << 24) | (rx[3] << 16) | (rx[4] << 8) | rx[5]

    async def ctrl(self, flags: int) -> None:
        """Send CMD_CTRL: [1:0] run mask, [2] step pulse, [3] soft reset, [4] clr IRQs."""
        await self.transfer([CMD_CTRL, flags & 0xFF])

    # ------------------------------------------------------------------
    # Convenience CSR helpers
    # ------------------------------------------------------------------

    @staticmethod
    def sm_csr_base(sm: int) -> int:
        if sm == 0:
            return CSR_SM0_BASE
        if sm == 1:
            return CSR_SM1_BASE
        raise ValueError(f"sm must be 0 or 1, got {sm}")

    async def load_sm_config(self, sm: int, cfg: Mapping[str, int]) -> None:
        """Program all per-SM CSRs for ``sm`` from a dictionary of ``sm_cfg_t`` fields.

        Supported keys (matching ``cw_pkg::sm_cfg_t`` & ``docs/architecture.md``):
          clkdiv (16b)
          in_base, out_base, set_base, sideset_base (4b each)
          out_cnt_m1, set_cnt_m1 (3b each), sideset_cnt (2b)
            (alternatively out_cnt / set_cnt in 1..8 are converted to -1 if *_m1 absent)
          jmp_pin (4b), od_en (1b)
          wrap_top, wrap_bot, jmp_base (8b each)
          in_right, out_right, autopush, autopull (1b each), push_thresh (4b)
          codec_mode (2b), diff_en, inv_tx, inv_rx, fe_tx_en, fe_rx_en, dpll_en (1b each)
          stuff_n (3b), stuff_pol (1b), dpll_gain (3b)
          fe_period_q8_4 (16b)
          fe_out_pin (4b), fe_in_pin (4b)
          status_sel (4b)
        """
        base = self.sm_csr_base(sm)

        def get(key: str, default: int = 0) -> int:
            return int(cfg.get(key, default))

        clkdiv = get("clkdiv", 0) & 0xFFFF
        in_base = get("in_base", 0) & 0xF
        out_base = get("out_base", 0) & 0xF
        set_base = get("set_base", 0) & 0xF
        sideset_base = get("sideset_base", 0) & 0xF

        if "out_cnt_m1" in cfg:
            out_cnt_m1 = get("out_cnt_m1") & 0x7
        else:
            out_cnt_m1 = (max(1, get("out_cnt", 1)) - 1) & 0x7

        if "set_cnt_m1" in cfg:
            set_cnt_m1 = get("set_cnt_m1") & 0x7
        else:
            set_cnt_m1 = (max(1, get("set_cnt", 1)) - 1) & 0x7

        sideset_cnt = get("sideset_cnt", 0) & 0x3
        jmp_pin = get("jmp_pin", 0) & 0xF
        od_en = get("od_en", 0) & 0x1

        wrap_top = get("wrap_top", IMEM_DEPTH - 1) & 0xFF
        wrap_bot = get("wrap_bot", 0) & 0xFF
        jmp_base = get("jmp_base", 0) & 0xFF

        shift_ctrl = (
            (get("in_right", 0) & 0x1)
            | ((get("out_right", 0) & 0x1) << 1)
            | ((get("autopush", 0) & 0x1) << 2)
            | ((get("autopull", 0) & 0x1) << 3)
            | ((get("push_thresh", 0) & 0xF) << 4)
        )

        fe_cfg0 = (
            (get("codec_mode", CODEC_RAW) & 0x3)
            | ((get("diff_en", 0) & 0x1) << 2)
            | ((get("inv_tx", 0) & 0x1) << 3)
            | ((get("inv_rx", 0) & 0x1) << 4)
            | ((get("fe_tx_en", 0) & 0x1) << 5)
            | ((get("fe_rx_en", 0) & 0x1) << 6)
            | ((get("dpll_en", 0) & 0x1) << 7)
        )

        fe_cfg1 = (
            (get("stuff_n", 0) & 0x7)
            | ((get("stuff_pol", 0) & 0x1) << 3)
            | ((get("dpll_gain", 0) & 0x7) << 4)
            | ((get("stuff_both_pol", 0) & 0x1) << 7)
        )

        fe_period = get("fe_period_q8_4", 0) & 0xFFFF
        fe_pin = (get("fe_out_pin", 0) & 0xF) | ((get("fe_in_pin", 0) & 0xF) << 4)
        status_cfg = get("status_sel", 0) & 0xF

        writes = [
            (CSR_SM_CLKDIV_LO, clkdiv & 0xFF),
            (CSR_SM_CLKDIV_HI, (clkdiv >> 8) & 0xFF),
            (CSR_SM_PIN_BASE, in_base | (out_base << 4)),
            (CSR_SM_PIN_BASE2, set_base | (sideset_base << 4)),
            (CSR_SM_PIN_CNT, out_cnt_m1 | (set_cnt_m1 << 3) | (sideset_cnt << 6)),
            (CSR_SM_PIN_JMP, jmp_pin | (od_en << 4)),
            (CSR_SM_EXEC_WRAP, wrap_top),
            (CSR_SM_EXEC_WRAP2, wrap_bot),
            (CSR_SM_JMP_BASE, jmp_base),
            (CSR_SM_SHIFT_CTRL, shift_ctrl),
            (CSR_SM_FE_CFG0, fe_cfg0),
            (CSR_SM_FE_CFG1, fe_cfg1),
            (CSR_SM_FE_PERIOD_LO, fe_period & 0xFF),
            (CSR_SM_FE_PERIOD_HI, (fe_period >> 8) & 0xFF),
            (CSR_SM_FE_PIN, fe_pin),
            (CSR_SM_STATUS_CFG, status_cfg),
        ]
        for off, val in writes:
            await self.write_csr(base + off, val)
        if "clkdiv_frac" in cfg:
            frac_csr = CSR_SM0_CLKDIV_FRAC if sm == 0 else CSR_SM1_CLKDIV_FRAC
            await self.write_csr(frac_csr, get("clkdiv_frac", 0) & 0xFF)

    async def read_sm_pc(self, sm: int) -> int:
        """Read current 7-bit PC for SM0 or SM1."""
        return await self.read_csr(CSR_SM0_PC if sm == 0 else CSR_SM1_PC) & 0xFF

    async def read_fifo_levels(self, sm: int) -> tuple[int, int]:
        """Return ``(rx_cnt, tx_cnt)`` for SM0 or SM1."""
        raw = await self.read_csr(CSR_FIFO_LVL_0 if sm == 0 else CSR_FIFO_LVL_1)
        return ((raw >> 4) & 0xF, raw & 0xF)

    async def read_glb_status(self) -> tuple[int, int]:
        """Return ``(GLB_STATUS, GLB_STATUS2)``."""
        s1 = await self.read_csr(CSR_GLB_STATUS)
        s2 = await self.read_csr(CSR_GLB_STATUS2)
        return (s1, s2)
