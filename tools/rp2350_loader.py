# SPDX-License-Identifier: Apache-2.0
"""ChronoWire RP2350 MicroPython Host SPI Loader & Smoke-Demo Library.

Drives ChronoWire's oversampled Host SPI Mode 0 (CPOL=0, CPHA=0, MSB-first)
slave interface on ``ui_in[2:0]`` / ``uo_out[0]``:
  - ``ui_in[0]`` = ``host_mosi``
  - ``ui_in[1]`` = ``host_sck`` (<= 12 MHz @ 60 MHz clk; <= 8 MHz @ 40 MHz clk)
  - ``ui_in[2]`` = ``host_cs_n`` (active low)
  - ``ui_in[3]`` = ``host_mode`` (keep 0 for normal SPI framing)
  - ``ui_in[4]`` = ``emul_en``   (global SM execution gate, high to run)
  - ``uo_out[0]`` = ``host_miso`` (driven while ``host_cs_n == 0``)

Works identically on:
  1. Tiny Tapeout RP2350 demo board running MicroPython (via ``machine.SPI`` / ``Pin``).
  2. Standard CPython 3 hosts and unit tests (via dependency injection of any
     SPI object providing ``write_readinto(tx, rx)`` or ``transfer(tx_bytes)``).

Zero external dependencies: uses only Python/MicroPython builtins (plus lazy
``json``/``time``/``machine`` imports when needed).
"""

try:
    import time as _time
except ImportError:
    _time = None

try:
    from machine import Pin as _MachinePin
    from machine import SPI as _MachineSPI
except ImportError:
    _MachinePin = None
    _MachineSPI = None

# ---------------------------------------------------------------------------
# Protocol & CSR Constants (must match src/cw_pkg.sv & tt_um_wayne_protocol_emulator.sv)
# ---------------------------------------------------------------------------

# Host SPI command opcodes (Mode 0, MSB-first, CS_N framed)
CMD_WRITE_IMEM = 0x01
CMD_READ_IMEM = 0x02
CMD_WRITE_CSR = 0x03
CMD_READ_CSR = 0x04
CMD_PUSH_TX = 0x05
CMD_PULL_RX = 0x06
CMD_CRC_WRITE = 0x07
CMD_CRC_READ = 0x08
CMD_CTRL = 0x0F

# CMD_CTRL / GLB_CTRL bit flags
CTRL_RUN_SM0 = 0x01
CTRL_RUN_SM1 = 0x02
CTRL_RUN_BOTH = 0x03
CTRL_STEP = 0x04
CTRL_SOFT_RST = 0x08
CTRL_CLR_IRQ = 0x10

# Global CSR addresses (0x00..0x09)
CSR_GLB_CTRL = 0x00
CSR_GLB_STATUS = 0x01
CSR_GLB_STATUS2 = 0x02
CSR_GLB_IRQ = 0x03
CSR_GLB_LOOP_MAP = 0x04
CSR_SM0_PC = 0x05
CSR_SM1_PC = 0x06
CSR_FIFO_LVL_0 = 0x07
CSR_FIFO_LVL_1 = 0x08
CSR_GLB_SLOT_WHEEL = 0x09
CSR_EDGE_CAP_CTRL = 0x0A
CSR_EDGE_CAP_PIN = 0x0B
CSR_EDGE_CAP_DATA = 0x0C
CSR_EDGE_CAP_STAT = 0x0D
CSR_GLB_CRC_CFG = 0x13

# GLB_SLOT_WHEEL presets: bit [7] = auto_skip, bits [3:0] = slot 0..3 owner (0=SM0, 1=SM1)
SLOT_WHEEL_50_50 = 0x8A  # reset default: auto_skip=1, [SM0, SM1, SM0, SM1]
SLOT_WHEEL_75_25 = 0x88  # auto_skip=1, [SM0, SM0, SM0, SM1] (10BASE-T TX+RX)
SLOT_WHEEL_25_75 = 0x8E  # auto_skip=1, [SM0, SM1, SM1, SM1]
SLOT_WHEEL_FIXED_50_50 = 0x0A  # auto_skip=0, strict [SM0, SM1, SM0, SM1]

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

# Shared GF(2) CRC/LFSR register indices (0x00..0x07)
CRC_REG_POLY = 0x00
CRC_REG_INIT = 0x01
CRC_REG_XOROUT = 0x02
CRC_REG_CFG = 0x03
CRC_REG_DATA_IN = 0x04
CRC_REG_FAULT_MASK = 0x05
CRC_REG_RESULT = 0x06
CRC_REG_RAW_STATE = 0x07

# Line codec modes
CODEC_RAW = 0
CODEC_NRZI = 1
CODEC_MANCH = 2

# Sizing constants
IMEM_DEPTH = 256        # Protocol address range (cw_pkg::IMEM_DEPTH, 256x16 SRAM)
IMEM_ACTIVE_DEPTH = 64  # Current FF-array instance in tt_um_wayne_protocol_emulator
NUM_SM = 2
FIFO_DEPTH = 4

# Default clock & SPI rate targets
DEFAULT_CLK_HZ = 60_000_000
MAX_SPI_BAUD_60MHZ = 12_000_000
MAX_SPI_BAUD_40MHZ = 8_000_000
DEFAULT_SPI_BAUD = 6_000_000


def _sleep_ms(ms):
    """Sleep milliseconds using MicroPython ``sleep_ms`` or CPython ``sleep``."""
    if _time is None or ms <= 0:
        return
    if hasattr(_time, "sleep_ms"):
        _time.sleep_ms(int(ms))
    else:
        _time.sleep(ms / 1000.0)


def _set_pin(pin, val):
    """Drive a Pin-like object (supports MicroPython ``pin.value(v)`` and callables)."""
    if pin is None:
        return
    v = 1 if val else 0
    if hasattr(pin, "value"):
        pin.value(v)
    else:
        pin(v)


def _parse_hex_lines(text):
    """Parse newline-separated 16-bit hex words (as emitted by ``tools/asm.py --format hex``)."""
    words = []
    for raw in text.splitlines():
        line = raw.split(";", 1)[0].split("#", 1)[0].strip()
        if not line:
            continue
        words.append(int(line, 16) & 0xFFFF)
    return words


def _bytes_to_words_be(data):
    """Decode big-endian 16-bit instruction pairs from ``bytes`` / ``bytearray``."""
    if len(data) % 2 != 0:
        raise ValueError("binary firmware length must be even (16-bit BE words)")
    out = []
    for i in range(0, len(data), 2):
        out.append(((data[i] & 0xFF) << 8) | (data[i + 1] & 0xFF))
    return out


def slot_wheel_value(wheel_cfg, auto_skip=True):
    """Encode ``GLB_SLOT_WHEEL`` (CSR ``0x09``).

    ``wheel_cfg`` is a 4-bit mask where bit ``i`` selects the owner of TDM slot ``i``
    (``0`` = SM0, ``1`` = SM1):
      - ``0x0A`` -> ``[SM0, SM1, SM0, SM1]`` (50/50, reset default with ``auto_skip=True``)
      - ``0x08`` -> ``[SM0, SM0, SM0, SM1]`` (75/25, e.g. 10BASE-T TX/RX)
      - ``0x0E`` -> ``[SM0, SM1, SM1, SM1]`` (25/75)
    """
    if not (0 <= wheel_cfg <= 0x0F):
        raise ValueError("wheel_cfg must be in 0..15 (4-bit mask), got %r" % (wheel_cfg,))
    return (0x80 if auto_skip else 0x00) | (wheel_cfg & 0x0F)


# ---------------------------------------------------------------------------
# Host SPI Loader
# ---------------------------------------------------------------------------

class ChronoWireLoader:
    """Host SPI Mode 0 controller for ChronoWire ASICs.

    Pass either:
      - ``spi`` + ``cs_n``: a MicroPython ``machine.SPI`` (or mock with
        ``write_readinto(tx_buf, rx_buf)`` or ``transfer(tx_bytes)``) and
        active-low chip-select pin; OR
      - ``transfer_fn``: a callable taking ``bytes``/``bytearray`` and returning
        a sequence of RX byte ints of the same length.

    Optional ``rst_n`` and ``emul_en`` pins enable hardware reset and gating.
    """

    def __init__(
        self,
        spi=None,
        cs_n=None,
        rst_n=None,
        emul_en=None,
        transfer_fn=None,
        imem_depth=IMEM_DEPTH,
    ):
        if spi is None and transfer_fn is None:
            raise ValueError("provide either spi (with optional cs_n) or transfer_fn")
        self.spi = spi
        self.cs_n = cs_n
        self.rst_n = rst_n
        self.emul_en = emul_en
        self._transfer_fn = transfer_fn
        self.imem_depth = int(imem_depth)

        # Ensure chip select idles high (deasserted)
        _set_pin(self.cs_n, 1)

    @classmethod
    def from_rp2350(
        cls,
        spi_id=0,
        sck_pin=None,
        mosi_pin=None,
        miso_pin=None,
        cs_pin=None,
        rst_n_pin=None,
        emul_en_pin=None,
        baudrate=DEFAULT_SPI_BAUD,
        imem_depth=IMEM_ACTIVE_DEPTH,
    ):
        """Construct a loader bound to RP2350 ``machine.SPI`` / ``machine.Pin``.

        All GPIO numbers are board-dependent (Tiny Tapeout carrier vs breakout),
        so ``sck_pin``, ``mosi_pin``, ``miso_pin``, and ``cs_pin`` must be supplied
        explicitly. Keep ``baudrate <= 12_000_000`` at 60 MHz ``clk`` (or
        ``<= 8_000_000`` at 40 MHz slow-corner sign-off ``clk``).
        """
        if _MachineSPI is None or _MachinePin is None:
            raise RuntimeError(
                "machine.SPI/Pin unavailable; use ChronoWireLoader(spi=..., cs_n=...) "
                "or transfer_fn=... on non-MicroPython hosts"
            )
        if None in (sck_pin, mosi_pin, miso_pin, cs_pin):
            raise ValueError("sck_pin, mosi_pin, miso_pin, and cs_pin are all required")
        spi = _MachineSPI(
            spi_id,
            baudrate=int(baudrate),
            polarity=0,
            phase=0,
            bits=8,
            firstbit=_MachineSPI.MSB,
            sck=_MachinePin(sck_pin),
            mosi=_MachinePin(mosi_pin),
            miso=_MachinePin(miso_pin),
        )
        cs_n = _MachinePin(cs_pin, _MachinePin.OUT, value=1)
        rst_n = _MachinePin(rst_n_pin, _MachinePin.OUT, value=1) if rst_n_pin is not None else None
        emul_en = (
            _MachinePin(emul_en_pin, _MachinePin.OUT, value=1)
            if emul_en_pin is not None
            else None
        )
        return cls(
            spi=spi,
            cs_n=cs_n,
            rst_n=rst_n,
            emul_en=emul_en,
            imem_depth=imem_depth,
        )

    def transfer(self, tx_bytes):
        """Execute one full CS_N-framed Mode 0 MSB-first SPI transaction."""
        tx_buf = bytearray(b & 0xFF for b in tx_bytes)
        if not tx_buf:
            return []

        if self._transfer_fn is not None:
            _set_pin(self.cs_n, 0)
            try:
                rx = self._transfer_fn(tx_buf)
            finally:
                _set_pin(self.cs_n, 1)
            return [b & 0xFF for b in rx]

        rx_buf = bytearray(len(tx_buf))
        _set_pin(self.cs_n, 0)
        try:
            if hasattr(self.spi, "write_readinto"):
                self.spi.write_readinto(tx_buf, rx_buf)
            elif hasattr(self.spi, "transfer"):
                rx = self.spi.transfer(tx_buf)
                return [b & 0xFF for b in rx]
            else:
                raise TypeError("spi object must define write_readinto() or transfer()")
        finally:
            _set_pin(self.cs_n, 1)
        return list(rx_buf)

    # ------------------------------------------------------------------
    # Low-level Host SPI commands (matches test/bfms/host_spi_bfm.py)
    # ------------------------------------------------------------------

    def write_imem(self, addr, words):
        """Auto-increment write of 16-bit instructions (hi byte, then lo byte)."""
        if not (0 <= addr < self.imem_depth):
            raise ValueError("IMEM addr %d out of range 0..%d" % (addr, self.imem_depth - 1))
        if addr + len(words) > self.imem_depth:
            raise ValueError(
                "IMEM write [%d..%d] exceeds depth %d"
                % (addr, addr + len(words) - 1, self.imem_depth)
            )
        payload = [CMD_WRITE_IMEM, addr & 0xFF]
        for word in words:
            w = word & 0xFFFF
            payload.append((w >> 8) & 0xFF)
            payload.append(w & 0xFF)
        self.transfer(payload)

    def read_imem(self, addr, count):
        """Auto-increment readback of ``count`` 16-bit instructions."""
        if not (0 <= addr < self.imem_depth):
            raise ValueError("IMEM addr %d out of range 0..%d" % (addr, self.imem_depth - 1))
        if count < 0:
            raise ValueError("count must be >= 0")
        if addr + count > self.imem_depth:
            raise ValueError(
                "IMEM read [%d..%d] exceeds depth %d"
                % (addr, addr + count - 1, self.imem_depth)
            )
        payload = [CMD_READ_IMEM, addr & 0xFF] + ([0x00] * (2 * count))
        rx = self.transfer(payload)
        data = rx[2:]
        return [(data[2 * i] << 8) | data[2 * i + 1] for i in range(count)]

    def write_csr(self, addr, val):
        """Write an 8-bit global or per-SM CSR."""
        self.transfer([CMD_WRITE_CSR, addr & 0xFF, val & 0xFF])

    def write_csr_burst(self, start_addr, vals):
        """Auto-increment write of consecutive 8-bit CSRs."""
        payload = [CMD_WRITE_CSR, start_addr & 0xFF] + [v & 0xFF for v in vals]
        self.transfer(payload)

    def read_csr(self, addr):
        """Read an 8-bit global or per-SM CSR / status register."""
        rx = self.transfer([CMD_READ_CSR, addr & 0xFF, 0x00])
        return rx[2]

    def read_csr_burst(self, start_addr, count):
        """Auto-increment read of consecutive 8-bit CSRs."""
        if count < 0:
            raise ValueError("count must be >= 0")
        rx = self.transfer([CMD_READ_CSR, start_addr & 0xFF] + ([0x00] * count))
        return rx[2:]

    def push_tx(self, sm, data_bytes):
        """Stream bytes into the selected SM's TX FIFO (``sm`` in {0, 1})."""
        if sm not in (0, 1):
            raise ValueError("sm must be 0 or 1, got %r" % (sm,))
        payload = [CMD_PUSH_TX, sm & 0xFF] + [b & 0xFF for b in data_bytes]
        self.transfer(payload)

    def pull_rx(self, sm, count):
        """Stream ``count`` bytes out of the selected SM's RX FIFO (``sm`` in {0, 1})."""
        if sm not in (0, 1):
            raise ValueError("sm must be 0 or 1, got %r" % (sm,))
        if count < 0:
            raise ValueError("count must be >= 0")
        payload = [CMD_PULL_RX, sm & 0xFF] + ([0x00] * count)
        rx = self.transfer(payload)
        return rx[2:]

    def read_fifo_levels(self, sm):
        """Return ``(rx_cnt, tx_cnt)`` for SM0 or SM1."""
        if sm not in (0, 1):
            raise ValueError("sm must be 0 or 1, got %r" % (sm,))
        raw = self.read_csr(CSR_FIFO_LVL_0 if sm == 0 else CSR_FIFO_LVL_1)
        return ((raw >> 4) & 0xF, raw & 0xF)

    def crc_write(self, reg, val32):
        """Write a 32-bit CRC/LFSR register MSB-first (b3, b2, b1, b0)."""
        if not (0 <= reg <= 7):
            raise ValueError("CRC reg must be in 0..7, got %r" % (reg,))
        v = val32 & 0xFFFFFFFF
        self.transfer([
            CMD_CRC_WRITE,
            reg & 0xFF,
            (v >> 24) & 0xFF,
            (v >> 16) & 0xFF,
            (v >> 8) & 0xFF,
            v & 0xFF,
        ])

    def crc_read(self, reg):
        """Read a 32-bit CRC/LFSR register MSB-first."""
        if not (0 <= reg <= 7):
            raise ValueError("CRC reg must be in 0..7, got %r" % (reg,))
        rx = self.transfer([CMD_CRC_READ, reg & 0xFF, 0x00, 0x00, 0x00, 0x00])
        return (rx[2] << 24) | (rx[3] << 16) | (rx[4] << 8) | rx[5]

    def ctrl(self, flags):
        """Send CMD_CTRL: [1:0] run mask, [2] step pulse, [3] soft reset, [4] clr IRQs."""
        self.transfer([CMD_CTRL, flags & 0xFF])

    # ------------------------------------------------------------------
    # Convenience CSR & Control Helpers
    # ------------------------------------------------------------------

    @staticmethod
    def sm_csr_base(sm):
        if sm == 0:
            return CSR_SM0_BASE
        if sm == 1:
            return CSR_SM1_BASE
        raise ValueError("sm must be 0 or 1, got %r" % (sm,))

    def load_sm_config(self, sm, cfg):
        """Program all 16 per-SM CSRs for ``sm`` from a dict (matches ``HostSpiBFM``)."""
        base = self.sm_csr_base(sm)

        def get(key, default=0):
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

        writes = (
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
        )
        for off, val in writes:
            self.write_csr(base + off, val)
        if "clkdiv_frac" in cfg:
            frac_csr = CSR_SM0_CLKDIV_FRAC if sm == 0 else CSR_SM1_CLKDIV_FRAC
            self.write_csr(frac_csr, get("clkdiv_frac", 0) & 0xFF)

    def reset_chip(self, hold_ms=1, settle_ms=1, enable=True, soft=False):
        """Reset ChronoWire via hardware ``rst_n`` pin (if attached) or ``CTRL_SOFT_RST``.

        When ``rst_n`` is attached and ``soft=False``, asserts ``rst_n=0`` for
        ``hold_ms``, releases ``rst_n=1``, waits ``settle_ms``, and drives
        ``emul_en`` according to ``enable``. Otherwise issues ``CMD_CTRL(0x08)``.
        """
        _set_pin(self.cs_n, 1)
        if self.rst_n is not None and not soft:
            _set_pin(self.emul_en, 0)
            _set_pin(self.rst_n, 0)
            _sleep_ms(hold_ms)
            _set_pin(self.rst_n, 1)
            _sleep_ms(settle_ms)
            _set_pin(self.emul_en, 1 if enable else 0)
        else:
            if enable:
                _set_pin(self.emul_en, 1)
            self.ctrl(CTRL_SOFT_RST)

    def set_slot_wheel(self, wheel_cfg, auto_skip=True):
        """Program ``GLB_SLOT_WHEEL`` (CSR ``0x09``) for the 4-slot barrel TDM wheel."""
        val = slot_wheel_value(wheel_cfg, auto_skip=auto_skip)
        self.write_csr(CSR_GLB_SLOT_WHEEL, val)
        return val

    def read_sm_pc(self, sm):
        """Read current 7-bit PC for SM0 or SM1."""
        if sm not in (0, 1):
            raise ValueError("sm must be 0 or 1, got %r" % (sm,))
        return self.read_csr(CSR_SM0_PC if sm == 0 else CSR_SM1_PC) & 0xFF

    def read_glb_status(self):
        """Return ``(GLB_STATUS, GLB_STATUS2)``."""
        return (self.read_csr(CSR_GLB_STATUS), self.read_csr(CSR_GLB_STATUS2))

    # ------------------------------------------------------------------
    # Firmware Loading Helpers
    # ------------------------------------------------------------------

    def load_firmware(self, fw, addr=None, verify=False):
        """Load assembled firmware into IMEM and return normalized metadata dict.

        ``fw`` may be:
          - a ``dict`` matching ``tools/asm.py --format json`` (``words`` or ``hex``)
          - an ``AsmProgram``-like object with ``.words``
          - a ``bytes`` / ``bytearray`` blob of big-endian 16-bit instructions
          - a ``list`` / ``tuple`` of 16-bit instruction integers
        """
        meta = {}
        if isinstance(fw, dict):
            if "words" in fw:
                words = [int(w) & 0xFFFF for w in fw["words"]]
            elif "hex" in fw:
                words = [int(h, 16) & 0xFFFF for h in fw["hex"]]
            else:
                raise ValueError("firmware dict must contain 'words' or 'hex'")
            origin = int(fw.get("origin", 0))
            meta = {
                "origin": origin,
                "wrap_bot": int(fw.get("wrap_bot", origin)),
                "wrap_top": int(fw.get("wrap_top", origin + max(len(words) - 1, 0))),
                "sideset_cnt": int(fw.get("sideset_cnt", 0)),
                "jmp_base": int(fw.get("jmp_base", origin)),
            }
        elif isinstance(fw, (bytes, bytearray)):
            words = _bytes_to_words_be(fw)
            origin = 0
            meta = {
                "origin": 0,
                "wrap_bot": 0,
                "wrap_top": max(len(words) - 1, 0),
                "sideset_cnt": 0,
                "jmp_base": 0,
            }
        elif hasattr(fw, "words"):
            words = [int(w) & 0xFFFF for w in fw.words]
            origin = int(getattr(fw, "origin", 0))
            meta = {
                "origin": origin,
                "wrap_bot": int(getattr(fw, "wrap_bot", origin)),
                "wrap_top": int(getattr(fw, "wrap_top", origin + max(len(words) - 1, 0))),
                "sideset_cnt": int(getattr(fw, "sideset_cnt", 0)),
                "jmp_base": int(getattr(fw, "jmp_base", origin)),
            }
        else:
            words = [int(w) & 0xFFFF for w in fw]
            origin = 0
            meta = {
                "origin": 0,
                "wrap_bot": 0,
                "wrap_top": max(len(words) - 1, 0),
                "sideset_cnt": 0,
                "jmp_base": 0,
            }

        load_addr = origin if addr is None else int(addr)
        if words:
            self.write_imem(load_addr, words)
            if verify:
                rb = self.read_imem(load_addr, len(words))
                if rb != words:
                    raise RuntimeError(
                        "IMEM verify failed at 0x%02X: wrote %r != read %r"
                        % (load_addr, words, rb)
                    )
        meta["load_addr"] = load_addr
        meta["words"] = words
        return meta

    def load_firmware_file(self, path, addr=None, verify=False):
        """Load a ``.json``, ``.hex``, or ``.bin`` firmware file into IMEM."""
        lower = str(path).lower()
        if lower.endswith(".bin"):
            with open(path, "rb") as fh:
                return self.load_firmware(fh.read(), addr=addr, verify=verify)
        with open(path, "r") as fh:
            text = fh.read()
        if lower.endswith(".json"):
            import json
            return self.load_firmware(json.loads(text), addr=addr, verify=verify)
        return self.load_firmware(_parse_hex_lines(text), addr=addr, verify=verify)

    def wait_rx_bytes(self, sm, count, timeout_ms=500, poll_ms=1):
        """Poll ``read_fifo_levels`` and pull up to ``count`` bytes from ``sm``."""
        got = []
        elapsed = 0
        while len(got) < count and elapsed <= timeout_ms:
            rx_lvl, _tx_lvl = self.read_fifo_levels(sm)
            if rx_lvl > 0:
                need = min(rx_lvl, count - len(got))
                got.extend(self.pull_rx(sm, need))
            else:
                _sleep_ms(poll_ms)
                elapsed += poll_ms
        return got

    def run_crc_selftest(self):
        """Verify Host SPI + shared GF(2) CRC engine using CRC-32/IEEE ('123456789')."""
        self.crc_write(CRC_REG_POLY, 0x04C11DB7)
        self.crc_write(CRC_REG_INIT, 0xFFFFFFFF)
        self.crc_write(CRC_REG_XOROUT, 0xFFFFFFFF)
        self.crc_write(CRC_REG_FAULT_MASK, 0x00000000)
        self.crc_write(CRC_REG_CFG, 32 | (1 << 6) | (1 << 7))
        for b in b"123456789":
            self.crc_write(CRC_REG_DATA_IN, b)
        result = self.crc_read(CRC_REG_RESULT)
        if result != 0xCBF43926:
            raise RuntimeError("CRC-32/IEEE self-test failed: got 0x%08X" % result)
        return result


# ---------------------------------------------------------------------------
# Built-in Pre-Assembled Smoke Demos (exact words from firmware/*.asm & test.py)
# ---------------------------------------------------------------------------

DEMO_UART_TX_FW = {
    "words": [0xE061, 0xE001, 0x80A0, 0xE600, 0xE027, 0x6601, 0x0045, 0xE701],
    "origin": 0,
    "wrap_bot": 2,
    "wrap_top": 7,
    "sideset_cnt": 0,
    "jmp_base": 0,
}

DEMO_SPI_MODE0_FW = {
    "words": [0xF067, 0x90A0, 0xE027, 0x6101, 0x4901, 0x0043, 0x9020],
    "origin": 0,
    "wrap_bot": 1,
    "wrap_top": 6,
    "sideset_cnt": 2,
    "jmp_base": 0,
}

DEMO_I2C_WRITE_FW = {
    "words": [
        0x90A0, 0xF301, 0xF300, 0xE327, 0x6301, 0x3380, 0x0344,
        0xE301, 0x3380, 0x5101, 0x8320, 0xE300, 0x3380, 0xF301,
    ],
    "origin": 0,
    "wrap_bot": 0,
    "wrap_top": 13,
    "sideset_cnt": 1,
    "jmp_base": 0,
}

DEMO_WS2812B_FW = {
    "words": [0x80A0, 0xE027, 0x6341, 0x1465, 0x1406, 0x0406, 0x0042],
    "origin": 0,
    "wrap_bot": 0,
    "wrap_top": 6,
    "sideset_cnt": 1,
    "jmp_base": 0,
}

DEMO_USB_LS_TX_FW = {
    "words": [
        0xC080, 0x80A0, 0x6048, 0x0068, 0x80A0, 0x60C1,
        0x00E5, 0x0083, 0x20E6, 0xC081, 0x20E6, 0x000B,
    ],
    "origin": 0,
    "wrap_bot": 0,
    "wrap_top": 11,
    "sideset_cnt": 0,
    "jmp_base": 0,
}

DEMO_FE_RX_FW = {
    "words": [0x20E1, 0x40A8, 0x8020],
    "origin": 32,
    "wrap_bot": 32,
    "wrap_top": 34,
    "sideset_cnt": 0,
    "jmp_base": 32,
}

DEMO_ETH_10BASET_TX_FW = {
    "words": [0xC080, 0x80A0, 0x6048, 0x0068, 0x80A0, 0x60C1, 0x00E5, 0x0083, 0x0008],
    "origin": 0,
    "wrap_bot": 0,
    "wrap_top": 8,
    "sideset_cnt": 0,
    "jmp_base": 0,
}


def demo_uart_tx(loader, tx_bytes=b"Hi!", baud=115200, clk_hz=DEFAULT_CLK_HZ, out_pin=9, sm=0, verify=True):
    """Load & run 8N1 UART TX (default: ``uo_out[1]`` = ``out_bus[9]``, 115200 baud)."""
    clkdiv = max(0, int(round(clk_hz / (baud * 8.0))) - 1)
    meta = loader.load_firmware(DEMO_UART_TX_FW, verify=verify)
    loader.load_sm_config(sm, {
        "clkdiv": clkdiv,
        "out_base": out_pin,
        "set_base": out_pin,
        "out_cnt": 1,
        "set_cnt": 1,
        "sideset_cnt": 0,
        "out_right": 1,
        "wrap_bot": meta["wrap_bot"],
        "wrap_top": meta["wrap_top"],
        "jmp_base": meta["jmp_base"],
    })
    loader.ctrl(CTRL_SOFT_RST)
    loader.ctrl(CTRL_RUN_SM0 if sm == 0 else CTRL_RUN_SM1)
    loader.push_tx(sm, tx_bytes)
    return {"actual_baud": clk_hz / ((clkdiv + 1) * 8.0), "clkdiv": clkdiv}


def demo_spi_mode0(loader, tx_bytes=b"\xA5\x3C", clkdiv=5, sm=0, wait_rx=True, timeout_ms=200, verify=True):
    """Load & run SPI Mode 0 controller on ``uio[0]=MOSI, uio[1]=SCK, uio[2]=CS_n, uio[3]=MISO``."""
    meta = loader.load_firmware(DEMO_SPI_MODE0_FW, verify=verify)
    loader.load_sm_config(sm, {
        "clkdiv": clkdiv,
        "in_base": 3,
        "out_base": 0,
        "set_base": 0,
        "sideset_base": 1,
        "out_cnt": 1,
        "set_cnt": 3,
        "sideset_cnt": 2,
        "out_right": 0,
        "in_right": 0,
        "wrap_bot": meta["wrap_bot"],
        "wrap_top": meta["wrap_top"],
        "jmp_base": meta["jmp_base"],
    })
    loader.ctrl(CTRL_SOFT_RST)
    loader.push_tx(sm, tx_bytes)
    loader.ctrl(CTRL_RUN_SM0 if sm == 0 else CTRL_RUN_SM1)
    if wait_rx:
        return loader.wait_rx_bytes(sm, len(tx_bytes), timeout_ms=timeout_ms)
    return []


def demo_i2c_write(loader, data_bytes=(0xA6,), clkdiv=74, sm=0, wait_ack=True, timeout_ms=200, verify=True):
    """Load & run open-drain I2C byte write on ``uio[0]=SCL, uio[1]=SDA`` (external pull-ups required)."""
    meta = loader.load_firmware(DEMO_I2C_WRITE_FW, verify=verify)
    loader.load_sm_config(sm, {
        "clkdiv": clkdiv,
        "in_base": 1,
        "out_base": 1,
        "set_base": 1,
        "sideset_base": 0,
        "out_cnt": 1,
        "set_cnt": 1,
        "sideset_cnt": 1,
        "od_en": 1,
        "out_right": 0,
        "in_right": 0,
        "wrap_bot": meta["wrap_bot"],
        "wrap_top": meta["wrap_top"],
        "jmp_base": meta["jmp_base"],
    })
    loader.ctrl(CTRL_SOFT_RST)
    loader.push_tx(sm, data_bytes)
    loader.ctrl(CTRL_RUN_SM0 if sm == 0 else CTRL_RUN_SM1)
    if wait_ack:
        return loader.wait_rx_bytes(sm, len(data_bytes), timeout_ms=timeout_ms)
    return []


def demo_ws2812b(loader, grb_bytes=(0x20, 0x00, 0x10), out_pin=9, clkdiv=4, sm=0, verify=True):
    """Load & run WS2812B 800 kHz NeoPixel TX (exact 25/50 clk pulses at 60 MHz with ``clkdiv=4``)."""
    meta = loader.load_firmware(DEMO_WS2812B_FW, verify=verify)
    loader.load_sm_config(sm, {
        "clkdiv": clkdiv,
        "set_base": out_pin,
        "sideset_base": out_pin,
        "set_cnt": 1,
        "sideset_cnt": 1,
        "out_right": 0,
        "wrap_bot": meta["wrap_bot"],
        "wrap_top": meta["wrap_top"],
        "jmp_base": meta["jmp_base"],
    })
    loader.ctrl(CTRL_SOFT_RST)
    loader.ctrl(CTRL_RUN_SM0 if sm == 0 else CTRL_RUN_SM1)
    loader.push_tx(sm, grb_bytes)
    return {"clkdiv": clkdiv, "out_pin": out_pin}


def demo_usb_ls_loopback(
    loader,
    payload=(0x80, 0xC3, 0xFF),
    period_q8_4=0x0280,
    timeout_ms=200,
    verify=True,
):
    """Load & run 1.5 Mbps Low-Speed USB loopback (SM0 TX -> wire -> SM1 RX on ``uio[1:0]``).

    Requires ``uio[0]=D+`` and ``uio[1]=D-`` wired externally (or via jumper/Pmod).
    Note: TX FIFO depth is 4; payload is capped at 3 bytes (length byte + <=3 data bytes).
    """
    if len(payload) > (FIFO_DEPTH - 1):
        raise ValueError("USB LS demo payload exceeds TX FIFO depth-1 (max 3 bytes)")
    tx_meta = loader.load_firmware(DEMO_USB_LS_TX_FW, verify=verify)
    rx_meta = loader.load_firmware(DEMO_FE_RX_FW, verify=verify)

    loader.set_slot_wheel(0x0A, auto_skip=True)  # 50/50 [SM0, SM1, SM0, SM1]
    loader.load_sm_config(0, {
        "clkdiv": 0,
        "out_right": 1,
        "wrap_bot": tx_meta["wrap_bot"],
        "wrap_top": tx_meta["wrap_top"],
        "jmp_base": tx_meta["jmp_base"],
        "codec_mode": CODEC_NRZI,
        "diff_en": 1,
        "fe_tx_en": 1,
        "fe_rx_en": 0,
        "dpll_en": 0,
        "stuff_n": 6,
        "stuff_pol": 1,
        "fe_period_q8_4": period_q8_4,
        "fe_out_pin": 0,
        "fe_in_pin": 0,
    })
    loader.load_sm_config(1, {
        "clkdiv": 0,
        "in_right": 0,
        "wrap_bot": rx_meta["wrap_bot"],
        "wrap_top": rx_meta["wrap_top"],
        "jmp_base": rx_meta["jmp_base"],
        "codec_mode": CODEC_NRZI,
        "diff_en": 1,
        "fe_tx_en": 0,
        "fe_rx_en": 1,
        "dpll_en": 1,
        "stuff_n": 6,
        "stuff_pol": 1,
        "dpll_gain": 2,
        "fe_period_q8_4": period_q8_4,
        "fe_out_pin": 2,
        "fe_in_pin": 0,
    })
    loader.ctrl(CTRL_SOFT_RST)
    loader.push_tx(0, [len(payload)] + list(payload))
    loader.ctrl(CTRL_RUN_BOTH)
    return loader.wait_rx_bytes(1, len(payload), timeout_ms=timeout_ms)


def demo_eth_10baset_loopback(
    loader,
    frame=(0x55, 0xD5, 0xA3),
    period_q8_4=0x0060,
    timeout_ms=200,
    verify=True,
):
    """Load & run 10 Mbps 10BASE-T Manchester loopback (SM0 TX -> SM1 RX on ``uio[3:2]``).

    Programs ``GLB_SLOT_WHEEL`` (CSR ``0x09``) to ``0x88`` (``[SM0, SM0, SM0, SM1]``,
    75% TX / 25% RX, ``auto_skip=1``) so TX byte-boundary overhead stays under 6 clk/bit.
    Note: TX FIFO depth is 4; frame is capped at 3 bytes (length byte + <=3 data bytes).
    """
    if len(frame) > (FIFO_DEPTH - 1):
        raise ValueError("10BASE-T demo frame exceeds TX FIFO depth-1 (max 3 bytes)")
    tx_meta = loader.load_firmware(DEMO_ETH_10BASET_TX_FW, verify=verify)
    rx_meta = loader.load_firmware(DEMO_FE_RX_FW, verify=verify)

    loader.set_slot_wheel(0x08, auto_skip=True)  # 75/25 [SM0, SM0, SM0, SM1]
    loader.load_sm_config(0, {
        "clkdiv": 0,
        "out_right": 1,
        "wrap_bot": tx_meta["wrap_bot"],
        "wrap_top": tx_meta["wrap_top"],
        "jmp_base": tx_meta["jmp_base"],
        "codec_mode": CODEC_MANCH,
        "diff_en": 1,
        "fe_tx_en": 1,
        "fe_rx_en": 0,
        "dpll_en": 0,
        "stuff_n": 0,
        "fe_period_q8_4": period_q8_4,
        "fe_out_pin": 2,
        "fe_in_pin": 2,
    })
    loader.load_sm_config(1, {
        "clkdiv": 0,
        "in_right": 0,
        "wrap_bot": rx_meta["wrap_bot"],
        "wrap_top": rx_meta["wrap_top"],
        "jmp_base": rx_meta["jmp_base"],
        "codec_mode": CODEC_MANCH,
        "diff_en": 1,
        "fe_tx_en": 0,
        "fe_rx_en": 1,
        "dpll_en": 1,
        "stuff_n": 0,
        "dpll_gain": 2,
        "fe_period_q8_4": period_q8_4,
        "fe_out_pin": 4,
        "fe_in_pin": 2,
    })
    loader.ctrl(CTRL_SOFT_RST)
    loader.push_tx(0, [len(frame)] + list(frame))
    loader.ctrl(CTRL_RUN_BOTH)
    return loader.wait_rx_bytes(1, len(frame), timeout_ms=timeout_ms)
