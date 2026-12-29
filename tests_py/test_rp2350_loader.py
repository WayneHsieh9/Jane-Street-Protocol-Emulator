#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Pure-Python unit tests verifying tools/rp2350_loader.py frame encoding
bit-for-bit against test/bfms/host_spi_bfm.py.

Runnable with:
    python3 -m unittest tests_py/test_rp2350_loader.py -v
"""

from __future__ import annotations

import importlib.util
import json
import sys
import tempfile
import types
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

import tools.rp2350_loader as ldr
from tools.asm import assemble


# ---------------------------------------------------------------------------
# Lightweight stub loader for importing test/bfms/host_spi_bfm.py without cocotb
# ---------------------------------------------------------------------------

class _NoopAwaitable:
    def __await__(self):
        if False:
            yield None
        return None


def _import_host_spi_bfm():
    """Import the real HostSpiBFM module even when cocotb is not installed."""
    if "cocotb" not in sys.modules:
        cocotb_mod = types.ModuleType("cocotb")
        triggers_mod = types.ModuleType("cocotb.triggers")
        triggers_mod.ClockCycles = lambda _clk, _cycles: _NoopAwaitable()
        cocotb_mod.triggers = triggers_mod
        sys.modules["cocotb"] = cocotb_mod
        sys.modules["cocotb.triggers"] = triggers_mod
    bfm_path = ROOT / "test" / "bfms" / "host_spi_bfm.py"
    spec = importlib.util.spec_from_file_location("chronowire_host_spi_bfm", bfm_path)
    bfm_mod = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(bfm_mod)
    return bfm_mod


BFM_MOD = _import_host_spi_bfm()


def _run_coro(coro):
    """Drive a zero-suspension coroutine to completion."""
    try:
        coro.send(None)
    except StopIteration as exc:
        return exc.value
    raise AssertionError("Coroutine unexpectedly yielded")


class _FakeLogicValue:
    def __init__(self, v: int) -> None:
        self._v = int(v)

    @property
    def is_resolvable(self) -> bool:
        return True

    def to_unsigned(self) -> int:
        return self._v

    def __int__(self) -> int:
        return self._v


class _FakeSignal:
    def __init__(self, initial: int = 0) -> None:
        self._v = initial

    @property
    def value(self) -> _FakeLogicValue:
        return _FakeLogicValue(self._v)

    @value.setter
    def value(self, val: int) -> None:
        self._v = int(val)


class _BfmWireRecorder:
    """Fake cocotb DUT recording every Mode 0 MSB-first SPI frame driven by HostSpiBFM."""

    def __init__(self, rx_queue=None) -> None:
        self.clk = object()
        self.ui_in = _FakeSignal(0x14)  # emul_en=1, cs_n=1
        self.uo_out = _FakeSignal(0x00)
        self.frames = []        # list of (tx_bytes, rx_bytes)
        self.bit_frames = []    # list of raw MSB-first bitlists sampled on SCK rising edge
        self._rx_queue = list(rx_queue or [])
        self._prev_cs_n = 1
        self._prev_sck = 0
        self._cur_tx_bits = []
        self._cur_rx_bits = []
        self._next_rx_byte = 0
        self._bit_idx = 0

        # Intercept writes to ui_in to capture exact pin waveforms
        orig_cls = _FakeSignal
        recorder = self

        class _HookedUiIn(orig_cls):
            @property
            def value(self):
                return _FakeLogicValue(self._v)

            @value.setter
            def value(self, val):
                self._v = int(val)
                recorder._on_ui_in_write(self._v)

        self.ui_in = _HookedUiIn(0x14)

    def _on_ui_in_write(self, val: int) -> None:
        mosi = (val >> BFM_MOD.BIT_MOSI) & 1
        sck = (val >> BFM_MOD.BIT_SCK) & 1
        cs_n = (val >> BFM_MOD.BIT_CS_N) & 1

        if self._prev_cs_n == 1 and cs_n == 0:
            self._cur_tx_bits = []
            self._cur_rx_bits = []
            self._bit_idx = 0
            self._next_rx_byte = self._rx_queue.pop(0) if self._rx_queue else 0
            # Drive first MISO bit before first rising edge
            miso = (self._next_rx_byte >> 7) & 1
            self.uo_out.value = (self.uo_out._v & ~1) | miso
        elif cs_n == 0 and self._prev_sck == 0 and sck == 1:
            # Mode 0 rising edge: sample MOSI & record MISO (do not shift MISO yet!)
            self._cur_tx_bits.append(mosi)
            miso = self.uo_out._v & 1
            self._cur_rx_bits.append(miso)
        elif cs_n == 0 and self._prev_sck == 1 and sck == 0:
            # Mode 0 falling edge: advance to next MISO bit
            self._bit_idx += 1
            if self._bit_idx == 8:
                self._bit_idx = 0
                if self._rx_queue:
                    self._next_rx_byte = self._rx_queue.pop(0)
                    self._prefetched = True
                else:
                    self._next_rx_byte = 0
                    self._prefetched = False
            else:
                self._prefetched = False
            next_miso = (self._next_rx_byte >> (7 - self._bit_idx)) & 1
            self.uo_out.value = (self.uo_out._v & ~1) | next_miso
        elif self._prev_cs_n == 0 and cs_n == 1:
            if getattr(self, "_prefetched", False):
                self._rx_queue.insert(0, self._next_rx_byte)
                self._prefetched = False
            if self._cur_tx_bits:
                self.bit_frames.append(list(self._cur_tx_bits))
                tx_bytes = _bits_to_bytes(self._cur_tx_bits)
                rx_bytes = _bits_to_bytes(self._cur_rx_bits)
                self.frames.append((tx_bytes, rx_bytes))
            self.uo_out.value = 0

        self._prev_cs_n = cs_n
        self._prev_sck = sck


def _bits_to_bytes(bits):
    assert len(bits) % 8 == 0, f"Non-byte-aligned SPI frame: {len(bits)} bits"
    out = []
    for i in range(0, len(bits), 8):
        b = 0
        for j in range(8):
            b = (b << 1) | bits[i + j]
        out.append(b)
    return out


def _bytes_to_bits(data):
    bits = []
    for b in data:
        for i in range(7, -1, -1):
            bits.append((b >> i) & 1)
    return bits


class _MockPin:
    def __init__(self, initial: int = 1) -> None:
        self.val = initial
        self.history = [initial]

    def value(self, v=None):
        if v is None:
            return self.val
        self.val = 1 if v else 0
        self.history.append(self.val)
        return None


class _MockSPI:
    """Mock MicroPython machine.SPI implementing write_readinto(tx_buf, rx_buf)."""

    def __init__(self, cs_pin: _MockPin, rx_queue=None) -> None:
        self.cs_pin = cs_pin
        self._rx_queue = list(rx_queue or [])
        self.frames = []      # list of tx_bytes lists
        self.bit_frames = []  # list of MSB-first bitlists
        self.cs_during_xfer = []

    def write_readinto(self, tx_buf, rx_buf) -> None:
        self.cs_during_xfer.append(self.cs_pin.val)
        tx_list = list(tx_buf)
        self.frames.append(tx_list)
        self.bit_frames.append(_bytes_to_bits(tx_list))
        for i in range(len(tx_buf)):
            rx_buf[i] = self._rx_queue.pop(0) if self._rx_queue else 0


class TestRp2350LoaderVsBfm(unittest.TestCase):
    """Compare every ChronoWireLoader frame bit-for-bit against HostSpiBFM."""

    def _pair(self, rx_queue=None):
        dut = _BfmWireRecorder(rx_queue=rx_queue)
        bfm = BFM_MOD.HostSpiBFM(dut, sck_half_cycles=3)
        cs = _MockPin(1)
        rst_n = _MockPin(1)
        emul_en = _MockPin(1)
        spi = _MockSPI(cs, rx_queue=rx_queue)
        loader = ldr.ChronoWireLoader(spi=spi, cs_n=cs, rst_n=rst_n, emul_en=emul_en)
        return dut, bfm, spi, loader, cs, rst_n, emul_en

    def assertFramesMatchBfm(self, dut, spi, cs):
        self.assertEqual(len(spi.frames), len(dut.frames), "frame count mismatch")
        for idx, (ldr_tx, (bfm_tx, _bfm_rx)) in enumerate(zip(spi.frames, dut.frames)):
            self.assertEqual(ldr_tx, bfm_tx, f"frame {idx} byte mismatch")
            self.assertEqual(spi.bit_frames[idx], dut.bit_frames[idx], f"frame {idx} bit mismatch")
        self.assertTrue(all(v == 0 for v in spi.cs_during_xfer), "CS_N was not low during transfer")
        self.assertEqual(cs.val, 1, "CS_N did not return high after transfer")

    def test_constants_match_bfm_and_rtl(self):
        for name in (
            "CMD_WRITE_IMEM",
            "CMD_READ_IMEM",
            "CMD_WRITE_CSR",
            "CMD_READ_CSR",
            "CMD_PUSH_TX",
            "CMD_PULL_RX",
            "CMD_CRC_WRITE",
            "CMD_CRC_READ",
            "CMD_CTRL",
            "CSR_GLB_CTRL",
            "CSR_GLB_STATUS",
            "CSR_GLB_STATUS2",
            "CSR_GLB_IRQ",
            "CSR_GLB_LOOP_MAP",
            "CSR_SM0_PC",
            "CSR_SM1_PC",
            "CSR_FIFO_LVL_0",
            "CSR_FIFO_LVL_1",
            "CSR_SM0_BASE",
            "CSR_SM1_BASE",
            "CSR_SM_CLKDIV_LO",
            "CSR_SM_CLKDIV_HI",
            "CSR_SM_PIN_BASE",
            "CSR_SM_PIN_BASE2",
            "CSR_SM_PIN_CNT",
            "CSR_SM_PIN_JMP",
            "CSR_SM_EXEC_WRAP",
            "CSR_SM_EXEC_WRAP2",
            "CSR_SM_JMP_BASE",
            "CSR_SM_SHIFT_CTRL",
            "CSR_SM_FE_CFG0",
            "CSR_SM_FE_CFG1",
            "CSR_SM_FE_PERIOD_LO",
            "CSR_SM_FE_PERIOD_HI",
            "CSR_SM_FE_PIN",
            "CSR_SM_STATUS_CFG",
            "CRC_REG_POLY",
            "CRC_REG_INIT",
            "CRC_REG_XOROUT",
            "CRC_REG_CFG",
            "CRC_REG_DATA_IN",
            "CRC_REG_FAULT_MASK",
            "CRC_REG_RESULT",
            "CRC_REG_RAW_STATE",
            "CODEC_RAW",
            "CODEC_NRZI",
            "CODEC_MANCH",
            "IMEM_DEPTH",
            "NUM_SM",
        ):
            self.assertEqual(getattr(ldr, name), getattr(BFM_MOD, name), f"constant {name} mismatch")
        self.assertEqual(ldr.CSR_GLB_SLOT_WHEEL, 0x09)
        self.assertEqual(ldr.SLOT_WHEEL_50_50, 0x8A)
        self.assertEqual(ldr.SLOT_WHEEL_75_25, 0x88)

    def test_imem_write_and_read_burst(self):
        words = [0xE061, 0x80A0, 0x1234, 0xBEEF, 0x0000, 0xFFFF, 0xA55A, 0x5AA5]
        # Read response: 2 dummy echo bytes + BE hi/lo for each word
        resp = [0x00, 0x00]
        for w in words:
            resp.extend([(w >> 8) & 0xFF, w & 0xFF])

        dut, bfm, spi, loader, cs, *_ = self._pair()
        _run_coro(bfm.write_imem(0x04, words))
        loader.write_imem(0x04, words)

        dut._rx_queue = list(resp)
        bfm_rb = _run_coro(bfm.read_imem(0x04, len(words)))
        spi._rx_queue = list(resp)
        ldr_rb = loader.read_imem(0x04, len(words))

        self.assertEqual(ldr_rb, words)
        self.assertEqual(ldr_rb, bfm_rb)
        self.assertEqual(spi.frames[0], [0x01, 0x04] + [b for w in words for b in (w >> 8, w & 0xFF)])
        self.assertEqual(spi.frames[1], [0x02, 0x04] + [0x00] * (2 * len(words)))
        self.assertFramesMatchBfm(dut, spi, cs)

    def test_csr_write_and_read(self):
        resp = [0x00, 0x00, 0x5C]
        dut, bfm, spi, loader, cs, *_ = self._pair()

        _run_coro(bfm.write_csr(0x25, 0x1F))
        loader.write_csr(0x25, 0x1F)

        dut._rx_queue = list(resp)
        bfm_val = _run_coro(bfm.read_csr(0x25))
        spi._rx_queue = list(resp)
        ldr_val = loader.read_csr(0x25)

        self.assertEqual(ldr_val, 0x5C)
        self.assertEqual(ldr_val, bfm_val)
        self.assertEqual(spi.frames[0], [0x03, 0x25, 0x1F])
        self.assertEqual(spi.frames[1], [0x04, 0x25, 0x00])
        self.assertFramesMatchBfm(dut, spi, cs)

    def test_push_tx_and_pull_rx_both_sms(self):
        tx0 = [0x55, 0xA3, 0x42]
        tx1 = [0xDE, 0xAD]
        rx0_resp = [0x00, 0x00, 0x11, 0x22, 0x33]
        rx1_resp = [0x00, 0x00, 0xBE, 0xEF]

        dut, bfm, spi, loader, cs, *_ = self._pair()
        _run_coro(bfm.push_tx(0, tx0))
        loader.push_tx(0, tx0)
        _run_coro(bfm.push_tx(1, tx1))
        loader.push_tx(1, tx1)

        dut._rx_queue = list(rx0_resp)
        bfm_rx0 = _run_coro(bfm.pull_rx(0, 3))
        spi._rx_queue = list(rx0_resp)
        ldr_rx0 = loader.pull_rx(0, 3)

        dut._rx_queue = list(rx1_resp)
        bfm_rx1 = _run_coro(bfm.pull_rx(1, 2))
        spi._rx_queue = list(rx1_resp)
        ldr_rx1 = loader.pull_rx(1, 2)

        self.assertEqual(ldr_rx0, [0x11, 0x22, 0x33])
        self.assertEqual(ldr_rx0, bfm_rx0)
        self.assertEqual(ldr_rx1, [0xBE, 0xEF])
        self.assertEqual(ldr_rx1, bfm_rx1)
        self.assertEqual(spi.frames[0], [0x05, 0x00] + tx0)
        self.assertEqual(spi.frames[1], [0x05, 0x01] + tx1)
        self.assertEqual(spi.frames[2], [0x06, 0x00, 0x00, 0x00, 0x00])
        self.assertEqual(spi.frames[3], [0x06, 0x01, 0x00, 0x00])
        self.assertFramesMatchBfm(dut, spi, cs)

    def test_fifo_levels_and_pc_and_status(self):
        dut, bfm, spi, loader, cs, *_ = self._pair()

        # SM0: rx_cnt=3, tx_cnt=2 -> 0x32; SM1: rx_cnt=1, tx_cnt=4 -> 0x14
        dut._rx_queue = [0x00, 0x00, 0x32]
        bfm_l0 = _run_coro(bfm.read_fifo_levels(0))
        spi._rx_queue = [0x00, 0x00, 0x32]
        ldr_l0 = loader.read_fifo_levels(0)

        dut._rx_queue = [0x00, 0x00, 0x14]
        bfm_l1 = _run_coro(bfm.read_fifo_levels(1))
        spi._rx_queue = [0x00, 0x00, 0x14]
        ldr_l1 = loader.read_fifo_levels(1)

        dut._rx_queue = [0x00, 0x00, 0x25]
        bfm_pc1 = _run_coro(bfm.read_sm_pc(1))
        spi._rx_queue = [0x00, 0x00, 0x25]
        ldr_pc1 = loader.read_sm_pc(1)

        dut._rx_queue = [0x00, 0x00, 0xAA, 0x00, 0x00, 0x55]
        bfm_st = _run_coro(bfm.read_glb_status())
        spi._rx_queue = [0x00, 0x00, 0xAA, 0x00, 0x00, 0x55]
        ldr_st = loader.read_glb_status()

        self.assertEqual(ldr_l0, (3, 2))
        self.assertEqual(ldr_l0, bfm_l0)
        self.assertEqual(ldr_l1, (1, 4))
        self.assertEqual(ldr_l1, bfm_l1)
        self.assertEqual(ldr_pc1, 0x25)
        self.assertEqual(ldr_pc1, bfm_pc1)
        self.assertEqual(ldr_st, (0xAA, 0x55))
        self.assertEqual(ldr_st, bfm_st)
        self.assertFramesMatchBfm(dut, spi, cs)

    def test_crc_write_and_read_msb_first(self):
        crc_resp = [0x00, 0x00, 0xCB, 0xF4, 0x39, 0x26]
        dut, bfm, spi, loader, cs, *_ = self._pair()

        _run_coro(bfm.crc_write(ldr.CRC_REG_POLY, 0x04C11DB7))
        loader.crc_write(ldr.CRC_REG_POLY, 0x04C11DB7)

        _run_coro(bfm.crc_write(ldr.CRC_REG_FAULT_MASK, 0xDEADBEEF))
        loader.crc_write(ldr.CRC_REG_FAULT_MASK, 0xDEADBEEF)

        dut._rx_queue = list(crc_resp)
        bfm_crc = _run_coro(bfm.crc_read(ldr.CRC_REG_RESULT))
        spi._rx_queue = list(crc_resp)
        ldr_crc = loader.crc_read(ldr.CRC_REG_RESULT)

        self.assertEqual(ldr_crc, 0xCBF43926)
        self.assertEqual(ldr_crc, bfm_crc)
        self.assertEqual(spi.frames[0], [0x07, 0x00, 0x04, 0xC1, 0x1D, 0xB7])
        self.assertEqual(spi.frames[1], [0x07, 0x05, 0xDE, 0xAD, 0xBE, 0xEF])
        self.assertEqual(spi.frames[2], [0x08, 0x06, 0x00, 0x00, 0x00, 0x00])
        self.assertFramesMatchBfm(dut, spi, cs)

    def test_ctrl_and_slot_wheel_csr_09(self):
        dut, bfm, spi, loader, cs, *_ = self._pair()

        for flags in (
            ldr.CTRL_RUN_SM0,
            ldr.CTRL_RUN_SM1,
            ldr.CTRL_RUN_BOTH,
            ldr.CTRL_STEP,
            ldr.CTRL_SOFT_RST,
            ldr.CTRL_CLR_IRQ,
        ):
            _run_coro(bfm.ctrl(flags))
            loader.ctrl(flags)

        # GLB_SLOT_WHEEL (CSR 0x09)
        _run_coro(bfm.write_csr(0x09, 0x88))
        ret75 = loader.set_slot_wheel(0x08, auto_skip=True)
        _run_coro(bfm.write_csr(0x09, 0x8A))
        ret50 = loader.set_slot_wheel(0x0A, auto_skip=True)
        _run_coro(bfm.write_csr(0x09, 0x0A))
        ret_fix = loader.set_slot_wheel(0x0A, auto_skip=False)

        self.assertEqual((ret75, ret50, ret_fix), (0x88, 0x8A, 0x0A))
        self.assertEqual(spi.frames[-3:], [[0x03, 0x09, 0x88], [0x03, 0x09, 0x8A], [0x03, 0x09, 0x0A]])
        self.assertFramesMatchBfm(dut, spi, cs)

    def test_load_sm_config_exact_match(self):
        cfg = {
            "clkdiv": 0x0123,
            "in_base": 3,
            "out_base": 9,
            "set_base": 5,
            "sideset_base": 1,
            "out_cnt": 2,
            "set_cnt": 3,
            "sideset_cnt": 2,
            "jmp_pin": 7,
            "od_en": 1,
            "wrap_top": 34,
            "wrap_bot": 32,
            "jmp_base": 32,
            "in_right": 1,
            "out_right": 0,
            "autopush": 1,
            "autopull": 1,
            "push_thresh": 8,
            "codec_mode": ldr.CODEC_MANCH,
            "diff_en": 1,
            "inv_tx": 1,
            "inv_rx": 0,
            "fe_tx_en": 1,
            "fe_rx_en": 1,
            "dpll_en": 1,
            "stuff_n": 6,
            "stuff_pol": 1,
            "stuff_both_pol": 1,
            "dpll_gain": 3,
            "fe_period_q8_4": 0x0280,
            "fe_out_pin": 2,
            "fe_in_pin": 4,
            "status_sel": 6,
            "clkdiv_frac": 136,
        }
        dut, bfm, spi, loader, cs, *_ = self._pair()
        _run_coro(bfm.load_sm_config(0, cfg))
        loader.load_sm_config(0, cfg)
        _run_coro(bfm.load_sm_config(1, cfg))
        loader.load_sm_config(1, cfg)
        self.assertEqual(len(spi.frames), 34)
        # Verify FE_CFG1[7] (stuff_both_pol=1) and Q16.8 clkdiv_frac CSRs (0x30/0x50)
        self.assertEqual(spi.frames[0x0B], [0x03, 0x2B, 0xBE])
        self.assertEqual(spi.frames[16], [0x03, 0x30, 136])
        self.assertEqual(spi.frames[17 + 0x0B], [0x03, 0x4B, 0xBE])
        self.assertEqual(spi.frames[33], [0x03, 0x50, 136])
        self.assertFramesMatchBfm(dut, spi, cs)

    def test_reset_chip_hw_and_soft(self):
        _dut, _bfm, spi, loader, cs, rst_n, emul_en = self._pair()
        loader.reset_chip(hold_ms=0, settle_ms=0, enable=True)
        self.assertEqual(rst_n.history, [1, 0, 1])
        self.assertEqual(emul_en.history, [1, 0, 1])
        self.assertEqual(cs.val, 1)
        self.assertEqual(spi.frames, [])

        # Soft reset path
        loader.reset_chip(soft=True)
        self.assertEqual(spi.frames, [[0x0F, 0x08]])

        # Fallback to soft reset when no hw rst_n pin is attached
        no_rst_spi = _MockSPI(_MockPin(1))
        loader_no_rst = ldr.ChronoWireLoader(spi=no_rst_spi, cs_n=no_rst_spi.cs_pin)
        loader_no_rst.reset_chip()
        self.assertEqual(no_rst_spi.frames, [[0x0F, 0x08]])

    def test_transfer_fn_and_csr_burst(self):
        seen = []

        def fake_xfer(tx_buf):
            seen.append(list(tx_buf))
            return [0x00, 0x00, 0xAA, 0xBB]

        cs = _MockPin(1)
        loader = ldr.ChronoWireLoader(cs_n=cs, transfer_fn=fake_xfer)
        loader.write_csr_burst(0x20, [0x11, 0x22])
        got = loader.read_csr_burst(0x20, 2)
        self.assertEqual(seen, [[0x03, 0x20, 0x11, 0x22], [0x04, 0x20, 0x00, 0x00]])
        self.assertEqual(got, [0xAA, 0xBB])
        self.assertEqual(cs.val, 1)

    def test_load_sm_config_v2_defaults_backward_compat(self):
        # Without stuff_both_pol or clkdiv_frac, FE_CFG1[7] stays 0 and 0x30/0x50 are not written
        cs = _MockPin(1)
        spi = _MockSPI(cs)
        loader = ldr.ChronoWireLoader(spi=spi, cs_n=cs)
        loader.load_sm_config(0, {"stuff_n": 5, "stuff_pol": 1, "dpll_gain": 2})
        self.assertEqual(len(spi.frames), 16)
        self.assertEqual(spi.frames[0x0B], [0x03, 0x2B, 0x2D])  # bit7=0

    def test_validation_errors(self):
        _dut, _bfm, _spi, loader, *_ = self._pair()
        with self.assertRaises(ValueError):
            loader.write_imem(256, [0x0000])
        with self.assertRaises(ValueError):
            loader.write_imem(255, [0x0000, 0x0001])
        with self.assertRaises(ValueError):
            loader.read_imem(-1, 1)
        with self.assertRaises(ValueError):
            loader.push_tx(2, [0x00])
        with self.assertRaises(ValueError):
            loader.pull_rx(2, 1)
        with self.assertRaises(ValueError):
            loader.read_fifo_levels(2)
        with self.assertRaises(ValueError):
            loader.crc_write(8, 0)
        with self.assertRaises(ValueError):
            loader.crc_read(-1)
        with self.assertRaises(ValueError):
            loader.set_slot_wheel(0x10)
        with self.assertRaises(ValueError):
            ldr.ChronoWireLoader()  # neither spi nor transfer_fn
        with self.assertRaises(ValueError):
            ldr.demo_usb_ls_loopback(loader, payload=(1, 2, 3, 4))
        with self.assertRaises(ValueError):
            ldr.demo_eth_10baset_loopback(loader, frame=(1, 2, 3, 4))

    def test_builtin_firmware_matches_assembler(self):
        self.assertEqual(
            ldr.DEMO_UART_TX_FW["words"],
            assemble((ROOT / "firmware" / "uart_tx.asm").read_text()).words,
        )
        self.assertEqual(
            ldr.DEMO_WS2812B_FW["words"],
            assemble((ROOT / "firmware" / "ws2812b_tx.asm").read_text()).words,
        )
        self.assertEqual(
            ldr.DEMO_I2C_WRITE_FW["words"],
            assemble((ROOT / "firmware" / "i2c_write_byte.asm").read_text()).words,
        )
        # Ensure all built-in demos fit in the active 64-word IMEM
        for fw in (
            ldr.DEMO_UART_TX_FW,
            ldr.DEMO_SPI_MODE0_FW,
            ldr.DEMO_I2C_WRITE_FW,
            ldr.DEMO_WS2812B_FW,
            ldr.DEMO_USB_LS_TX_FW,
            ldr.DEMO_FE_RX_FW,
            ldr.DEMO_ETH_10BASET_TX_FW,
        ):
            self.assertLessEqual(fw["origin"] + len(fw["words"]), ldr.IMEM_ACTIVE_DEPTH)

    def test_load_firmware_formats_and_files(self):
        prog = assemble((ROOT / "firmware" / "uart_tx.asm").read_text())
        raw_bin = b"".join(w.to_bytes(2, "big") for w in prog.words)
        cs = _MockPin(1)
        spi = _MockSPI(cs)
        loader = ldr.ChronoWireLoader(spi=spi, cs_n=cs, imem_depth=64)

        loader.load_firmware(prog.to_dict())
        loader.load_firmware({"hex": prog.to_hex_list(), "origin": 16})
        loader.load_firmware(raw_bin, addr=8)
        loader.load_firmware(prog)

        with tempfile.TemporaryDirectory() as tmp:
            p_json = Path(tmp) / "fw.json"
            p_hex = Path(tmp) / "fw.hex"
            p_bin = Path(tmp) / "fw.bin"
            p_json.write_text(json.dumps(prog.to_dict()), encoding="utf-8")
            p_hex.write_text(prog.to_hex_text(), encoding="utf-8")
            p_bin.write_bytes(raw_bin)
            loader.load_firmware_file(str(p_json))
            loader.load_firmware_file(str(p_hex), addr=4)
            loader.load_firmware_file(str(p_bin), addr=12)

        expected_be = [b for w in prog.words for b in (w >> 8, w & 0xFF)]
        self.assertEqual(spi.frames[0], [0x01, 0x00] + expected_be)
        self.assertEqual(spi.frames[1], [0x01, 0x10] + expected_be)
        self.assertEqual(spi.frames[2], [0x01, 0x08] + expected_be)
        self.assertEqual(spi.frames[3], [0x01, 0x00] + expected_be)
        self.assertEqual(spi.frames[4], [0x01, 0x00] + expected_be)
        self.assertEqual(spi.frames[5], [0x01, 0x04] + expected_be)
        self.assertEqual(spi.frames[6], [0x01, 0x0C] + expected_be)

    def test_smoke_demos_emit_valid_sequences(self):
        # Verify each smoke demo executes cleanly and programs expected slot wheel / CTRL
        cs = _MockPin(1)
        spi = _MockSPI(cs)
        loader = ldr.ChronoWireLoader(spi=spi, cs_n=cs)

        info_u = ldr.demo_uart_tx(loader, b"A", verify=False)
        self.assertAlmostEqual(info_u["actual_baud"], 115384.6, delta=5.0)
        self.assertEqual(spi.frames[-1], [0x05, 0x00, 0x41])

        spi.frames.clear()
        ldr.demo_ws2812b(loader, (0x10, 0x20, 0x30), verify=False)
        self.assertEqual(spi.frames[-1], [0x05, 0x00, 0x10, 0x20, 0x30])

        spi.frames.clear()
        ldr.demo_spi_mode0(loader, b"\xA5", wait_rx=False, verify=False)
        self.assertIn([0x05, 0x00, 0xA5], spi.frames)
        self.assertEqual(spi.frames[-1], [0x0F, 0x01])

        spi.frames.clear()
        ldr.demo_i2c_write(loader, (0xA6,), wait_ack=False, verify=False)
        self.assertIn([0x05, 0x00, 0xA6], spi.frames)
        self.assertEqual(spi.frames[-1], [0x0F, 0x01])

        spi.frames.clear()
        ldr.demo_usb_ls_loopback(loader, (0x80, 0xC3, 0xFF), timeout_ms=0, verify=False)
        self.assertIn([0x03, 0x09, 0x8A], spi.frames)
        self.assertIn([0x05, 0x00, 3, 0x80, 0xC3, 0xFF], spi.frames)

        spi.frames.clear()
        ldr.demo_eth_10baset_loopback(loader, (0x55, 0xD5, 0xA3), timeout_ms=0, verify=False)
        self.assertIn([0x03, 0x09, 0x88], spi.frames)
        self.assertIn([0x05, 0x00, 3, 0x55, 0xD5, 0xA3], spi.frames)


if __name__ == "__main__":
    unittest.main()
