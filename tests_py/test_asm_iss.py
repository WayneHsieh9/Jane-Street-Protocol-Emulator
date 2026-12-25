#!/usr/bin/env python3
"""Automated test suite for ChronoWire assembler, disassembler, ISS, codecs,
CRC engine, and firmware library.

Runnable with either:
    python3 -m unittest tests_py/test_asm_iss.py -v
    pytest tests_py/test_asm_iss.py -v
"""

from __future__ import annotations

import json
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from sim.iss import (
    CODEC_MANCH,
    CODEC_NRZI,
    CODEC_RAW,
    CRC_REG_CFG,
    CRC_REG_DATA_IN,
    CRC_REG_FAULT_MASK,
    CRC_REG_INIT,
    CRC_REG_POLY,
    CRC_REG_RESULT,
    CRC_REG_XOROUT,
    CSR_FIFO_LVL_0,
    CSR_GLB_CTRL,
    CSR_GLB_IRQ,
    CSR_GLB_LOOP_MAP,
    CSR_GLB_STATUS,
    CSR_SM0_BASE,
    CSR_SM0_PC,
    OFF_CLKDIV_LO,
    OFF_FE_CFG0,
    OFF_FE_CFG1,
    OFF_FE_PERIOD_HI,
    OFF_FE_PERIOD_LO,
    OFF_PIN_BASE,
    OFF_PIN_BASE2,
    OFF_PIN_CNT,
    OFF_PIN_JMP,
    OFF_SHIFT_CTRL,
    BitStuffer,
    ChronoWireISS,
    CrcEngine,
    FrontEndSlice,
    SmConfig,
    manch_decode,
    manch_encode,
    nrzi_decode,
    nrzi_encode,
)
from tools.asm import (
    AsmError,
    CTRL_CMDS,
    FE_EVENTS,
    IN_SRCS,
    JMP_CONDS,
    MOV_OPS,
    MOV_REGS,
    OUT_DSTS,
    SET_DSTS,
    WAIT_SRCS,
    assemble,
    assemble_file,
    disasm,
)

FIRMWARE_DIR = ROOT / "firmware"


class TestAssemblerDisassembler(unittest.TestCase):
    """Exact binary encoding & round-trip asm <-> disasm tests."""

    def test_jmp_all_conditions(self) -> None:
        cases = [
            ("JMP 0", 0, 0),
            ("JMP !X 5", 1, 5),
            ("JMP X-- 12", 2, 12),
            ("JMP !Y 3", 3, 3),
            ("JMP Y-- 31", 4, 31),
            ("JMP X!=Y 7", 5, 7),
            ("JMP PIN 1", 6, 1),
            ("JMP !OSRE 19", 7, 19),
        ]
        for text, cond, target in cases:
            prog = assemble(text)
            expected = (0b000 << 13) | (cond << 5) | target
            self.assertEqual(prog.words[0], expected, text)
            rt = assemble(disasm(prog.words[0]))
            self.assertEqual(rt.words[0], expected, f"round-trip failed: {text}")

    def test_wait_all_sources_and_fe_events(self) -> None:
        for pol in (0, 1):
            for src_name, src_code in [("GPIO", 0), ("PIN", 1)]:
                for idx in (0, 7, 15):
                    text = f"WAIT {pol} {src_name} {idx}"
                    w = assemble(text).words[0]
                    expected = (0b001 << 13) | (pol << 7) | (src_code << 5) | idx
                    self.assertEqual(w, expected, text)
                    self.assertEqual(assemble(disasm(w)).words[0], expected)

        # IRQ wait with and without autoclear
        w_irq = assemble("WAIT 1 IRQ 5").words[0]
        self.assertEqual(w_irq, (0b001 << 13) | (1 << 7) | (2 << 5) | 5)
        self.assertEqual(assemble(disasm(w_irq)).words[0], w_irq)

        w_irq_clr = assemble("WAIT 1 IRQ 3 CLR").words[0]
        self.assertEqual(w_irq_clr, (0b001 << 13) | (1 << 7) | (2 << 5) | 0x10 | 3)
        self.assertIn("CLR", disasm(w_irq_clr))
        self.assertEqual(assemble(disasm(w_irq_clr)).words[0], w_irq_clr)

        # All 8 FE_EVENT names
        canonical_events = ["RX_BIT", "RX_BYTE", "SE0", "EDGE", "STUFFERR", "LOCK", "TX_RDY", "RX_EOP"]
        for i, ev in enumerate(canonical_events):
            text = f"WAIT 1 FE {ev}"
            w = assemble(text).words[0]
            expected = (0b001 << 13) | (1 << 7) | (3 << 5) | i
            self.assertEqual(w, expected, text)
            self.assertEqual(assemble(disasm(w)).words[0], expected)

    def test_in_out_all_fields_and_16_encoding(self) -> None:
        canonical_in = ["PINS", "X", "Y", "NULL", "STATUS", "FE_RX", "TS", "CRC_LO"]
        for i, src in enumerate(canonical_in):
            for cnt in (1, 8, 16):
                enc_cnt = 0 if cnt == 16 else cnt
                w = assemble(f"IN {src}, {cnt}").words[0]
                expected = (0b010 << 13) | (i << 5) | enc_cnt
                self.assertEqual(w, expected)
                self.assertEqual(assemble(disasm(w)).words[0], expected)

        canonical_out = ["PINS", "X", "Y", "NULL", "PINDIRS", "PC", "FE_TX", "CRC"]
        for i, dst in enumerate(canonical_out):
            for cnt in (1, 8, 16):
                enc_cnt = 0 if cnt == 16 else cnt
                w = assemble(f"OUT {dst}, {cnt}").words[0]
                expected = (0b011 << 13) | (i << 5) | enc_cnt
                self.assertEqual(w, expected)
                self.assertEqual(assemble(disasm(w)).words[0], expected)

    def test_push_pull_all_combinations(self) -> None:
        cases = [
            ("PUSH", 0, 0, 1),
            ("PUSH BLOCK", 0, 0, 1),
            ("PUSH NOBLOCK", 0, 0, 0),
            ("PUSH IFFULL", 0, 1, 1),
            ("PUSH IFFULL BLOCK", 0, 1, 1),
            ("PUSH IFFULL NOBLOCK", 0, 1, 0),
            ("PULL", 1, 0, 1),
            ("PULL BLOCK", 1, 0, 1),
            ("PULL NOBLOCK", 1, 0, 0),
            ("PULL IFEMPTY", 1, 1, 1),
            ("PULL IFEMPTY BLOCK", 1, 1, 1),
            ("PULL IFEMPTY NOBLOCK", 1, 1, 0),
        ]
        for text, is_pull, iff, blk in cases:
            w = assemble(text).words[0]
            expected = (0b100 << 13) | (is_pull << 7) | (iff << 6) | (blk << 5)
            self.assertEqual(w, expected, text)
            self.assertEqual(assemble(disasm(w)).words[0], expected)

    def test_mov_all_ops_and_regs(self) -> None:
        regs = ["PINS", "X", "Y", "ISR", "OSR", "STATUS", "CRC_LO", "TS_LO"]
        for d, dst in enumerate(regs):
            for s, src in enumerate(regs):
                for op_code, form in [(0, f"MOV {dst}, {src}"), (1, f"MOV {dst}, ~{src}"), (2, f"MOV {dst}, ::{src}")]:
                    w = assemble(form).words[0]
                    expected = (0b101 << 13) | (d << 5) | (op_code << 3) | s
                    self.assertEqual(w, expected, form)
                    self.assertEqual(assemble(disasm(w)).words[0], expected)
        # Named op aliases
        self.assertEqual(assemble("MOV X, INV Y").words[0], assemble("MOV X, ~Y").words[0])
        self.assertEqual(assemble("MOV X, BITREV Y").words[0], assemble("MOV X, ::Y").words[0])

    def test_irq_ctrl_set_encodings(self) -> None:
        for idx in range(8):
            w_set = assemble(f"IRQ SET {idx}").words[0]
            self.assertEqual(w_set, (0b110 << 13) | idx)
            self.assertEqual(assemble(disasm(w_set)).words[0], w_set)

            w_clr = assemble(f"IRQ CLR {idx}").words[0]
            self.assertEqual(w_clr, (0b110 << 13) | (1 << 6) | idx)
            self.assertEqual(assemble(disasm(w_clr)).words[0], w_clr)

            w_wait = assemble(f"IRQ WAIT {idx}").words[0]
            self.assertEqual(w_wait, (0b110 << 13) | (1 << 5) | idx)
            self.assertEqual(assemble(disasm(w_wait)).words[0], w_wait)

        for name, code in CTRL_CMDS.items():
            w = assemble(f"CTRL {name}").words[0]
            expected = (0b110 << 13) | 0x80 | code
            self.assertEqual(w, expected, name)
            self.assertEqual(assemble(disasm(w)).words[0], expected)

        set_dsts = ["PINS", "X", "Y", "PINDIRS", "JMP_BASE_LO", "FE_TX_BIT", "RSVD6", "RSVD7"]
        for i, dst in enumerate(set_dsts):
            for imm in (0, 1, 17, 31):
                w = assemble(f"SET {dst}, {imm}").words[0]
                expected = (0b111 << 13) | (i << 5) | imm
                self.assertEqual(w, expected)
                self.assertEqual(assemble(disasm(w)).words[0], expected)

    def test_sideset_and_delay_bit_budget(self) -> None:
        for s in range(4):
            max_delay = (1 << (5 - s)) - 1
            max_side = (1 << s) - 1 if s > 0 else 0
            if s == 0:
                w = assemble(f".sideset 0\nSET X, 1 [{max_delay}]").words[0]
                self.assertEqual((w >> 8) & 0x1F, max_delay)
                self.assertEqual(assemble(disasm(w, sideset_cnt=0), sideset_cnt=0).words[0], w)
                with self.assertRaises(AsmError):
                    assemble(".sideset 0\nSET X, 1 side 0")
            else:
                w = assemble(f".sideset {s}\nSET X, 1 side {max_side} [{max_delay}]").words[0]
                self.assertEqual((w >> 8) & 0x1F, 0x1F)
                self.assertEqual(assemble(disasm(w, sideset_cnt=s), sideset_cnt=s).words[0], w)
                with self.assertRaises(AsmError):
                    assemble(f".sideset {s}\nSET X, 1 side {max_side + 1}")
            with self.assertRaises(AsmError):
                assemble(f".sideset {s}\nSET X, 1 [{max_delay + 1}]")

    def test_directives_and_exports(self) -> None:
        src = """
        .sideset 1
        .define CNT 5
        .org 4
        start:
        .wrap_target
            SET X, CNT side 1 [3]
        loop:
            JMP X-- loop side 0 [1]
        .wrap
        """
        prog = assemble(src, jmp_base=4)
        self.assertEqual(prog.origin, 4)
        self.assertEqual(prog.wrap_bot, 4)
        self.assertEqual(prog.wrap_top, 5)
        self.assertEqual(prog.sideset_cnt, 1)
        self.assertEqual(prog.labels, {"start": 4, "loop": 5})
        self.assertEqual(len(prog.words), 2)
        self.assertEqual(len(prog.to_hex_list()), 2)
        meta = json.loads(prog.to_json())
        self.assertEqual(meta["wrap_bot"], 4)
        self.assertEqual(meta["wrap_top"], 5)
        with tempfile.TemporaryDirectory() as td:
            p = Path(td) / "out.hex"
            prog.write_hex(p)
            self.assertEqual(p.read_text().strip().splitlines(), prog.to_hex_list())

    def test_all_firmware_assemble_and_disasm(self) -> None:
        expected_files = [
            "uart_tx.asm",
            "uart_rx.asm",
            "spi_mode0_ctrl.asm",
            "spi_mode1_ctrl.asm",
            "i2c_write_byte.asm",
            "usb_ls_tx_sketch.asm",
            "eth_10baset_tx_sketch.asm",
            "ws2812b_tx.asm",
        ]
        for fname in expected_files:
            path = FIRMWARE_DIR / fname
            self.assertTrue(path.exists(), f"missing {path}")
            prog = assemble_file(path)
            self.assertGreater(len(prog.words), 0, fname)
            for w in prog.words:
                txt = disasm(w, sideset_cnt=prog.sideset_cnt)
                rt = assemble(txt, sideset_cnt=prog.sideset_cnt)
                self.assertEqual(rt.words[0], w, f"{fname}: disasm mismatch for 0x{w:04x} -> '{txt}'")


class TestCrcGoldenVectors(unittest.TestCase):
    """Standard CRC check values for USB, CAN, and Ethernet."""

    CHECK_DATA = b"123456789"

    def test_crc5_usb(self) -> None:
        crc = CrcEngine()
        crc.configure(width=5, poly=0x05, init=0x1F, ref_in=True, ref_out=True, xorout=0x1F)
        crc.feed_bytes(self.CHECK_DATA)
        self.assertEqual(crc.result, 0x19)

        # USB token 11-bit vector: addr=0x00, endp=0x0 -> CRC5 = 0x02
        crc.reset()
        crc.feed_data(0x000, 11)
        self.assertEqual(crc.result, 0x02)

    def test_crc16_usb(self) -> None:
        crc = CrcEngine()
        crc.configure(width=16, poly=0x8005, init=0xFFFF, ref_in=True, ref_out=True, xorout=0xFFFF)
        crc.feed_bytes(self.CHECK_DATA)
        self.assertEqual(crc.result, 0xB4C8)

    def test_crc15_can(self) -> None:
        crc = CrcEngine()
        crc.configure(width=15, poly=0x4599, init=0x0000, ref_in=False, ref_out=False, xorout=0x0000)
        crc.feed_bytes(self.CHECK_DATA)
        self.assertEqual(crc.result, 0x059E)

    def test_crc32_ieee_ethernet(self) -> None:
        crc = CrcEngine()
        crc.configure(width=32, poly=0x04C11DB7, init=0xFFFFFFFF, ref_in=True, ref_out=True, xorout=0xFFFFFFFF)
        crc.feed_bytes(self.CHECK_DATA)
        self.assertEqual(crc.result, 0xCBF43926)

    def test_crc_registers_and_fault_mask(self) -> None:
        crc = CrcEngine()
        crc.write_reg(CRC_REG_POLY, 0x04C11DB7)
        crc.write_reg(CRC_REG_INIT, 0xFFFFFFFF)
        crc.write_reg(CRC_REG_XOROUT, 0xFFFFFFFF)
        crc.write_reg(CRC_REG_CFG, 32 | (1 << 6) | (1 << 7))
        for b in self.CHECK_DATA:
            crc.write_reg(CRC_REG_DATA_IN, b)
        self.assertEqual(crc.read_reg(CRC_REG_RESULT), 0xCBF43926)
        crc.write_reg(CRC_REG_FAULT_MASK, 0x000000FF)
        self.assertEqual(crc.read_reg(CRC_REG_RESULT), 0xCBF43926 ^ 0xFF)


class TestCodecsAndBitStuffer(unittest.TestCase):
    """Bit-stuffer (N=5, N=6), NRZI, and Manchester codec round-trips."""

    def test_usb_stuffer_n6_roundtrip_and_error(self) -> None:
        data = [1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 1]
        tx = BitStuffer(n=6, pol=1, both_pol=False)
        stuffed = tx.encode_bits(data)
        # No run of >6 consecutive 1s allowed on wire
        run = 0
        for b in stuffed:
            run = run + 1 if b == 1 else 0
            self.assertLessEqual(run, 6)
        rx = BitStuffer(n=6, pol=1, both_pol=False)
        recovered = rx.decode_bits(stuffed)
        self.assertEqual(recovered, data)
        self.assertFalse(rx.stuff_err)

        # Corrupt stuff bit (7 consecutive 1s)
        rx_err = BitStuffer(n=6, pol=1, both_pol=False)
        rx_err.decode_bits([1, 1, 1, 1, 1, 1, 1])
        self.assertTrue(rx_err.stuff_err)

    def test_hdlc_and_can_stuffer_n5(self) -> None:
        # HDLC (single polarity pol=1, N=5)
        hdlc_data = [0, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 1, 1, 1, 1, 1, 0]
        tx_h = BitStuffer(n=5, pol=1, both_pol=False)
        wire_h = tx_h.encode_bits(hdlc_data)
        rx_h = BitStuffer(n=5, pol=1, both_pol=False)
        self.assertEqual(rx_h.decode_bits(wire_h), hdlc_data)
        self.assertFalse(rx_h.stuff_err)

        # CAN (both polarities, N=5)
        can_data = [0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 0, 0, 0, 0, 0, 1, 1, 1, 1, 1, 1, 0]
        tx_c = BitStuffer(n=5, pol=0, both_pol=True)
        wire_c = tx_c.encode_bits(can_data)
        run = 1
        for i in range(1, len(wire_c)):
            run = run + 1 if wire_c[i] == wire_c[i - 1] else 1
            self.assertLessEqual(run, 5)
        rx_c = BitStuffer(n=5, pol=0, both_pol=True)
        self.assertEqual(rx_c.decode_bits(wire_c), can_data)
        self.assertFalse(rx_c.stuff_err)

        # Corrupt CAN stuff bit
        rx_bad = BitStuffer(n=5, pol=0, both_pol=True)
        rx_bad.decode_bits([0, 0, 0, 0, 0, 0])
        self.assertTrue(rx_bad.stuff_err)

    def test_nrzi_roundtrip(self) -> None:
        bits = [0, 0, 0, 0, 0, 0, 0, 1, 1, 0, 1, 1, 1, 1, 0, 0, 1, 0]
        for inv in (False, True):
            syms = nrzi_encode(bits, init_state=1, inv=inv)
            dec = nrzi_decode(syms, init_state=1, inv=inv)
            self.assertEqual(dec, bits)

    def test_manchester_roundtrip_and_violation(self) -> None:
        bits = [1, 0, 1, 0, 1, 1, 0, 0, 0, 1, 1, 1, 0]
        for inv in (False, True):
            half = manch_encode(bits, inv=inv)
            self.assertEqual(len(half), 2 * len(bits))
            self.assertEqual(manch_decode(half, inv=inv), bits)
        with self.assertRaises(ValueError):
            manch_decode([0, 0])

    def test_frontend_slice_usb_nrzi_stuff_eop(self) -> None:
        cfg_tx = SmConfig(
            codec_mode=CODEC_NRZI,
            diff_en=True,
            fe_tx_en=True,
            stuff_n=6,
            stuff_pol=1,
            fe_period_q8_4=0x0040,  # 4 clk/bit for fast sim
            fe_out_pin=0,
        )
        cfg_rx = SmConfig(
            codec_mode=CODEC_NRZI,
            diff_en=True,
            fe_rx_en=True,
            dpll_en=True,
            dpll_gain=2,
            stuff_n=6,
            stuff_pol=1,
            fe_period_q8_4=0x0040,
            fe_in_pin=0,
        )
        tx = FrontEndSlice()
        rx = FrontEndSlice()
        payload = 0xFF  # 8 consecutive 1s -> forces bit stuffing!
        tx.enqueue_tx_bits(payload, 8)
        rx_bits = []
        seen_se0 = False
        # Run long enough for 8 bits + 1 stuff bit
        for _ in range(44):
            _, out_val, _, _ = tx.step(cfg_tx, 0x01)
            rx.step(cfg_rx, out_val)
            if rx.rx_bit_valid:
                rx_bits.append(rx.pop_rx_bit())
        self.assertEqual(rx_bits[:8], [1] * 8)
        self.assertFalse(rx.stuff_err)
        # Trigger SE0 EOP
        tx.trigger_eop()
        for _ in range(12):
            _, out_val, _, _ = tx.step(cfg_tx, 0x01)
            rx.step(cfg_rx, out_val)
            if rx.se0_det:
                seen_se0 = True
        self.assertTrue(seen_se0)

    def test_frontend_slice_manchester_loopback(self) -> None:
        cfg_tx = SmConfig(
            codec_mode=CODEC_MANCH,
            diff_en=True,
            fe_tx_en=True,
            fe_period_q8_4=0x0060,  # 6 clk/bit, 3 clk/half-bit (10BASE-T @ 60 MHz!)
            fe_out_pin=0,
        )
        cfg_rx = SmConfig(
            codec_mode=CODEC_MANCH,
            diff_en=True,
            fe_rx_en=True,
            dpll_en=False,
            fe_period_q8_4=0x0060,
            fe_in_pin=0,
        )
        tx = FrontEndSlice()
        rx = FrontEndSlice()
        tx.enqueue_tx_bits(0xD5, 8)
        rx_bytes = []
        for _ in range(70):
            _, out_val, _, _ = tx.step(cfg_tx, 0x01)
            rx.step(cfg_rx, out_val)
            if rx.rx_byte_valid:
                rx_bytes.append(rx.pop_rx_byte())
        self.assertEqual(rx_bytes, [0xD5])


class TestFirmwareOnISS(unittest.TestCase):
    """Execute actual assembled firmware programs on the cycle-accurate ISS."""

    def test_uart_tx_waveform_and_rx_loopback(self) -> None:
        tx_prog = assemble_file(FIRMWARE_DIR / "uart_tx.asm")
        rx_prog = assemble_file(FIRMWARE_DIR / "uart_rx.asm")

        iss = ChronoWireISS()
        # SM0: UART TX on uio[0]
        iss.load_program(
            tx_prog.words,
            addr=0,
            sm=0,
            wrap_bot=tx_prog.wrap_bot,
            wrap_top=tx_prog.wrap_top,
            sideset_cnt=tx_prog.sideset_cnt,
            jmp_base=0,
        )
        iss.cfg[0].out_base = 0
        iss.cfg[0].set_base = 0
        iss.cfg[0].out_cnt_m1 = 0
        iss.cfg[0].set_cnt_m1 = 0
        iss.cfg[0].out_right = True
        iss.cfg[0].clkdiv = 0
        iss.ctx[0].pc = 0  # run SET PINDIRS / SET PINS init at addr 0 first

        # SM1: UART RX on uio[0] (reads resolved uio_in[0] directly)
        rx_base = 32
        iss.load_program(
            rx_prog.words,
            addr=rx_base,
            sm=1,
            wrap_bot=rx_base + rx_prog.wrap_bot,
            wrap_top=rx_base + rx_prog.wrap_top,
            sideset_cnt=rx_prog.sideset_cnt,
            jmp_base=rx_base,
        )
        iss.cfg[1].in_base = 0
        iss.cfg[1].in_right = True
        iss.cfg[1].clkdiv = 0

        test_bytes = [0x55, 0xA3, 0x00, 0xFF]
        iss.push_tx(0, test_bytes)
        iss.sm_en = [True, True]

        # Capture TX pin trace and verify exact UART framing for first byte (0x55)
        tx_trace = []
        for _ in range(420):
            iss.step()
            tx_trace.append(iss.uio_in & 1)

        # Find first falling edge (START bit)
        start_idx = next(i for i in range(1, len(tx_trace)) if tx_trace[i - 1] == 1 and tx_trace[i] == 0)
        # Sample at center of START, D0..D7, STOP (8 ticks per bit)
        sampled_bits = [tx_trace[start_idx + 4 + 8 * k] for k in range(10)]
        self.assertEqual(sampled_bits[0], 0)  # START
        rx_val = sum(sampled_bits[1 + b] << b for b in range(8))
        self.assertEqual(rx_val, test_bytes[0])
        self.assertEqual(sampled_bits[9], 1)  # STOP

        # Verify SM1 (uart_rx.asm) received every single byte cleanly!
        received = []
        while not iss.rx_fifo[1].empty:
            received.append(iss.pull_rx(1))
        self.assertEqual(received, test_bytes)

    def test_spi_mode0_full_duplex_loopback(self) -> None:
        prog = assemble_file(FIRMWARE_DIR / "spi_mode0_ctrl.asm")
        iss = ChronoWireISS()
        iss.load_program(
            prog.words,
            addr=0,
            sm=0,
            wrap_bot=prog.wrap_bot,
            wrap_top=prog.wrap_top,
            sideset_cnt=prog.sideset_cnt,
            jmp_base=0,
        )
        # uio[0]=SCK, uio[1]=CS_n, uio[2]=MOSI, uio[3]=MISO
        c = iss.cfg[0]
        c.sideset_base = 0
        c.sideset_cnt = 2
        c.out_base = 2
        c.out_cnt_m1 = 0
        c.in_base = 3
        c.out_right = False
        c.in_right = False
        iss.ctx[0].out_oe = 0b0111  # SCK, CS_n, MOSI outputs
        iss.ctx[0].out_val = 0b0010  # CS_n=1, SCK=0
        iss.ext_uio_oe = 0b1000  # external target drives MISO (uio[3])

        # Simulated SPI Mode 0 Target (responds with target_tx_bytes)
        tx_bytes = [0xA5, 0x3C, 0x00, 0xFF]
        target_reply = [0x5A, 0xC3, 0x81, 0x7E]
        target_captured = []
        byte_idx = 0
        bit_idx = 0
        cur_rx = 0
        prev_sck = 0
        prev_cs = 1

        def drive_miso(bit_val: int) -> None:
            iss.ext_uio_out = (bit_val & 1) << 3

        drive_miso((target_reply[0] >> 7) & 1)
        iss.push_tx(0, tx_bytes)
        iss.sm_en = [True, False]

        for _ in range(400):
            iss.step()
            sck = (iss.uio_in >> 0) & 1
            cs_n = (iss.uio_in >> 1) & 1
            mosi = (iss.uio_in >> 2) & 1

            if prev_cs == 1 and cs_n == 0:
                bit_idx = 0
                cur_rx = 0
                drive_miso((target_reply[byte_idx] >> 7) & 1)
            elif cs_n == 0:
                if prev_sck == 0 and sck == 1:
                    # Mode 0: sample MOSI on rising edge
                    cur_rx = (cur_rx << 1) | mosi
                    bit_idx += 1
                    if bit_idx == 8:
                        target_captured.append(cur_rx)
                        byte_idx = min(byte_idx + 1, len(target_reply) - 1)
                elif prev_sck == 1 and sck == 0 and bit_idx < 8:
                    # Mode 0: shift next MISO on falling edge
                    drive_miso((target_reply[byte_idx] >> (7 - bit_idx)) & 1)

            prev_sck = sck
            prev_cs = cs_n

        ctrl_rx = []
        while not iss.rx_fifo[0].empty:
            ctrl_rx.append(iss.pull_rx(0))

        self.assertEqual(target_captured, tx_bytes)
        self.assertEqual(ctrl_rx, target_reply)

    def test_spi_mode1_controller(self) -> None:
        prog = assemble_file(FIRMWARE_DIR / "spi_mode1_ctrl.asm")
        iss = ChronoWireISS()
        iss.load_program(
            prog.words,
            addr=0,
            sm=0,
            wrap_bot=prog.wrap_bot,
            wrap_top=prog.wrap_top,
            sideset_cnt=prog.sideset_cnt,
            jmp_base=0,
        )
        c = iss.cfg[0]
        c.sideset_base = 0
        c.sideset_cnt = 2
        c.out_base = 2
        c.out_cnt_m1 = 0
        c.in_base = 3
        c.out_right = False
        c.in_right = False
        iss.ctx[0].out_oe = 0b0111
        iss.ctx[0].out_val = 0b0010
        iss.ext_uio_oe = 0b1000

        tx_byte = 0x96
        target_byte = 0x69
        captured = 0
        bits = 0
        prev_sck = 0
        prev_cs = 1

        iss.push_tx(0, tx_byte)
        iss.sm_en = [True, False]

        for _ in range(120):
            iss.step()
            sck = (iss.uio_in >> 0) & 1
            cs_n = (iss.uio_in >> 1) & 1
            mosi = (iss.uio_in >> 2) & 1
            if cs_n == 0:
                if prev_sck == 0 and sck == 1:
                    # Mode 1: target shifts MISO on rising edge
                    iss.ext_uio_out = ((target_byte >> (7 - bits)) & 1) << 3
                elif prev_sck == 1 and sck == 0 and bits < 8:
                    # Mode 1: target samples MOSI on falling edge
                    captured = (captured << 1) | mosi
                    bits += 1
            prev_sck = sck
            prev_cs = cs_n

        self.assertEqual(bits, 8)
        self.assertEqual(captured, tx_byte)
        self.assertEqual(iss.pull_rx(0), target_byte)

    def _run_i2c_transaction(self, tx_byte: int, send_ack: bool, stretch_cycles: int):
        prog = assemble_file(FIRMWARE_DIR / "i2c_write_byte.asm")
        iss = ChronoWireISS()
        iss.load_program(
            prog.words,
            addr=0,
            sm=0,
            wrap_bot=prog.wrap_bot,
            wrap_top=prog.wrap_top,
            sideset_cnt=prog.sideset_cnt,
            jmp_base=0,
        )
        c = iss.cfg[0]
        c.od_en = True
        c.sideset_base = 0  # SCL = uio[0]
        c.sideset_cnt = 1
        c.out_base = 1  # SDA = uio[1]
        c.out_cnt_m1 = 0
        c.set_base = 1
        c.set_cnt_m1 = 0
        c.in_base = 1
        c.out_right = False
        c.in_right = False
        iss.ctx[0].out_oe = 0b11
        iss.ctx[0].out_val = 0b11
        iss.uio_pullup = 0xFF
        iss.push_tx(0, tx_byte)
        iss.sm_en = [True, False]

        seen_start = False
        seen_stop = False
        in_frame = False
        rx_bits = []
        ack_phase = False
        stretch_left = 0
        did_stretch = False
        prev_scl = 1
        prev_sda = 1

        for _ in range(300):
            # Track external target pulling SCL low for clock stretching
            if stretch_left > 0:
                stretch_left -= 1
                if stretch_left == 0:
                    iss.ext_uio_oe &= ~0x01  # release SCL

            iss.step()
            scl = (iss.uio_in >> 0) & 1
            sda = (iss.uio_in >> 1) & 1

            # START condition: SDA falls while SCL high
            if prev_scl == 1 and scl == 1 and prev_sda == 1 and sda == 0:
                seen_start = True
                in_frame = True
                ack_phase = False
                rx_bits.clear()
            # STOP condition: SDA rises while SCL high
            elif prev_scl == 1 and scl == 1 and prev_sda == 0 and sda == 1 and in_frame:
                seen_stop = True
                in_frame = False
            elif in_frame:
                # Sample SDA on SCL rising edge
                if prev_scl == 0 and scl == 1:
                    if len(rx_bits) < 8:
                        rx_bits.append(sda)
                    elif ack_phase:
                        ack_phase = True
                # Trigger clock stretch or ACK/NACK drive on SCL falling edge
                elif prev_scl == 1 and scl == 0:
                    if len(rx_bits) == 3 and not did_stretch and stretch_cycles > 0:
                        did_stretch = True
                        stretch_left = stretch_cycles
                        iss.ext_uio_oe |= 0x01
                        iss.ext_uio_out &= ~0x01  # pull SCL LOW
                    if ack_phase:
                        # End of 9th clock: release SDA so controller can drive STOP
                        iss.ext_uio_oe &= ~0x02
                        ack_phase = False
                    elif len(rx_bits) == 8:
                        ack_phase = True
                        if send_ack:
                            iss.ext_uio_oe |= 0x02
                            iss.ext_uio_out &= ~0x02  # pull SDA LOW (ACK)
                        else:
                            iss.ext_uio_oe &= ~0x02  # release SDA (NACK)

            prev_scl = scl
            prev_sda = sda

        rx_val = sum(b << (7 - i) for i, b in enumerate(rx_bits))
        return seen_start, seen_stop, rx_val, iss.pull_rx(0), did_stretch

    def test_i2c_write_ack_nack_and_clock_stretch(self) -> None:
        # ACK with 15-cycle clock stretch!
        start, stop, got, ack_byte, stretched = self._run_i2c_transaction(0xA6, send_ack=True, stretch_cycles=15)
        self.assertTrue(start)
        self.assertTrue(stop)
        self.assertTrue(stretched)
        self.assertEqual(got, 0xA6)
        self.assertEqual(ack_byte, 0x00)  # ACK

        # NACK without clock stretch
        start, stop, got, nack_byte, _ = self._run_i2c_transaction(0x52, send_ack=False, stretch_cycles=0)
        self.assertTrue(start)
        self.assertTrue(stop)
        self.assertEqual(got, 0x52)
        self.assertEqual(nack_byte, 0x01)  # NACK

    def test_ws2812b_exact_pulse_widths(self) -> None:
        prog = assemble_file(FIRMWARE_DIR / "ws2812b_tx.asm")
        iss = ChronoWireISS()
        iss.load_program(
            prog.words,
            addr=0,
            sm=0,
            wrap_bot=prog.wrap_bot,
            wrap_top=prog.wrap_top,
            sideset_cnt=prog.sideset_cnt,
            jmp_base=0,
        )
        c = iss.cfg[0]
        c.sideset_base = 0
        c.sideset_cnt = 1
        c.out_right = False
        c.clkdiv = 0  # 1 SM tick = 1 sim cycle for direct tick counting
        iss.ctx[0].out_oe = 1
        iss.ctx[0].out_val = 0

        test_byte = 0xA5  # 10100101
        iss.push_tx(0, test_byte)
        iss.sm_en = [True, False]

        trace = []
        for _ in range(160):
            iss.step()
            trace.append(iss.uio_in & 1)

        # Measure HIGH pulse widths
        high_widths = []
        low_widths = []
        i = 0
        # Skip initial idle LOW
        while i < len(trace) and trace[i] == 0:
            i += 1
        while i < len(trace) and len(high_widths) < 8:
            h = 0
            while i < len(trace) and trace[i] == 1:
                h += 1
                i += 1
            high_widths.append(h)
            l = 0
            while i < len(trace) and trace[i] == 0:
                l += 1
                i += 1
            low_widths.append(l)

        expected_bits = [(test_byte >> (7 - b)) & 1 for b in range(8)]
        self.assertEqual(high_widths, [10 if b else 5 for b in expected_bits])
        # First 7 inter-bit LOW widths must be exact (10 for '0', 5 for '1')
        self.assertEqual(low_widths[:7], [5 if b else 10 for b in expected_bits[:7]])

    def test_csr_loopback_irq_timestamp_and_snapshot(self) -> None:
        prog = assemble(
            """
            CTRL TS_RST
            NOP [4]
            CTRL TS_SNAP
            IN TS, 8
            PUSH BLOCK
            IRQ SET 2
            WAIT 1 IRQ 2 CLR
            MOV X, TS_LO
            """
        )
        iss = ChronoWireISS()
        iss.load_program(prog.words, addr=0, sm=0, wrap_bot=0, wrap_top=len(prog.words) - 1)
        iss.cfg[0].in_right = False
        iss.write_csr(CSR_GLB_LOOP_MAP, 0x21)
        self.assertEqual(iss.read_csr(CSR_GLB_LOOP_MAP), 0x21)
        iss.write_csr(CSR_SM0_BASE + OFF_CLKDIV_LO, 0)
        iss.write_csr(CSR_GLB_CTRL, 0x01 | 0x10)  # enable SM0 + loop SM0->SM1
        iss.run(15)

        ts_val = iss.pull_rx(0)
        self.assertIsNotNone(ts_val)
        self.assertGreaterEqual(ts_val, 5)
        self.assertEqual(iss.read_csr(CSR_GLB_IRQ), 0x00)  # auto-cleared by WAIT 1 IRQ 2 CLR
        self.assertEqual(iss.ctx[0].x, ts_val)

        snap = iss.snapshot()
        self.assertIn("sm", snap)
        self.assertEqual(len(snap["sm"]), 2)
        self.assertIn("crc_result", snap)


if __name__ == "__main__":
    unittest.main()
