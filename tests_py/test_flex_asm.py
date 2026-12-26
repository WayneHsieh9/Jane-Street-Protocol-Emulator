"""Assembly, 64-word IMEM fit, and golden CRC checks for flex protocol sprint."""

from __future__ import annotations

import unittest
from pathlib import Path

from tools.asm import assemble, disasm

REPO_DIR = Path(__file__).resolve().parent.parent
FW_DIR = REPO_DIR / "firmware"

NEW_FIRMWARE = [
    "onewire_tx.asm",
    "ps2_rx.asm",
    "jtag_shift.asm",
    "swd_write.asm",
    "dmx512_tx.asm",
    "nec_ir_tx.asm",
    "i2s_tx.asm",
    "hdlc_tx.asm",
    "dshot_tx.asm",
    "can_crc15_demo.asm",
    "fault_fuzz_ts.asm",
]


def crc_msb(data: bytes, width: int, poly: int, init: int = 0, xorout: int = 0) -> int:
    top = 1 << (width - 1)
    mask = (1 << width) - 1
    crc = init
    for b in data:
        crc ^= b << (width - 8)
        for _ in range(8):
            if crc & top:
                crc = ((crc << 1) ^ poly) & mask
            else:
                crc = (crc << 1) & mask
    return (crc ^ xorout) & mask


def crc_ref(data: bytes, width: int, poly: int, init: int, xorout: int) -> int:
    def bitrev(v: int, w: int) -> int:
        r = 0
        for _ in range(w):
            r = (r << 1) | (v & 1)
            v >>= 1
        return r

    top = 1 << (width - 1)
    mask = (1 << width) - 1
    crc = init
    for b in data:
        rb = bitrev(b, 8)
        crc ^= rb << (width - 8) if width >= 8 else rb >> (8 - width)
        for _ in range(8):
            if crc & top:
                crc = ((crc << 1) ^ poly) & mask
            else:
                crc = (crc << 1) & mask
    return (bitrev(crc, width) ^ xorout) & mask


class TestFlexFirmware(unittest.TestCase):
    def test_all_new_firmware_present_and_fit_64_words(self) -> None:
        for name in NEW_FIRMWARE:
            with self.subTest(firmware=name):
                path = FW_DIR / name
                self.assertTrue(path.is_file(), f"Missing {path}")
                text = path.read_text()
                prog = assemble(text)
                self.assertGreater(len(prog.words), 0)
                self.assertLessEqual(
                    len(prog.words),
                    64,
                    f"{name} uses {len(prog.words)} words, exceeds active 64-word IMEM",
                )
                # Ensure 40 MHz & 60 MHz timing docs are present
                self.assertIn("60 MHz", text)
                self.assertIn("40 MHz", text)

    def test_disasm_roundtrip_all_new_firmware(self) -> None:
        for name in NEW_FIRMWARE:
            with self.subTest(firmware=name):
                prog = assemble((FW_DIR / name).read_text())
                dis = [disasm(w, sideset_cnt=prog.sideset_cnt) for w in prog.words]
                re_prog = assemble(f".sideset {prog.sideset_cnt}\n" + "\n".join(dis))
                self.assertEqual(re_prog.words, prog.words)

    def test_can_and_hdlc_honest_caveat_documented(self) -> None:
        can_text = (FW_DIR / "can_crc15_demo.asm").read_text()
        self.assertIn("BOTH_POL", can_text)
        self.assertIn("stuff_pol", can_text)
        self.assertIn("0x4599", can_text)

        hdlc_text = (FW_DIR / "hdlc_tx.asm").read_text()
        self.assertIn("0x7E", hdlc_text)
        self.assertIn("stuff_n=5", hdlc_text)

    def test_golden_crc_vectors(self) -> None:
        # CRC-15/CAN check("123456789") = 0x059E
        self.assertEqual(crc_msb(b"123456789", 15, 0x4599, 0x0000, 0x0000), 0x059E)
        # CRC-16/X.25 (HDLC FCS) check("123456789") = 0x906E
        self.assertEqual(crc_ref(b"123456789", 16, 0x1021, 0xFFFF, 0xFFFF), 0x906E)
        # CRC-8/SMBUS check("123456789") = 0xF4
        self.assertEqual(crc_msb(b"123456789", 8, 0x07, 0x00, 0x00), 0xF4)

    def test_fault_fuzz_ts_dual_sm_layout(self) -> None:
        prog = assemble((FW_DIR / "fault_fuzz_ts.asm").read_text())
        self.assertLessEqual(len(prog.words), 64)
        self.assertLess(prog.wrap_top, 32, "SM0 must fit cleanly below SM1 @ IMEM[32]")
        self.assertIn("sniffer_loop", prog.labels)
        self.assertEqual(prog.labels["sniffer_loop"], 35)


if __name__ == "__main__":
    unittest.main()
