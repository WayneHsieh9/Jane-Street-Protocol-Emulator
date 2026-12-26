#!/usr/bin/env python3
"""Unit tests for the static IMEM & basic-block cycle checker in tools/asm.py.

Runnable with either:
    python3 -m unittest tests_py/test_asm_checker.py -v
    pytest tests_py/test_asm_checker.py -v
"""

from __future__ import annotations

import io
import json
import sys
import tempfile
import unittest
from contextlib import redirect_stdout
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.asm import (
    ACTIVE_IMEM_DEPTH,
    AsmProgram,
    assemble,
    assemble_file,
    check_program,
    encode_jmp,
    encode_set,
    main as asm_main,
)

FIRMWARE_DIR = ROOT / "firmware"
EXPECTED_FIRMWARE = [
    "uart_tx.asm",
    "uart_rx.asm",
    "spi_mode0_ctrl.asm",
    "spi_mode1_ctrl.asm",
    "i2c_write_byte.asm",
    "usb_ls_tx_sketch.asm",
    "eth_10baset_tx_sketch.asm",
    "ws2812b_tx.asm",
]


class TestAsmChecker(unittest.TestCase):
    """Static IMEM, jump-bound, wrap-range, and basic-block cycle checks."""

    def test_imem_overflow_and_org_bounds(self) -> None:
        # 64 words fits active 64x16 FF IMEM exactly
        prog_64 = assemble("\n".join(["NOP"] * 64))
        rep_64 = check_program(prog_64)
        self.assertEqual(rep_64["imem_used"], 64)
        self.assertEqual(rep_64["imem_depth"], ACTIVE_IMEM_DEPTH)
        self.assertEqual(rep_64["errors"], [])
        self.assertTrue(rep_64["jmp_offset_ok"])
        self.assertTrue(rep_64["wrap_ok"])

        # 65 words overflows 64x16 FF IMEM, passes 128x16 seam
        prog_65 = assemble("\n".join(["NOP"] * 65))
        rep_65 = check_program(prog_65, imem_depth=64)
        self.assertEqual(rep_65["imem_used"], 65)
        self.assertTrue(any("IMEM overflow" in e for e in rep_65["errors"]))

        rep_65_128 = check_program(prog_65, imem_depth=128)
        self.assertEqual(rep_65_128["errors"], [])

        # .org near top of active IMEM pushing end_addr past 63
        prog_org = assemble(".org 60\nNOP\nNOP\nNOP\nNOP\nNOP\n")
        rep_org = check_program(prog_org, imem_depth=64)
        self.assertEqual(rep_org["origin"], 60)
        self.assertEqual(rep_org["end_addr"], 64)
        self.assertTrue(any("IMEM overflow" in e for e in rep_org["errors"]))
        self.assertFalse(rep_org["wrap_ok"])

        rep_org_256 = check_program(prog_org, imem_depth=256)
        self.assertEqual(rep_org_256["errors"], [])
        self.assertTrue(rep_org_256["wrap_ok"])

    def test_jmp_bounds_relative_to_jmp_base(self) -> None:
        # Valid: jmp_base=32 + offset=31 = 63 < 64
        prog_ok = AsmProgram(
            words=[encode_jmp(0, 31)],
            wrap_bot=0,
            wrap_top=0,
            sideset_cnt=0,
            jmp_base=32,
            origin=0,
        )
        rep_ok = check_program(prog_ok, imem_depth=64)
        self.assertTrue(rep_ok["jmp_offset_ok"])
        self.assertEqual(rep_ok["errors"], [])
        # Targets outside [0..0] emit a warning (cross-region jump)
        self.assertTrue(any("outside program" in w for w in rep_ok["warnings"]))

        # Invalid: jmp_base=40 + offset=24 = 64 >= 64
        prog_bad = AsmProgram(
            words=[encode_jmp(1, 24)],
            wrap_bot=0,
            wrap_top=0,
            sideset_cnt=0,
            jmp_base=40,
            origin=0,
        )
        rep_bad = check_program(prog_bad, imem_depth=64)
        self.assertFalse(rep_bad["jmp_offset_ok"])
        self.assertTrue(any("targets 64" in e for e in rep_bad["errors"]))

        # Same program is valid when targeting 128-word seam
        rep_bad_128 = check_program(prog_bad, imem_depth=128)
        self.assertTrue(rep_bad_128["jmp_offset_ok"])
        self.assertEqual(rep_bad_128["errors"], [])

        # Out-of-range jmp_base itself
        prog_bad_base = AsmProgram(
            words=[encode_set(1, 0)],
            wrap_bot=0,
            wrap_top=0,
            jmp_base=64,
        )
        rep_bad_base = check_program(prog_bad_base, imem_depth=64)
        self.assertFalse(rep_bad_base["jmp_offset_ok"])
        self.assertTrue(any("jmp_base=64" in e for e in rep_bad_base["errors"]))

    def test_wrap_range_validation(self) -> None:
        # wrap_top < wrap_bot
        prog_inv = AsmProgram(
            words=[encode_set(1, 0), encode_set(2, 1), encode_set(1, 2)],
            wrap_bot=2,
            wrap_top=1,
            jmp_base=0,
        )
        rep = check_program(prog_inv, imem_depth=64)
        self.assertFalse(rep["wrap_ok"])
        self.assertTrue(any("wrap_top (1) < wrap_bot (2)" in e for e in rep["errors"]))

        # wrap_top >= imem_depth
        prog_oob = AsmProgram(
            words=[encode_set(1, 0)],
            wrap_bot=0,
            wrap_top=64,
            jmp_base=0,
        )
        rep_oob = check_program(prog_oob, imem_depth=64)
        self.assertFalse(rep_oob["wrap_ok"])
        self.assertTrue(any("wrap_top=64" in e for e in rep_oob["errors"]))

        # Negative wrap_bot
        prog_neg = AsmProgram(
            words=[encode_set(1, 0)],
            wrap_bot=-1,
            wrap_top=0,
            jmp_base=0,
        )
        rep_neg = check_program(prog_neg, imem_depth=64)
        self.assertFalse(rep_neg["wrap_ok"])
        self.assertTrue(any("wrap_bot=-1" in e for e in rep_neg["errors"]))

    def test_basic_block_cycle_counts_with_inline_delays_and_stalls(self) -> None:
        src = """
        .sideset 1
        entry:
            SET X, 7 side 0 [3]      ; 4 cycles
            MOV Y, X side 1 [2]      ; 3 cycles -> block 0: 7 cycles deterministic
        loop:
            OUT PINS, 1 side 0 [1]   ; 2 cycles
            JMP X-- loop side 1 [4]  ; 5 cycles -> block 1: 7 cycles deterministic
        waitblk:
            WAIT 0 PIN 0 side 0 [2]  ; 3+ cycles (stall)
            PULL BLOCK side 1 [1]    ; 2+ cycles (stall) -> block 2: min 5, max None
        done:
            OUT FE_TX, 8 side 0 [0]  ; 1+ cycles (stall)
            IRQ WAIT 3 side 0 [1]    ; 2+ cycles (stall) -> block 3: min 3, max None
        """
        prog = assemble(src)
        rep = check_program(prog, imem_depth=64, max_block_cycles=6)
        self.assertEqual(rep["errors"], [])
        self.assertTrue(rep["jmp_offset_ok"])
        self.assertTrue(rep["wrap_ok"])

        blocks = rep["blocks"]
        self.assertEqual(len(blocks), 4)

        b0, b1, b2, b3 = blocks
        self.assertEqual((b0["start"], b0["end"], b0["label"]), (0, 1, "entry"))
        self.assertEqual((b0["insn_count"], b0["min_cycles"], b0["max_cycles"], b0["has_stall"]), (2, 7, 7, False))
        self.assertEqual(b0["targets"], [2])

        self.assertEqual((b1["start"], b1["end"], b1["label"]), (2, 3, "loop"))
        self.assertEqual((b1["insn_count"], b1["min_cycles"], b1["max_cycles"], b1["has_stall"]), (2, 7, 7, False))
        self.assertEqual(b1["targets"], [2, 4])

        self.assertEqual((b2["start"], b2["end"], b2["label"]), (4, 5, "waitblk"))
        self.assertEqual((b2["insn_count"], b2["min_cycles"], b2["max_cycles"], b2["has_stall"]), (2, 5, None, True))
        self.assertEqual(b2["stalls"], [4, 5])

        self.assertEqual((b3["start"], b3["end"], b3["label"]), (6, 7, "done"))
        self.assertEqual((b3["insn_count"], b3["min_cycles"], b3["max_cycles"], b3["has_stall"]), (2, 3, None, True))
        self.assertEqual(b3["stalls"], [6, 7])

        # max_block_cycles=6 flags blocks 0 and 1 (7 cycles each)
        self.assertEqual(len(rep["warnings"]), 2)
        self.assertTrue(any("entry" in w for w in rep["warnings"]))
        self.assertTrue(any("loop" in w for w in rep["warnings"]))

    def test_empty_program(self) -> None:
        prog = assemble("; empty program\n")
        rep = check_program(prog, imem_depth=64)
        self.assertEqual(rep["imem_used"], 0)
        self.assertEqual(rep["errors"], [])
        self.assertEqual(rep["blocks"], [])
        self.assertTrue(rep["jmp_offset_ok"])
        self.assertTrue(rep["wrap_ok"])

    def test_all_eight_firmware_files_pass_checker(self) -> None:
        expected_words = {
            "uart_tx.asm": 8,
            "uart_rx.asm": 7,
            "spi_mode0_ctrl.asm": 6,
            "spi_mode1_ctrl.asm": 6,
            "i2c_write_byte.asm": 14,
            "usb_ls_tx_sketch.asm": 28,
            "eth_10baset_tx_sketch.asm": 40,
            "ws2812b_tx.asm": 7,
        }
        self.assertEqual(len(EXPECTED_FIRMWARE), 8)
        for fname in EXPECTED_FIRMWARE:
            path = FIRMWARE_DIR / fname
            self.assertTrue(path.exists(), f"missing {path}")
            prog = assemble_file(path)
            rep = check_program(prog, imem_depth=64)
            self.assertEqual(rep["errors"], [], f"{fname}: {rep['errors']}")
            self.assertEqual(rep["imem_used"], expected_words[fname], fname)
            self.assertLessEqual(rep["imem_used"], 64, fname)
            self.assertTrue(rep["jmp_offset_ok"], fname)
            self.assertTrue(rep["wrap_ok"], fname)
            self.assertGreater(len(rep["blocks"]), 0, fname)
            total_insns = sum(b["insn_count"] for b in rep["blocks"])
            self.assertEqual(total_insns, rep["imem_used"], fname)

        # Spot-check WS2812B deterministic bitloop timing:
        #   OUT Y,1 [3] (4) + JMP !Y do_zero [4] (5) = 9 cycles
        ws_rep = check_program(assemble_file(FIRMWARE_DIR / "ws2812b_tx.asm"))
        bitloop = next(b for b in ws_rep["blocks"] if b["label"] == "bitloop")
        self.assertEqual(bitloop["min_cycles"], 9)
        self.assertEqual(bitloop["max_cycles"], 9)
        self.assertFalse(bitloop["has_stall"])

    def test_cli_check_and_backward_compat(self) -> None:
        # Multi-file --check
        buf = io.StringIO()
        paths = [str(FIRMWARE_DIR / f) for f in EXPECTED_FIRMWARE]
        with redirect_stdout(buf):
            rc = asm_main(["--check", *paths])
        self.assertEqual(rc, 0)
        self.assertEqual(buf.getvalue().count("[PASS]"), 8)

        # JSON --check output
        buf_json = io.StringIO()
        with redirect_stdout(buf_json):
            rc = asm_main(["--check", "--format", "json", str(FIRMWARE_DIR / "uart_tx.asm")])
        self.assertEqual(rc, 0)
        data = json.loads(buf_json.getvalue())
        self.assertEqual(data["imem_used"], 8)
        self.assertEqual(data["imem_depth"], 256)
        self.assertTrue(data["jmp_offset_ok"])
        self.assertTrue(data["wrap_ok"])

        # CLI returns exit code 1 on IMEM overflow
        with tempfile.TemporaryDirectory() as td:
            big = Path(td) / "big.asm"
            big.write_text("\n".join(["NOP"] * 65) + "\n", encoding="utf-8")
            buf_fail = io.StringIO()
            with redirect_stdout(buf_fail):
                rc = asm_main(["--check", "--imem-depth", "64", str(big)])
            self.assertEqual(rc, 1)
            self.assertIn("[FAIL]", buf_fail.getvalue())

            # Passes with --imem-depth 128
            buf_ok = io.StringIO()
            with redirect_stdout(buf_ok):
                rc = asm_main(["--check", "--imem-depth", "128", str(big)])
            self.assertEqual(rc, 0)
            self.assertIn("[PASS]", buf_ok.getvalue())

        # Existing CLI invocation remains backward-compatible
        buf_hex = io.StringIO()
        with redirect_stdout(buf_hex):
            rc = asm_main([str(FIRMWARE_DIR / "uart_tx.asm"), "--format", "hex"])
        self.assertEqual(rc, 0)
        self.assertEqual(len(buf_hex.getvalue().strip().splitlines()), 8)

        buf_py = io.StringIO()
        with redirect_stdout(buf_py):
            rc = asm_main([str(FIRMWARE_DIR / "uart_tx.asm"), "--format", "py"])
        self.assertEqual(rc, 0)
        self.assertIn("WORDS =", buf_py.getvalue())


if __name__ == "__main__":
    unittest.main()
