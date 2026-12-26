#!/usr/bin/env python3
# SPDX-FileCopyrightText: © 2026 Wayne Hsieh
# SPDX-License-Identifier: Apache-2.0
"""Reproducible, zero-RTL-change planted-bug mutation testing harness for ChronoWire.

Copies src/ and test/ into isolated temporary directories so the repository
working tree (including src/, test/sim_build, test/tb.fst, and results.xml)
is never modified.
"""

from __future__ import annotations

import argparse
import concurrent.futures
import dataclasses
import os
import shutil
import signal
import subprocess
import sys
import tempfile
import time
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Iterable

REPO_ROOT = Path(__file__).resolve().parent.parent
SRC_DIR = REPO_ROOT / "src"
TEST_DIR = REPO_ROOT / "test"

# Modules compiled by each supported cocotb suite.
SUITE_SOURCES: dict[str, set[str]] = {
    "test": {
        "cw_pkg.sv",
        "cw_imem.sv",
        "cw_fifo.sv",
        "cw_host_spi.sv",
        "cw_front_end.sv",
        "cw_crc_lfsr.sv",
        "cw_sm_exec.sv",
        "cw_sm_barrel.sv",
        "tt_um_wayne_protocol_emulator.sv",
    },
    "fuzz": {
        "cw_pkg.sv",
        "cw_imem.sv",
        "cw_fifo.sv",
        "cw_crc_lfsr.sv",
        "cw_sm_exec.sv",
        "cw_sm_barrel.sv",
    },
}


@dataclasses.dataclass(frozen=True)
class Mutant:
    id: str
    module: str
    description: str
    target: str
    replacement: str


@dataclasses.dataclass(frozen=True)
class MutantResult:
    mutant: Mutant
    status: str  # KILLED | SURVIVED | TIMEOUT | COMPILE_ERR | SKIPPED
    runtime_s: float
    detail: str = ""


MUTANTS: tuple[Mutant, ...] = (
    # --- cw_front_end.sv (5) ---
    Mutant(
        id="FE-01",
        module="cw_front_end.sv",
        description="Invert NRZI TX encoding",
        target="cw_pkg::CODEC_NRZI:  codec_tx_next_line = b ? nrzi_prev : ~nrzi_prev;",
        replacement="cw_pkg::CODEC_NRZI:  codec_tx_next_line = b ? ~nrzi_prev : nrzi_prev;",
    ),
    Mutant(
        id="FE-02",
        module="cw_front_end.sv",
        description="Invert Manchester second half-bit (H1)",
        target="            tx_out_reg <= tx_cur_bit;",
        replacement="            tx_out_reg <= ~tx_cur_bit;",
    ),
    Mutant(
        id="FE-03",
        module="cw_front_end.sv",
        description="Off-by-one stuff_n threshold in RX destuffer",
        target="if ((stuff_n != 3'd0) && (rx_stuff_cnt == stuff_n)) begin",
        replacement="if ((stuff_n != 3'd0) && (rx_stuff_cnt == (stuff_n - 3'd1))) begin",
    ),
    Mutant(
        id="FE-04",
        module="cw_front_end.sv",
        description="Force se0_det permanently low",
        target="assign se0_det    = diff_en & (~rx_dp_q) & (~rx_dm_q);",
        replacement="assign se0_det    = 1'b0;",
    ),
    Mutant(
        id="FE-05",
        module="cw_front_end.sv",
        description="Disable NRZI/RAW dpll_lock assertion",
        target=(
            "              if ((rx_phase <= qtr_period_17) || (rx_phase >= three_qtr_17)) begin\n"
            "                if (rx_good_cnt != 2'd3) begin\n"
            "                  rx_good_cnt <= rx_good_cnt + 2'd1;\n"
            "                end\n"
            "                if (rx_good_cnt >= 2'd1) begin\n"
            "                  dpll_lock <= 1'b1;\n"
            "                end"
        ),
        replacement=(
            "              if ((rx_phase <= qtr_period_17) || (rx_phase >= three_qtr_17)) begin\n"
            "                if (rx_good_cnt != 2'd3) begin\n"
            "                  rx_good_cnt <= rx_good_cnt + 2'd1;\n"
            "                end\n"
            "                if (rx_good_cnt >= 2'd1) begin\n"
            "                  dpll_lock <= 1'b0;\n"
            "                end"
        ),
    ),
    # --- cw_crc_lfsr.sv (5) ---
    Mutant(
        id="CRC-01",
        module="cw_crc_lfsr.sv",
        description="Ignore cfg_ref_in (always MSB-first byte feed)",
        target="        cfg_ref_in ? din_byte[k] : din_byte[7 - k],",
        replacement="        din_byte[7 - k],",
    ),
    Mutant(
        id="CRC-02",
        module="cw_crc_lfsr.sv",
        description="Drop xorout_reg from finalized crc_result",
        target="    crc_result    = (state_out_pre ^ xorout_reg ^ fault_mask_reg) & width_mask;",
        replacement="    crc_result    = (state_out_pre ^ fault_mask_reg) & width_mask;",
    ),
    Mutant(
        id="CRC-03",
        module="cw_crc_lfsr.sv",
        description="Ignore fault_mask_reg in crc_result",
        target="    crc_result    = (state_out_pre ^ xorout_reg ^ fault_mask_reg) & width_mask;",
        replacement="    crc_result    = (state_out_pre ^ xorout_reg) & width_mask;",
    ),
    Mutant(
        id="CRC-04",
        module="cw_crc_lfsr.sv",
        description="Force width_mask to 32-bit all-ones",
        target="width_mask = (width_eff == 6'd32) ? 32'hFFFF_FFFF : ((32'h0000_0001 << width_eff[4:0]) - 32'd1);",
        replacement="width_mask = 32'hFFFF_FFFF;",
    ),
    Mutant(
        id="CRC-05",
        module="cw_crc_lfsr.sv",
        description="Let REG_DATA_IN preempt sm_rst priority",
        target="      if (sm_rst) begin",
        replacement="      if (sm_rst && !(reg_wr && (reg_addr == REG_DATA_IN))) begin",
    ),
    # --- cw_fifo.sv (5) ---
    Mutant(
        id="FIFO-01",
        module="cw_fifo.sv",
        description="Off-by-one full flag (assert at DEPTH-1)",
        target="assign full    = (cnt_q == CNT_W'(DEPTH));",
        replacement="assign full    = (cnt_q == CNT_W'(DEPTH - 1));",
    ),
    Mutant(
        id="FIFO-02",
        module="cw_fifo.sv",
        description="Off-by-one empty flag (assert when count <= 1)",
        target="assign empty   = (cnt_q == '0);",
        replacement="assign empty   = (cnt_q <= CNT_W'(1));",
    ),
    Mutant(
        id="FIFO-03",
        module="cw_fifo.sv",
        description="Disable synchronous soft reset (clr)",
        target="    end else if (clr) begin",
        replacement="    end else if (1'b0) begin",
    ),
    Mutant(
        id="FIFO-04",
        module="cw_fifo.sv",
        description="Break wr_ptr wrap-around (wrap at DEPTH-2)",
        target="        if (wr_ptr == PTR_W'(DEPTH - 1)) begin",
        replacement="        if (wr_ptr == PTR_W'(DEPTH - 2)) begin",
    ),
    Mutant(
        id="FIFO-05",
        module="cw_fifo.sv",
        description="Drop overflow guard (do_push = push)",
        target="  assign do_push = push && !full;",
        replacement="  assign do_push = push;",
    ),
    # --- cw_sm_exec.sv (5) ---
    Mutant(
        id="EXEC-01",
        module="cw_sm_exec.sv",
        description="Invert JMP_NOT_X branch condition",
        target="cw_pkg::JMP_NOT_X:  jmp_take = (ctx_q.x == 16'd0);",
        replacement="cw_pkg::JMP_NOT_X:  jmp_take = (ctx_q.x != 16'd0);",
    ),
    Mutant(
        id="EXEC-02",
        module="cw_sm_exec.sv",
        description="Drop side-set priority over OUT/SET/MOV",
        target="          if (ss_mask[k]) begin",
        replacement="          if (ss_mask[k] && !pin_out_we[cfg_sideset_base + 4'(k)]) begin",
    ),
    Mutant(
        id="EXEC-03",
        module="cw_sm_exec.sv",
        description="Disable OP_OUT pre-shift autopull check",
        target="              if (cfg_autopull && (ctx_q.osr_cnt == 5'd0)) begin",
        replacement="              if (1'b0) begin",
    ),
    Mutant(
        id="EXEC-04",
        module="cw_sm_exec.sv",
        description="Break wrap_top -> wrap_bot PC wrap-around",
        target="    if (ctx_q.pc == cfg_wrap_top) begin",
        replacement="    if (1'b0) begin",
    ),
    Mutant(
        id="EXEC-05",
        module="cw_sm_exec.sv",
        description="Invert WAIT polarity comparison",
        target="            if (wait_val == operands[7]) begin",
        replacement="            if (wait_val != operands[7]) begin",
    ),
    # --- cw_host_spi.sv (5) ---
    Mutant(
        id="SPI-01",
        module="cw_host_spi.sv",
        description="Drop imem_wr write strobe",
        target="                      imem_wr    <= 1'b1;",
        replacement="                      imem_wr    <= 1'b0;",
    ),
    Mutant(
        id="SPI-02",
        module="cw_host_spi.sv",
        description="Corrupt csr_rdata readback mux LSB",
        target="        RD_CSR:     rd_byte_comb = csr_rdata;",
        replacement="        RD_CSR:     rd_byte_comb = csr_rdata ^ 8'h01;",
    ),
    Mutant(
        id="SPI-03",
        module="cw_host_spi.sv",
        description="Invert MISO output bit on falling SCK",
        target="            miso_q      <= shift_out_q[7];",
        replacement="            miso_q      <= ~shift_out_q[7];",
    ),
    Mutant(
        id="SPI-04",
        module="cw_host_spi.sv",
        description="Hardcode tx_push SM select to SM0",
        target="                    tx_sm    <= sm_sel_q;",
        replacement="                    tx_sm    <= 1'b0;",
    ),
    Mutant(
        id="SPI-05",
        module="cw_host_spi.sv",
        description="Drop CMD_CRC_WRITE opcode from ST_CMD decode",
        target="                  cw_pkg::CMD_CRC_WRITE,",
        replacement="                  8'hFE,",
    ),
)


def _ignore_test_artifacts(_dirpath: str, names: list[str]) -> set[str]:
    ignored: set[str] = set()
    for name in names:
        if name in {"sim_build", "__pycache__", "results.xml"} or name.endswith(".fst") or name.endswith(".vcd"):
            ignored.add(name)
    return ignored


def _prepare_sandbox(tmp_root: Path, mutant: Mutant | None) -> Path:
    """Populate an isolated temporary repo mirror containing copied src/ and test/."""
    dst_src = tmp_root / "src"
    dst_test = tmp_root / "test"
    shutil.copytree(SRC_DIR, dst_src)
    shutil.copytree(TEST_DIR, dst_test, ignore=_ignore_test_artifacts)

    for link_name in ("firmware", "tools", "sim"):
        src_path = REPO_ROOT / link_name
        if src_path.exists():
            os.symlink(src_path, tmp_root / link_name)

    if mutant is not None:
        fpath = dst_src / mutant.module
        content = fpath.read_text(encoding="utf-8")
        count = content.count(mutant.target)
        if count != 1:
            raise ValueError(
                f"Mutant {mutant.id} ({mutant.module}): expected exactly 1 match for target, found {count}"
            )
        fpath.write_text(content.replace(mutant.target, mutant.replacement, 1), encoding="utf-8")

    return tmp_root


def _parse_results_xml(results_file: Path) -> tuple[int, list[str]]:
    """Return (total_tests, failed_test_names) from cocotb JUnit XML."""
    tree = ET.parse(results_file)
    root = tree.getroot()
    total = 0
    failed: list[str] = []
    for tc in root.iter("testcase"):
        total += 1
        if tc.find("failure") is not None or tc.find("error") is not None:
            classname = tc.attrib.get("classname", "")
            name = tc.attrib.get("name", "unknown")
            failed.append(f"{classname}.{name}" if classname else name)
    return total, failed


def _run_suite(suite: str, mutant: Mutant | None, timeout_s: float) -> tuple[str, float, str]:
    """Run baseline (mutant=None) or a single mutant in a fresh TemporaryDirectory."""
    label = mutant.id if mutant is not None else "BASELINE"
    start = time.monotonic()

    with tempfile.TemporaryDirectory(prefix=f"cw_mut_{label}_") as tmp_name:
        tmp_root = Path(tmp_name)
        _prepare_sandbox(tmp_root, mutant)

        suite_dir = tmp_root / "test" if suite == "test" else tmp_root / "test" / "fuzz"
        sim_build = tmp_root / "sim_build"
        results_file = tmp_root / "results.xml"

        env = os.environ.copy()
        existing_py = env.get("PYTHONPATH", "")
        env["PYTHONPATH"] = f"{REPO_ROOT}:{existing_py}" if existing_py else str(REPO_ROOT)

        cmd = [
            "make",
            f"SRC_DIR={tmp_root / 'src'}",
            f"SIM_BUILD={sim_build}",
            f"COCOTB_RESULTS_FILE={results_file}",
        ]

        proc = subprocess.Popen(
            cmd,
            cwd=suite_dir,
            env=env,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            start_new_session=True,
        )
        try:
            output, _ = proc.communicate(timeout=timeout_s)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(proc.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            proc.communicate()
            elapsed = time.monotonic() - start
            return "TIMEOUT", elapsed, f"exceeded {timeout_s:.0f}s"

        elapsed = time.monotonic() - start

        # If results.xml was never produced, compilation/elaboration failed.
        if not results_file.exists():
            detail = "no results.xml produced"
            if output:
                for line in output.splitlines():
                    lower = line.lower()
                    if "error" in lower or "syntax error" in lower or "unable to" in lower:
                        detail = line.strip()[:90]
                        break
            return "COMPILE_ERR", elapsed, detail

        try:
            total, failed = _parse_results_xml(results_file)
        except ET.ParseError as exc:
            return "COMPILE_ERR", elapsed, f"invalid results.xml: {exc}"

        if failed:
            shown = ", ".join(name.split(".")[-1] for name in failed[:3])
            if len(failed) > 3:
                shown += f" (+{len(failed) - 3} more)"
            return "KILLED", elapsed, shown

        if proc.returncode != 0:
            return "KILLED", elapsed, f"nonzero exit ({proc.returncode})"

        if total == 0:
            return "COMPILE_ERR", elapsed, "0 testcases executed"

        return "SURVIVED", elapsed, f"all {total} tests passed"


def _validate_all_mutants(mutants: Iterable[Mutant]) -> None:
    cache: dict[str, str] = {}
    errors: list[str] = []
    for m in mutants:
        if m.module not in cache:
            path = SRC_DIR / m.module
            if not path.exists():
                errors.append(f"{m.id}: missing module {path}")
                continue
            cache[m.module] = path.read_text(encoding="utf-8")
        count = cache[m.module].count(m.target)
        if count != 1:
            errors.append(f"{m.id} ({m.module}): target matched {count} times (expected 1)")
    if errors:
        for err in errors:
            print(f"ERROR: {err}", file=sys.stderr)
        sys.exit(2)


def _select_mutants(selected_args: list[str] | None) -> list[Mutant]:
    if not selected_args:
        return list(MUTANTS)
    wanted: list[str] = []
    for arg in selected_args:
        wanted.extend(part.strip().upper() for part in arg.split(",") if part.strip())
    by_id = {m.id.upper(): m for m in MUTANTS}
    unknown = [wid for wid in wanted if wid not in by_id]
    if unknown:
        print(f"ERROR: unknown mutant ID(s): {', '.join(unknown)}", file=sys.stderr)
        sys.exit(2)
    return [by_id[wid] for wid in wanted]


def _print_table(results: list[MutantResult]) -> None:
    id_w = max(2, max((len(r.mutant.id) for r in results), default=2))
    mod_w = max(6, max((len(r.mutant.module) for r in results), default=6))
    desc_w = max(8, max((len(r.mutant.description) for r in results), default=8))
    stat_w = max(6, max((len(r.status) for r in results), default=6))

    header = f"{'ID':<{id_w}} | {'Module':<{mod_w}} | {'Mutation':<{desc_w}} | {'Status':<{stat_w}} | Runtime"
    sep = f"{'-' * id_w}-+-{'-' * mod_w}-+-{'-' * desc_w}-+-{'-' * stat_w}-+--------"
    print(header)
    print(sep)
    for r in results:
        rt = "-" if r.status == "SKIPPED" else f"{r.runtime_s:5.1f}s"
        print(
            f"{r.mutant.id:<{id_w}} | {r.mutant.module:<{mod_w}} | "
            f"{r.mutant.description:<{desc_w}} | {r.status:<{stat_w}} | {rt}"
        )


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Run planted-bug mutation testing against ChronoWire RTL in isolated temp dirs."
    )
    parser.add_argument(
        "--suite",
        choices=("test", "fuzz"),
        default="test",
        help="cocotb test suite to run (default: test)",
    )
    parser.add_argument(
        "--mutant",
        action="append",
        help="Run only specified mutant ID(s) (repeatable or comma-separated, e.g. --mutant FE-01,CRC-02)",
    )
    parser.add_argument(
        "--timeout",
        type=float,
        default=25.0,
        help="Per-mutant wall-clock timeout in seconds (default: 25)",
    )
    parser.add_argument(
        "--jobs",
        type=int,
        default=1,
        help="Parallel worker count (default: 1)",
    )
    parser.add_argument(
        "--skip-baseline",
        action="store_true",
        help="Skip unmutated baseline sanity check",
    )
    parser.add_argument(
        "--list",
        action="store_true",
        help="List all defined mutants and exit",
    )
    args = parser.parse_args()

    _validate_all_mutants(MUTANTS)

    if args.list:
        for m in MUTANTS:
            print(f"{m.id:<7}  {m.module:<16}  {m.description}")
        print(f"\nTotal mutants: {len(MUTANTS)}")
        return 0

    selected = _select_mutants(args.mutant)
    suite_sources = SUITE_SOURCES[args.suite]

    if not args.skip_baseline:
        print(f"Running unmutated baseline sanity check (suite={args.suite}, timeout={args.timeout:.0f}s)...")
        b_status, b_time, b_detail = _run_suite(args.suite, None, timeout_s=max(args.timeout, 60.0))
        if b_status != "SURVIVED":
            print(f"ERROR: baseline failed ({b_status}, {b_time:.1f}s): {b_detail}", file=sys.stderr)
            return 1
        print(f"Baseline PASS ({b_time:.1f}s: {b_detail})\n")

    to_run: list[Mutant] = []
    skipped_map: dict[str, MutantResult] = {}
    for m in selected:
        if m.module not in suite_sources:
            skipped_map[m.id] = MutantResult(
                mutant=m,
                status="SKIPPED",
                runtime_s=0.0,
                detail=f"not compiled in suite '{args.suite}'",
            )
        else:
            to_run.append(m)

    run_map: dict[str, MutantResult] = {}
    suite_start = time.monotonic()

    if args.jobs <= 1:
        for idx, m in enumerate(to_run, start=1):
            print(f"[{idx:2d}/{len(to_run)}] {m.id} ({m.module}): {m.description} ...", flush=True)
            status, elapsed, detail = _run_suite(args.suite, m, timeout_s=args.timeout)
            run_map[m.id] = MutantResult(mutant=m, status=status, runtime_s=elapsed, detail=detail)
            extra = f" ({detail})" if detail else ""
            print(f"        -> {status} in {elapsed:.1f}s{extra}", flush=True)
    else:
        print(f"Running {len(to_run)} mutants with {args.jobs} parallel workers...\n", flush=True)
        with concurrent.futures.ThreadPoolExecutor(max_workers=args.jobs) as pool:
            futs = {
                pool.submit(_run_suite, args.suite, m, args.timeout): m
                for m in to_run
            }
            done_cnt = 0
            for fut in concurrent.futures.as_completed(futs):
                m = futs[fut]
                done_cnt += 1
                status, elapsed, detail = fut.result()
                run_map[m.id] = MutantResult(mutant=m, status=status, runtime_s=elapsed, detail=detail)
                extra = f" ({detail})" if detail else ""
                print(f"[{done_cnt:2d}/{len(to_run)}] {m.id} -> {status} in {elapsed:.1f}s{extra}", flush=True)

    total_wall = time.monotonic() - suite_start
    ordered = [run_map[m.id] if m.id in run_map else skipped_map[m.id] for m in selected]

    print()
    _print_table(ordered)

    killed = sum(1 for r in ordered if r.status == "KILLED")
    timeout = sum(1 for r in ordered if r.status == "TIMEOUT")
    survived = sum(1 for r in ordered if r.status == "SURVIVED")
    compile_err = sum(1 for r in ordered if r.status == "COMPILE_ERR")
    skipped = sum(1 for r in ordered if r.status == "SKIPPED")
    total_eval = killed + timeout + survived + compile_err

    strict_pct = (100.0 * killed / total_eval) if total_eval else 0.0
    caught_pct = (100.0 * (killed + timeout) / total_eval) if total_eval else 0.0

    print(
        f"\nSuite: {args.suite} | Wall time: {total_wall:.1f}s | "
        f"Evaluable: {total_eval} | Skipped: {skipped}"
    )
    print(
        f"Breakdown: KILLED={killed}, TIMEOUT={timeout}, "
        f"SURVIVED={survived}, COMPILE_ERR={compile_err}"
    )
    print(f"Mutation Score (strict KILLED / Total): {killed} / {total_eval} ({strict_pct:.1f}%)")
    if timeout > 0:
        print(f"Detected incl. TIMEOUT ((KILLED+TIMEOUT) / Total): {killed + timeout} / {total_eval} ({caught_pct:.1f}%)")

    if survived > 0:
        print("\nSURVIVED mutants (verification gaps):")
        for r in ordered:
            if r.status == "SURVIVED":
                print(f"  - {r.mutant.id} ({r.mutant.module}): {r.mutant.description}")

    if timeout > 0:
        print("\nTIMEOUT mutants:")
        for r in ordered:
            if r.status == "TIMEOUT":
                print(f"  - {r.mutant.id} ({r.mutant.module}): {r.mutant.description} [{r.detail}]")

    if compile_err > 0:
        print("\nCOMPILE_ERR mutants:")
        for r in ordered:
            if r.status == "COMPILE_ERR":
                print(f"  - {r.mutant.id} ({r.mutant.module}): {r.mutant.description} [{r.detail}]")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
