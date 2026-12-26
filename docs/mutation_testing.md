# Planted-Bug Mutation Testing Report

ChronoWire includes a reproducible, zero-RTL-change mutation testing harness ([tools/mutate.py](../tools/mutate.py)) that injects 25 realistic single-line semantic faults across the 5 core RTL modules and runs them against the `cocotb` verification suites inside isolated temporary directories.

> **Zero working-tree mutation:** Every run copies `src/` and `test/` into a fresh `tempfile.TemporaryDirectory()` (symlinking `firmware/`, `tools/`, and `sim/`), so `src/`, `test/sim_build/`, `test/tb.fst`, and `results.xml` in the repository are never touched.

---

## 1. How to Run

```bash
source /Users/waynehsieh/oss-cad-suite/environment

# Full 25-mutant sweep against test/ (full-chip cocotb suite, 25s timeout/mutant)
python3 tools/mutate.py

# List all defined mutants without running simulations
python3 tools/mutate.py --list

# Target specific mutants
python3 tools/mutate.py --mutant FE-01,CRC-04,EXEC-02

# Run against the RTL-vs-ISS differential fuzzer (test/fuzz/)
python3 tools/mutate.py --suite fuzz --mutant EXEC-01,EXEC-02,EXEC-03

# Parallelize across workers
python3 tools/mutate.py --jobs 4
```

**Status definitions:**
- `KILLED`: At least one `cocotb` test failed (parsed from `results.xml`) or exited non-zero within the timeout.
- `TIMEOUT`: Simulation exceeded the per-mutant wall-clock timeout (25s default), typically indicating a hang in a `WAIT`/`PULL`/polling loop. Reported separately from `KILLED` so strict scores stay unambiguous.
- `SURVIVED`: All tests passed with the bug planted — a real verification gap.
- `COMPILE_ERR`: `iverilog` compilation/elaboration failed or no testcases ran.
- `SKIPPED`: Module is not compiled in the selected suite (e.g., `cw_front_end.sv` and `cw_host_spi.sv` in `--suite fuzz`).

---

## 2. Full-Chip `test/` Baseline & Measured Results

Evaluated on branch `feat/mutation-testing` (based strictly on `main` commit `64c047e`) with Icarus Verilog + `cocotb` (`timeout=25s`, `--jobs 1`):

- **Baseline sanity check:** PASS (`6.3s`, all 10 tests passed)
- **Wall time:** `256.7s` (25 mutants)
- **Breakdown:** `KILLED=11`, `TIMEOUT=5`, `SURVIVED=9`, `COMPILE_ERR=0`
- **Mutation Score (strict `KILLED / Total`):** **11 / 25 (44.0%)**
- **Detected incl. `TIMEOUT` (`(KILLED + TIMEOUT) / Total`):** **16 / 25 (64.0%)**

| ID | Module | Mutation | Status | Runtime | Killing Test(s) / Detail |
|---|---|---|---|---|---|
| `FE-01` | `cw_front_end.sv` | Invert NRZI TX encoding | `KILLED` | 13.7s | `test_usb_ls_fe_loopback` |
| `FE-02` | `cw_front_end.sv` | Invert Manchester second half-bit (H1) | `KILLED` | 9.4s | `test_eth_10baset_fe_loopback` |
| `FE-03` | `cw_front_end.sv` | Off-by-one `stuff_n` threshold in RX destuffer | `KILLED` | 6.1s | `test_usb_ls_fe_loopback` |
| `FE-04` | `cw_front_end.sv` | Force `se0_det` permanently low | **SURVIVED** | 5.9s | all 10 tests passed |
| `FE-05` | `cw_front_end.sv` | Disable NRZI/RAW `dpll_lock` assertion | **SURVIVED** | 5.9s | all 10 tests passed |
| `CRC-01` | `cw_crc_lfsr.sv` | Ignore `cfg_ref_in` (always MSB-first byte feed) | `KILLED` | 5.5s | `test_reset_and_host_spi`, `test_usb_ls_fe_loopback` |
| `CRC-02` | `cw_crc_lfsr.sv` | Drop `xorout_reg` from finalized `crc_result` | `KILLED` | 5.5s | `test_reset_and_host_spi`, `test_usb_ls_fe_loopback` |
| `CRC-03` | `cw_crc_lfsr.sv` | Ignore `fault_mask_reg` in `crc_result` | `KILLED` | 6.0s | `test_reset_and_host_spi` |
| `CRC-04` | `cw_crc_lfsr.sv` | Force `width_mask` to 32-bit all-ones | **SURVIVED** | 6.0s | all 10 tests passed |
| `CRC-05` | `cw_crc_lfsr.sv` | Let `REG_DATA_IN` preempt `sm_rst` priority | **SURVIVED** | 6.1s | all 10 tests passed |
| `FIFO-01` | `cw_fifo.sv` | Off-by-one `full` flag (assert at `DEPTH-1`) | `KILLED` | 9.4s | `test_usb_ls_fe_loopback`, `test_eth_10baset_fe_loopback` |
| `FIFO-02` | `cw_fifo.sv` | Off-by-one `empty` flag (assert when `count <= 1`) | `TIMEOUT` | 25.0s | exceeded 25s |
| `FIFO-03` | `cw_fifo.sv` | Disable synchronous soft reset (`clr`) | **SURVIVED** | 6.1s | all 10 tests passed |
| `FIFO-04` | `cw_fifo.sv` | Break `wr_ptr` wrap-around (wrap at `DEPTH-2`) | `KILLED` | 6.1s | `test_uart_rx`, `test_usb_ls_fe_loopback`, `test_eth_10baset_fe_loopback` |
| `FIFO-05` | `cw_fifo.sv` | Drop overflow guard (`do_push = push`) | **SURVIVED** | 6.0s | all 10 tests passed |
| `EXEC-01` | `cw_sm_exec.sv` | Invert `JMP_NOT_X` branch condition | **SURVIVED** | 6.0s | all 10 tests passed |
| `EXEC-02` | `cw_sm_exec.sv` | Drop side-set priority over `OUT`/`SET`/`MOV` | **SURVIVED** | 6.0s | all 10 tests passed |
| `EXEC-03` | `cw_sm_exec.sv` | Disable `OP_OUT` pre-shift autopull check | **SURVIVED** | 6.0s | all 10 tests passed |
| `EXEC-04` | `cw_sm_exec.sv` | Break `wrap_top -> wrap_bot` PC wrap-around | `TIMEOUT` | 25.0s | exceeded 25s |
| `EXEC-05` | `cw_sm_exec.sv` | Invert `WAIT` polarity comparison | `TIMEOUT` | 25.0s | exceeded 25s |
| `SPI-01` | `cw_host_spi.sv` | Drop `imem_wr` write strobe | `TIMEOUT` | 25.0s | exceeded 25s |
| `SPI-02` | `cw_host_spi.sv` | Corrupt `csr_rdata` readback mux LSB | `KILLED` | 5.3s | `test_reset_and_host_spi`, `test_concurrent_dual_sm`, `test_single_step_debug` |
| `SPI-03` | `cw_host_spi.sv` | Invert MISO output bit on falling SCK | `KILLED` | 4.8s | `test_reset_and_host_spi`, `test_spi_mode0_ctrl`, `test_i2c_write_with_clock_stretch` (+5 more) |
| `SPI-04` | `cw_host_spi.sv` | Hardcode `tx_push` SM select to SM0 | `TIMEOUT` | 25.0s | exceeded 25s |
| `SPI-05` | `cw_host_spi.sv` | Drop `CMD_CRC_WRITE` opcode from `ST_CMD` decode | `KILLED` | 5.6s | `test_reset_and_host_spi`, `test_usb_ls_fe_loopback` |

### Per-Module Summary (`test/`)

| Module | Killed | Timeout | Survived | Total |
|---|---|---|---|---|
| `cw_front_end.sv` | 3 | 0 | 2 | 5 |
| `cw_crc_lfsr.sv` | 3 | 0 | 2 | 5 |
| `cw_fifo.sv` | 2 | 1 | 2 | 5 |
| `cw_sm_exec.sv` | 0 | 2 | 3 | 5 |
| `cw_host_spi.sv` | 3 | 2 | 0 | 5 |
| **Total** | **11** | **5** | **9** | **25** |

---

## 3. Cross-Check Against Differential Fuzzer (`test/fuzz/`)

Re-running the 7 non-front-end, non-host-SPI survivors from `test/` against `python3 tools/mutate.py --suite fuzz` (baseline PASS in `1.9s`, wall time `11.8s` for 7 mutants):

| ID | Module | Mutation | Status | Runtime | Killing Test(s) |
|---|---|---|---|---|---|
| `EXEC-01` | `cw_sm_exec.sv` | Invert `JMP_NOT_X` branch condition | `KILLED` | 1.3s | `test_diff_fuzz_random` |
| `EXEC-02` | `cw_sm_exec.sv` | Drop side-set priority over `OUT`/`SET`/`MOV` | `KILLED` | 1.3s | `test_diff_fuzz_random`, `test_diff_fixed_regressions_and_known_divergences` |
| `EXEC-03` | `cw_sm_exec.sv` | Disable `OP_OUT` pre-shift autopull check | `KILLED` | 1.2s | `test_diff_fuzz_random`, `test_diff_fixed_regressions_and_known_divergences` |
| `CRC-04` | `cw_crc_lfsr.sv` | Force `width_mask` to 32-bit all-ones | **SURVIVED** | 1.9s | all 2 tests passed |
| `CRC-05` | `cw_crc_lfsr.sv` | Let `REG_DATA_IN` preempt `sm_rst` priority | **SURVIVED** | 1.9s | all 2 tests passed |
| `FIFO-03` | `cw_fifo.sv` | Disable synchronous soft reset (`clr`) | **SURVIVED** | 2.2s | all 2 tests passed |
| `FIFO-05` | `cw_fifo.sv` | Drop overflow guard (`do_push = push`) | **SURVIVED** | 2.0s | all 2 tests passed |

Combining both `cocotb` suites (`test/` + `test/fuzz/`):
- **Strict `KILLED / Total`:** **14 / 25 (56.0%)**
- **Detected incl. `TIMEOUT`:** **19 / 25 (76.0%)**
- **Remaining survivors across both suites:** **6 / 25** (`FE-04`, `FE-05`, `CRC-04`, `CRC-05`, `FIFO-03`, `FIFO-05`)

---

## 4. Surviving Mutant Analysis & Remediation Plan

| Mutant | Why It Survived | Recommended Test / Assertion |
|---|---|---|
| `FE-04` (`se0_det` forced `0`) | `test_usb_ls_fe_loopback` measures SE0 duration on the **TX output pins** (`dut.uio_out`) driven by `tx_se0_active`, never reading SM1's RX `se0_det` / `rx_eop` status event. | In `test_usb_ls_fe_loopback`, add `WAIT 1 FE SE0` (or sample `IN STATUS` with `status_sel=4` / CSR status) after the packet to verify RX detects both `SE0` and `rx_eop`. |
| `FE-05` (`dpll_lock` disabled) | `test_usb_ls_fe_loopback` verifies decoded bytes, but never reads `FE_EV_LOCK` (`status_sel=6`) or CSR DPLL status. | Assert `FE_EV_LOCK == 1` after the SYNC byte in `test_usb_ls_fe_loopback` (and inject a phase slip to check `dpll_unlock`). |
| `CRC-04` (`width_mask` always 32-bit) | For `cfg_ref_out=1`, `bitrev32(state_msb)` already keeps upper bits zero when `state_msb` is MSB-aligned; existing tests only write masked `xorout_reg` (`0x1F` for CRC-5, `0xFFFF` for CRC-16) and `fault_mask_reg=0`. | Add a sub-32-bit CRC test writing unmasked upper bits into `REG_XOROUT` and `REG_FAULT_MASK` (e.g., `0xFFFF_FFFF` with `width=5`) and asserting the result is masked to 5 bits. |
| `CRC-05` (`DATA_IN` preempts `sm_rst`) | `test/` drives `cw_crc_lfsr` exclusively from Host SPI and never triggers `CTRL CRC_RST` concurrently with a Host `REG_DATA_IN` write. | Add a directed full-chip test (or explicit formal property in `formal/crc*.sby`) asserting `sm_rst` wins when issued on the same cycle as `REG_DATA_IN`. |
| `FIFO-03` (`clr` disabled) | No test in `test/` leaves data inside TX/RX FIFOs across `CTRL[3]` (`soft_rst`) and checks that FIFO levels reset to zero. | Push bytes into an idle SM's TX FIFO, issue `CTRL[3]`, and assert `read_fifo_levels()` returns `(0, 0)`. (Also covered formally in `formal/fifo.sby`.) |
| `FIFO-05` (`do_push = push`) | All `cocotb` tests keep queued payloads `<= 4` bytes (matching `FIFO_DEPTH=4`), so `push && full` is never triggered. | Push 5–6 bytes into an idle SM's TX FIFO, verify `tx_lvl == 4`, and drain to confirm the first 4 bytes remain intact in order. (Also covered formally in `formal/fifo.sby`.) |
| `EXEC-01` (`JMP_NOT_X` inverted) | `test/` uses `JMP !Y` and `JMP X--`, never `JMP !X`. **Killed by `test/fuzz/` (`test_diff_fuzz_random`) in `1.3s`.** | Keep `test/fuzz/` in CI/regression, or add a small directed `JMP !X` check to `test_single_step_debug`. |
| `EXEC-02` (side-set priority dropped) | Although `test_ws2812b_tx` sets `set_base=9` and `sideset_base=9`, `firmware/ws2812b_tx.asm` only executes `SET X, 7` (never `SET PINS`), so side-set never collides with `OUT`/`SET`/`MOV` on the same pin in `test/`. **Killed by `test/fuzz/` in `1.3s`.** | Keep `test/fuzz/` in regression, or add a directed overlap test (`OUT PINS, 1 side 1` with `out_val=0`). |
| `EXEC-03` (`OP_OUT` autopull disabled) | All 10 `cocotb` tests configure `autopull=0` and use explicit `PULL BLOCK`. **Killed by `test/fuzz/` in `1.2s`.** | Keep `test/fuzz/` in regression, or add an `autopull=1` multi-byte streaming test in `test/`. |

---

## 5. Notes on `TIMEOUT` Mutants

All 5 `TIMEOUT` mutants (`FIFO-02`, `EXEC-04`, `EXEC-05`, `SPI-01`, `SPI-04`) cause genuine functional hangs in the full-chip suite:
- `FIFO-02` traps the last byte inside the FIFO (`empty` asserted at `count <= 1`), stalling consumers.
- `EXEC-04` disables `wrap_top -> wrap_bot`, sending SM execution off into unprogrammed IMEM.
- `EXEC-05` inverts `WAIT` polarity, stalling handshakes or skipping start conditions.
- `SPI-01` drops `imem_wr`, leaving IMEM all-zeros (`JMP 0`) so protocol tests never toggle output pins. Note that `capture_pulses()` in `test_ws2812b_tx` contains unbounded `while` loops waiting for pin edges, so any mutant that prevents `uo_out[1]` from toggling hangs until the runner timeout.
- `SPI-04` routes every Host `PUSH_TX` to SM0, starving SM1 in `test_concurrent_dual_sm`.

Adding short simulation-cycle timeouts to the `while` loops inside `test_ws2812b_tx.capture_pulses()` (and similar edge-wait loops in `test/test.py`) would convert hangs like `SPI-01` into fast, deterministic `KILLED` assertions.
