# Verification Methodology & Results

ChronoWire combines **golden-model testing**, **static firmware checking**, **full-chip `cocotb` protocol BFMs + GLS**, **constrained-random differential fuzzing**, **formal verification (`SymbiYosys`)**, **strict multi-tool linting**, and **real-silicon debug hooks**.

---

## 0. Sign-Off Summary (`main` @ `64c047e`)

| Metric | Result | Notes |
|---|---|---|
| **STA Clock Target** | **40 MHz** (`CLOCK_PERIOD = 25.0 ns`) | Slow-corner closure in [src/config.json](../src/config.json) |
| **Post-PnR Fmax (Worst / Typ / Fast)** | **`44.35 / 70.22 / 106.73 MHz`** | **60 MHz** RP2350 demo board operates on typical silicon (~10 MHz margin); drop to 40 MHz on a slow-corner die |
| **Physical Verification** | **0 DRC / 0 LVS / 0 hold** | Clean Tiny Tapeout precheck |
| **Gate-Level Sim (`GATES=yes`)** | **10/10 PASS** | Post-PnR `ihp-sg13cmos5l` netlist matches RTL |
| **Differential Fuzzing (RTL vs ISS)** | **20,000 checks, 0 mismatches** | Caught & fixed **7 real ISS bugs** (`032c271`); 3 execution divergences characterized (+ 1 pin-latch comparison rule) |
| **SymbiYosys Formal** | **18/18 tasks PASS** | 9 `.sby` specs (see §1.D) |
| **Python Unit Tests** | **47/47 PASS** | `test_asm_iss.py` (26) + `test_rp2350_loader.py` (14) + `test_asm_checker.py` (7) |
| **Static Firmware Check (`--check`)** | **8/8 PASS** | All `firmware/*.asm` fit active `64×16` FF IMEM (`6..40` words) |

---

## 1. Test Layers

### A. Python Assembler, Golden ISS, RP2350 Loader & Static Checker (`tests_py/`)
- **`tests_py/test_asm_iss.py`:** **26/26 PASS** — exact binary encodings and `asm → disasm → asm` round-trips across all 8 opcodes, sub-fields, `sideset_cnt` 0..3, delay bit budgets, directives, and all 8 firmware files; golden vectors for **CRC-5/USB (`0x19`)**, **CRC-16/USB (`0xB4C8`)**, **CRC-15/CAN (`0x059E`)**, and **CRC-32/IEEE (`0xCBF43926`)**, plus `fault_mask` and autonomous LFSR mode; bit-stuffer round-trips (`N=5`, `N=6`), NRZI/Manchester codecs, and ISS execution of UART TX/RX, SPI Mode 0/1, I2C (ACK/NACK + clock stretch), and WS2812B.
- **`tests_py/test_rp2350_loader.py`:** **14/14 PASS** — verifies `tools/rp2350_loader.py` SPI Mode 0 framing against `host_spi_bfm` / RTL constants (`CMD_WRITE_IMEM`..`CMD_CTRL`, `CSR 0x09` `GLB_SLOT_WHEEL`, MSB-first CRC R/W, `load_sm_config`, HW/soft reset, `imem_depth=64` validation errors, assembler parity, and smoke demos).
- **`tests_py/test_asm_checker.py`:** **7/7 PASS** — verifies `tools/asm.py`'s `check_program(..., imem_depth=64, max_block_cycles=None)` and `--check` CLI on IMEM overflow (including `.org`), valid/invalid `JMP` bounds relative to `jmp_base`, `wrap_top < wrap_bot` / out-of-bounds wraps, deterministic vs stalling basic-block cycle counts with inline `[delay]`, and all 8 `firmware/*.asm` files.

### B. Full-Chip `cocotb` 2.x Suite (`test/test.py` + `test/bfms/`)
- **Result:** **10/10 PASS** in RTL (Icarus Verilog 14.0, ~4.1s wall-clock) and **10/10 PASS** in post-PnR **GLS** (`GATES=yes`), also run in GitHub Actions on every push:
  1. `test_reset_and_host_spi` — Hi-Z reset (`uio_oe == 0`, `uo_out == 0`), IMEM burst R/W, CSR R/W, CRC-32/IEEE, `fault_mask`, CRC-5/USB over Host SPI.
  2. `test_uart_tx` — assembled `uart_tx.asm` @ 500 kbps via `UartBFM`.
  3. `test_uart_rx` — assembled `uart_rx.asm` @ 500 kbps via `UartBFM`.
  4. `test_spi_mode0_ctrl` — full-duplex exchange with **10 ns pad round-trip delay** modeled in `SpiTargetBFM`.
  5. `test_i2c_write_with_clock_stretch` — open-drain `I2cTargetBFM` verifying ACK/NACK, **2 clock-stretch events**, and **0 push-pull violations**.
  6. `test_concurrent_dual_sm` — SM0 UART TX (`IMEM[0..]`) + SM1 SPI Mode 0 (`IMEM[32..]`) simultaneously with zero cross-talk.
  7. `test_single_step_debug` — `CTRL[2]` single-step bypasses `clkdiv=100` and steps `PC 0→1→2→3→0`.
  8. `test_ws2812b_tx` — exact 60 MHz asymmetric pulse widths (`25`/`50` clk cycles).
  9. `test_usb_ls_fe_loopback` — **1.5 Mbps Low-Speed USB** (`NRZI` + `N=6` stuffing + differential D+/D− + `SE0=80 cyc` EOP + micro-DPLL + `CRC-16/USB`), `max_run=280 cyc` (exact 7-bit stuffed limit).
  10. `test_eth_10baset_fe_loopback` — **10 Mbps 10BASE-T** (IEEE 802.3 Manchester + diff TD+/TD− + micro-DPLL, `GLB_SLOT_WHEEL=0x88` 75/25 TDM): `['0x55', '0xd5', '0xa3']`, exact `{3, 6}` cycle half-bit transitions.

### C. RTL-vs-ISS Differential Fuzzer (`test/fuzz/test_diff_fuzz.py`)
- Instantiates the real RTL stack (`cw_imem` + 4× `cw_fifo` + `cw_sm_barrel`[`cw_sm_exec`] + `cw_crc_lfsr`) via `tb_diff_fuzz.sv` and checks architectural state every clock cycle against `sim/iss.py`: **20,000 cycle-by-cycle checks, 0 mismatches**.
- **7 real ISS bugs caught & fixed** (commit `032c271`, regression-locked in `test_diff_fixed_regressions_and_known_divergences`):
  1. `IN` autopush byte selection when `in_right=True && push_thresh <= 8`.
  2. `IN STATUS` width (`0xFFFF` when asserted, matching `MOV STATUS` and RTL).
  3. `IN` autopush stall when RX FIFO is full now preserves `ISR` / `isr_cnt`.
  4. `MOV PINS` rotates `in_bus` right by `in_base` (matching RTL `read_pins_shifted`).
  5. `OUT` single-autopull per cycle (prevents pre- + post-shift double FIFO pop).
  6. Side-set priority over overlapping `SET`/`OUT`/`MOV` pin writes (and applied immediately even on stalls).
  7. `uo_out[7:0]` (`out_bus[15:8]`) not gated by nonexistent `oe_bus[15:8]`.
- **Documented divergences (not silently masked):** `test_diff_fixed_regressions_and_known_divergences` explicitly characterizes **3** remaining RTL-vs-ISS execution divergences (`CTRL_TS_SNAP`: RTL latches pre-increment `ts_cnt`, ISS latches post-increment; `CTRL_TS_RST`: RTL clears both `ts_cnt` and `ts_latch`, ISS clears only `ts_cnt`; `od_en=1`: RTL forces `uio_oe <= ~val` on pin writes regardless of prior `oe`, ISS masks `phys_oe = (~raw_out) & raw_oe`), plus **1** harness comparison nuance (`uio[7:0]` internal latch `out_bus[7:0]` is compared against `iss.ctx.out_val[7:0]` rather than OE-masked `iss.uio_out`).

### D. Formal Verification (`formal/`, SymbiYosys `sby` v0.72 — **18/18 tasks PASS**)
Exact `Elapsed clock time` measurements from [formal/README.md](../formal/README.md) (commit `581f321`, `src/cw_crc_lfsr.sv` unmodified; `fifo.sby` also defines an optional `prove` task):

| Spec | Engine | Verified Tasks & Runtime | Status |
|---|---|---|---|
| `stuffer_roundtrip.sby` | `smtbmc z3` | `prove` (k-induction d=12): **0s**, `cover` (d=20): **0s** (6 pts) | **PASS (2/2)** |
| `fifo.sby` (`src/cw_fifo.sv`) | `smtbmc bitwuzla` | `bmc` (d=24): **35s**, `cover` (d=24): **0s** (8 pts) | **PASS (2/2)** |
| `crc_induct.sby` | `smtbmc bitwuzla` | `prove` (k-induction d=4): **0s**, `cover` (d=6): **0s** (3 pts) | **PASS (2/2)** |
| `crc_csr.sby` | `smtbmc bitwuzla` | `bmc` (d=10): **21s**, `cover` (d=10): **0s** (6 pts) | **PASS (2/2)** |
| `crc_bit_equiv.sby` | `smtbmc bitwuzla` | `bmc` (d=8): **18s**, `cover` (d=10): **0s** (4 pts) | **PASS (2/2)** |
| `crc_byte_equiv.sby` | `smtbmc bitwuzla` | `bmc` (d=17): **0s**, `cover` (d=17): **1s** (5 pts) | **PASS (2/2)** |
| `crc_fault_mask.sby` | `smtbmc bitwuzla` | `bmc` (d=12): **0s**, `cover` (d=12): **0s** (3 pts) | **PASS (2/2)** |
| `crc_usb5.sby` | `smtbmc bitwuzla` | `bmc` (d=20): **0s**, `cover` (d=20): **1s** (1 pt) | **PASS (2/2)** |
| `crc.sby` (smoke/regression) | `smtbmc bitwuzla` | `bmc` (d=6): **60s**, `cover` (d=6): **0s** (2 pts) | **PASS (2/2)** |

### E. Lint & Multi-Version Synthesis Checks
- **Verilator 5.055 `--lint-only -Wall`:** 0 errors, 0 warnings, 0 latches, 0 combinational loops.
- **Yosys flattened generic cell progression:** initial dual-SM `128×16` (`3,267` FFs, `39,897` cells) → `64×16` FF IMEM → barrel-threaded wheel (`cw_sm_barrel` + `cw_sm_exec`, **`25,281` generic cells**, `-36.6%` total).
- **`yowasp-yosys 0.55`:** verified clean on `read_verilog -lib -sv` to match Tiny Tapeout CI (`tt-support-tools`).

---

## 2. Tiny Tapeout Mux + Pad-Delay / Skew & Clock Budget

| Parameter | Budget / Spec | Period / Margin Impact | Design Mitigation |
|---|---|---|---|
| **Core STA: slow / typ / fast** | **`44.35 / 70.22 / 106.73 MHz`** | `22.55 / 14.24 / 9.37 ns` min period (`src/config.json`: `25.0 ns` = 40 MHz) | Sign off slow corner at 40 MHz; 60 MHz (`16.67 ns`) runs comfortably on typ silicon |
| **TT mux + pad round-trip** | **~10 ns** (per Tiny Tapeout FAQ) | Consumes ~60% of a `16.67 ns` (60 MHz) period or ~40% of a `25.0 ns` (40 MHz) period on pin-to-pin round-trips | `SpiTargetBFM` models **10 ns** pad round-trip delay in `test_spi_mode0_ctrl`; keep external synchronous clocks well below core `clk` |
| **CMOS5L mux max output est.** | **~66 MHz** (`~15.15 ns` max toggle est.) | Bounds raw single-cycle external pin toggle rates through the shared TT analog/digital mux | Asynchronous/oversampled protocols (UART, USB LS 1.5 Mbps, 10BASE-T 10 Mbps Manchester) stay well under 66 MHz pin toggle |
| **Host SPI oversampling** | **`SCK <= clk / 5`** | `<= 8 MHz` @ 40 MHz, `<= 12 MHz` @ 60 MHz (default **`6 MHz`** in `rp2350_loader.py`) | 2-FF synchronizers on `ui_in[2:0]` eliminate CDC; `>= 5` `clk` ticks absorb mux/pad skew |
| **RP2350 clock vs 10BASE-T** | **+92 ppm** measured vs **±100 ppm** IEEE 802.3 | Only **~8 ppm** margin against temperature/board drift | Use a **±25–50 ppm external crystal oscillator** for standards-compliant 10BASE-T links (USB LS allows ±15,000 ppm) |

---

## 3. Real Hardware Bugs Caught During Verification

1. **Same-cycle `sm_rst` + `REG_CFG`/`REG_INIT` width-alignment bug (`cw_crc_lfsr.sv`)** — caught by **SymbiYosys (`crc.sby`)** at step 4; fixed and proved across `crc_csr.sby` (including `32 -> 1` witness).
2. **Combinational loop (`UNOPTFLAT`) (`cw_sm_core` ↔ `cw_front_end`)** — caught by **Verilator** (`fe_events → fe_flush → tx_ready → fe_events`); fixed by keeping `tx_ready` strictly registered-state-dependent.
3. **`sm_crc_bit` mux typo & 2 inferred latches (`tt_um_wayne_protocol_emulator.sv`)** — caught by **Verilator** during integration.
4. **First-bit NRZI wake-up bug (`cw_front_end.sv`)** — caught by unit TB (`rx_nrzi_prev` overwritten on first edge, turning `0x80` → `0x81`).
5. **`sm_fe_rx_mux` bit-0 clobber (`tt_um_wayne_protocol_emulator.sv`)** — caught by full-chip USB LS `cocotb` test (after `WAIT 1 FE RX_BYTE`, `rx_byte_valid` had returned low when `IN FE_RX, 8` executed).
6. **IEEE 802.3 Manchester false-start on leading `'1'` (`cw_front_end.sv`)** — caught by full-chip 10BASE-T `cocotb` test; fixed with a 1-bit `rx_manch_first` false-start recovery latch that re-locks onto the true `0.5T` mid-bit transition.
7. **Stale RX framing across `soft_rst` (`cw_front_end.sv`)** — caught by 10BASE-T `cocotb` test; fixed by resetting RX framing/lock state on `clr_err` (driven by `soft_rst_pulse`).
8. **`yowasp-yosys 0.55` `import cw_pkg::*;` incompatibility** — caught reproducing Tiny Tapeout CI failure locally; replaced with explicit `cw_pkg::` qualifiers.
9. **7 ISS-vs-RTL execution bugs (`sim/iss.py`)** — caught by the constrained-random differential fuzzer (`test/fuzz/test_diff_fuzz.py`) and fixed in commit `032c271` (see §1.C).

---

## 4. Remaining / Roadmap Verification
- Align the 3 characterized `sim/iss.py` divergences (`CTRL_TS_SNAP`, `CTRL_TS_RST`, `od_en=1` prior-OE handling) if strict ISS parity is needed for future fuzzing modes.
- Expand formal coverage to `cw_host_spi.sv`, CSR/SM invariants, and `cw_front_end` stuffer equivalence (see checklist in [formal/README.md](../formal/README.md)).
- Complete PDK verification, hardening, and `GATES=yes` GLS for the optional **`RM_IHPSG13_1P_256x16_c2_bm_bist`** SRAM macro path ([docs/sram_upgrade.md](sram_upgrade.md)).
- Run hardware bring-up scripts in [tools/rp2350_loader.py](../tools/rp2350_loader.py) on physical Tiny Tapeout RP2350 demo-board silicon.

---

## 5. AI-Assisted Development Disclosure
As requested by the competition FAQ: **AI coding assistance (Antigravity / Gemini)** was used alongside human direction and review for architectural brainstorming, drafting SystemVerilog/Python modules (including the barrel-threaded wheel, static assembler checker, RP2350 loader, and opt-in SRAM scaffold), parallelizing module implementation and verification collateral (split CRC formal proofs, differential fuzzer, protocol BFMs) across specialized agent tracks, debugging simulation/formal/CI failures, and drafting/reconciling documentation. All RTL, firmware, timing, and test results are verified directly with open-source EDA tools (`iverilog`, `verilator`, `yosys`, `yowasp-yosys`, `sby`, `bitwuzla`, `z3`, LibreLane/OpenSTA, and `cocotb`).
