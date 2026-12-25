# Verification Methodology & Results

ChronoWire combines **golden-model testing**, **full-chip `cocotb` protocol BFMs**, **formal verification (`SymbiYosys`)**, **strict multi-tool linting**, and **real-silicon debug hooks**.

---

## 1. Test Layers

### A. Python Assembler & Cycle-Accurate Golden ISS (`tests_py/test_asm_iss.py`)
- **Result:** **26/26 PASS** (`python3 -m unittest tests_py/test_asm_iss.py -v`, ~0.04s).
- Verifies exact binary encodings and `asm → disasm → asm` round-trips across all 8 opcodes, sub-fields, `sideset_cnt` 0..3, delay bit budgets, directives, and all 8 firmware files.
- Golden vectors for **CRC-5/USB (`0x19`)**, **CRC-16/USB (`0xB4C8`)**, **CRC-15/CAN (`0x059E`)**, and **CRC-32/IEEE (`0xCBF43926`)**, plus `fault_mask` injection and autonomous LFSR mode.
- Bit-stuffer round-trips (`N=5` CAN/HDLC, `N=6` USB), NRZI/Manchester codecs, and ISS execution of UART TX/RX, SPI Mode 0/1, I2C (ACK/NACK + clock stretch), and WS2812B.

### B. Full-Chip `cocotb` 2.x Suite (`test/test.py` + `test/bfms/`)
- **Result:** **10/10 PASS** on Icarus Verilog 14.0 (~4.1s wall-clock), also run in GitHub Actions on every push:
  1. `test_reset_and_host_spi` — Hi-Z reset (`uio_oe == 0`, `uo_out == 0`), IMEM burst R/W, CSR R/W, CRC-32/IEEE, `fault_mask`, CRC-5/USB over Host SPI.
  2. `test_uart_tx` — assembled `uart_tx.asm` @ 500 kbps via `UartBFM`.
  3. `test_uart_rx` — assembled `uart_rx.asm` @ 500 kbps via `UartBFM`.
  4. `test_spi_mode0_ctrl` — full-duplex exchange with **10 ns pad round-trip delay** modeled in `SpiTargetBFM`.
  5. `test_i2c_write_with_clock_stretch` — open-drain `I2cTargetBFM` verifying ACK/NACK, **2 clock-stretch events**, and **0 push-pull violations**.
  6. `test_concurrent_dual_sm` — SM0 UART TX (`IMEM[0..]`) + SM1 SPI Mode 0 (`IMEM[32..]`) simultaneously with zero cross-talk.
  7. `test_single_step_debug` — `CTRL[2]` single-step bypasses `clkdiv=100` and steps `PC 0→1→2→3→0`.
  8. `test_ws2812b_tx` — exact 60 MHz asymmetric pulse widths (`25`/`50` clk cycles).
  9. `test_usb_ls_fe_loopback` — **1.5 Mbps Low-Speed USB** (`NRZI` + `N=6` stuffing + differential D+/D− + `SE0=80 cyc` EOP + micro-DPLL + `CRC-16/USB`), `max_run=280 cyc` (exact 7-bit stuffed limit).
  10. `test_eth_10baset_fe_loopback` — **10 Mbps 10BASE-T** (IEEE 802.3 Manchester + diff TD+/TD− + micro-DPLL): `['0x55', '0xd5', '0xa3']`, exact `{3, 6}` cycle half-bit transitions.

### C. Formal Verification (`formal/`, SymbiYosys `sby` v0.72)
| Target | Solver | Result |
|---|---|---|
| `stuffer_roundtrip.sby` | `smtbmc z3` | **PASS** — unbounded k-induction (USB `N=6` & CAN `N=5` chained stuffing, 5/5 covers) |
| `fifo.sby` (`src/cw_fifo.sv`) | `smtbmc bitwuzla` | **PASS** — BMC depth 24 + 7/7 covers (reset empty, bounds, no overflow/underflow corruption) |
| `crc.sby` (`src/cw_crc_lfsr.sv`) | `smtbmc bitwuzla` | **Bug found & fixed!** Cleared steps 0–5 (including the previously failing step 3/4 collision); full depth-16 symbolic 32b byte-unrolling times out and will be split into fast bounded + induction tasks in M5. |

### D. Lint & Multi-Version Synthesis Checks
- **Verilator 5.055 `--lint-only -Wall`:** 0 errors, 0 warnings, 0 latches, 0 combinational loops.
- **Yosys 0.72 (`synth -flatten`):** 3,267 FFs, 39,897 generic ABC cells (before CMOS5L cell packing).
- **`yowasp-yosys 0.55`:** verified clean on `read_verilog -lib -sv` to match Tiny Tapeout CI (`tt-support-tools`).

---

## 2. Real Hardware Bugs Caught During Verification

1. **Same-cycle `sm_rst` + `REG_CFG`/`REG_INIT` width-alignment bug (`cw_crc_lfsr.sv`)** — caught by **SymbiYosys (`crc.sby`)** at step 4; fixed so `sm_rst` aligns the seed to the effective new width.
2. **Combinational loop (`UNOPTFLAT`) (`cw_sm_core` ↔ `cw_front_end`)** — caught by **Verilator** (`fe_events → fe_flush → tx_ready → fe_events`); fixed by keeping `tx_ready` strictly registered-state-dependent.
3. **`sm_crc_bit` mux typo & 2 inferred latches (`tt_um_wayne_protocol_emulator.sv`)** — caught by **Verilator** during integration.
4. **First-bit NRZI wake-up bug (`cw_front_end.sv`)** — caught by unit TB (`rx_nrzi_prev` overwritten on first edge, turning `0x80` → `0x81`).
5. **`sm_fe_rx_mux` bit-0 clobber (`tt_um_wayne_protocol_emulator.sv`)** — caught by full-chip USB LS `cocotb` test (after `WAIT 1 FE RX_BYTE`, `rx_byte_valid` had returned low when `IN FE_RX, 8` executed).
6. **IEEE 802.3 Manchester false-start on leading `'1'` (`cw_front_end.sv`)** — caught by full-chip 10BASE-T `cocotb` test; fixed with a 1-bit `rx_manch_first` false-start recovery latch that re-locks onto the true `0.5T` mid-bit transition.
7. **Stale RX framing across `soft_rst` (`cw_front_end.sv`)** — caught by 10BASE-T `cocotb` test; fixed by resetting RX framing/lock state on `clr_err` (driven by `soft_rst_pulse`).
8. **`yowasp-yosys 0.55` `import cw_pkg::*;` incompatibility** — caught reproducing Tiny Tapeout CI failure locally; replaced with explicit `cw_pkg::` qualifiers.

---

## 3. Planned M5 Additions
- Constrained-random differential fuzzing (`cocotb` RTL vs. `sim/iss.py` cycle-by-cycle).
- Split `formal/crc.sby` into fast bounded + inductive tasks and add host/CSR formal checks.
- Gate-level simulation (`GATES=yes`) against the post-PnR `ihp-sg13cmos5l` netlist.
- Evaluate IHP CMOS5L SRAM macro replacement for `cw_imem` once initial `ttihp27a` area/timing reports arrive.

---

## 4. AI-Assisted Development Disclosure
As requested by the competition FAQ: **AI coding assistance (Antigravity / Gemini)** was used alongside human direction and review for architectural brainstorming, drafting SystemVerilog/Python modules, parallelizing module implementation and verification collateral across specialized agent tracks, debugging simulation/formal/CI failures, and drafting documentation. All RTL, firmware, and test results are verified directly with open-source EDA tools (`iverilog`, `verilator`, `yosys`, `yowasp-yosys`, `sby`, `bitwuzla`, `z3`, and `cocotb`).
