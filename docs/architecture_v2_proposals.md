# ChronoWire Architecture v2 Proposals & Protocol Expansion Study

**Status:** Engineering Proposal (DOCS ONLY — zero changes to `src/`, `test/`, or `tools/`)  
**Baseline Analyzed:** `fix/audit-critical-high` (`12c7ca5`), cross-checked against `main` (`64c047e`), `feat/60mhz-timing` (`3d26643`), `feat/sram-macro-256x16` (`02cd05c`), and `feat/flex-protocols-sprint` (`d7d64f2`)  
**Target Silicon:** Tiny Tapeout IHP 130 nm CMOS5L (`ttihp27a`), **8×4 tiles** (`1724.16 × 710.64 µm`, ~1.225 mm²)  
**Deadline:** **January 18, 2027 AoE** (23 days remaining from Dec 26, 2026)

> [!NOTE]
> Every register name, CSR offset, port signal, commit measurement, and cycle calculation in this document was verified directly against the RTL and tools in this repository. Unmeasured physical numbers (e.g., macro post-route `clk-to-Q` impact, exact v2 cell deltas) are explicitly marked as **estimates** or **to be measured**.

---

## 1. Baseline Constraints, Footprint & Trade-Offs

### 1.1 Physical Die, Synthesis Progression & Utilization
| Metric | Value | Source / Verification |
|---|---|---|
| Die footprint | **8×4 tiles** = `1724.16 × 710.64 µm` (~1.225 mm²) | [sram_upgrade.md](sram_upgrade.md), `sram/README.md` |
| Initial 2-SM 128×16 FF build (`cw_sm_core` ×2, reset IMEM) | **3,267 FFs / 39,897 generic ABC cells** | [verification.md](verification.md), commit `249b301` |
| After shrinking FF IMEM to 64×16 (no reset) | **2,243 FFs (-31.3%) / 32,184 generic cells (-19.3%)** | commit `249b301` |
| After wiring `cw_sm_barrel` 2-context slot wheel | **25,281 generic cells (-21.4% vs 32.2K; -36.6% total)** | commit `8bc0e83` |
| Current FF PnR utilization | **~34%** (abundant room for modest datapath additions) | baseline FF build PnR report |
| Active external pins | 24 digital I/O (`ui_in[7:0]`, `uo_out[7:0]`, `uio[7:0]`) | [architecture.md](architecture.md) §3 |
| Host SPI ceiling | `SCK <= clk / 5` (≤ 12 MHz @ 60 MHz; ≤ 8 MHz @ 40 MHz) | `cw_host_spi.sv` (2-FF oversampled, zero CDC) |

### 1.2 Timing Corners & Post-RCX `.spef` Bottleneck
| Branch / Corner | Clock Period / Fmax | Notes |
|---|---|---|
| `main` (`src/config.json`) sign-off | **25.0 ns (40.0 MHz)** | Clean slow-corner STA closure; `PL_TARGET_DENSITY_PCT=50`, `SYNTH_SHARE_RESOURCES=0` |
| `nom_slow_1p08V_125C` (worst-case slow) | **44.35 MHz** | Documented in `src/config.json` & [demo_board.md](demo_board.md) (~44–46 MHz range) |
| `nom_typ_1p20V_25C` (nominal typical) | **70.22 MHz** | ~10 MHz headroom above 60 MHz RP2350 demo-board clock |
| `nom_fast_1p32V_m40C` (fast) | **106.73 MHz** | — |
| `feat/60mhz-timing` (`3d26643`) target | **16.667 ns (60.0 MHz)** | `SYNTH_STRATEGY="DELAY 0"`, `PL_TIMING_DRIVEN=1`, `RSZ_CORNERS` all 3 corners, `RUN_POST_GRT_RESIZER_TIMING=1`, `MAX_TRANSITION_CONSTRAINT=0.45`, `PL/GRT_RESIZER_SETUP_SLACK_MARGIN=3.5` ns |

**Why post-RCX `.spef` extraction hurts the single-cycle FF build:**
1. On `main` / `12c7ca5`, the combinational loop spans `clkdiv_cnt==0` → TDM arbitration → FF IMEM 64:1 read mux → `cw_sm_exec` → FIFO/FE/pin writeback in **one cycle**.
2. High-fanout muxes and long wire routes inside the 16-pin bus writer, `tx_acc` comparator (`tx_acc < 16'h0010`), and 16-bit `clkdiv_cnt == 0` compare accumulate parasitic RC delay in post-route `.spef` extraction — turning pre-RCX positive slack at 60 MHz negative on `nom_slow_1p08V_125C`.
3. `feat/60mhz-timing` breaks those exact paths via:
   - `4b4a6b5`: registered host control pulses (SPI-to-core break)
   - `c7a92cf`: collapsed SM pin-write loops with constant mask LUTs
   - `d0fa6e0`: pre-decoded `clkdiv_zero_q` and parked idle slot wheel
   - `6d67372`: **2-stage Fetch/Execute pipeline** (`ir_q` / `act_sm_q` / `exec_valid_q`)
   - `995f468`: pre-decoded `tx_tick_q` removing `tx_acc[15:4]` from SM stall/FIFO paths
4. **Open bugs on `feat/60mhz-timing` (must fix before merge):**
   - **H1 (`cw_sm_barrel.sv`):** `ts_cnt` drops 1 cycle on every Fetch stage (runs at half speed when `clkdiv=0/1`).
   - **M4 (`cw_sm_barrel.sv`):** pipeline executes 1 extra in-flight instruction after `en[s]` drops.
   - Note: `feat/60mhz-timing` also predates the `fix/audit-critical-high` (`12c7ca5`) fixes (`C1–C4`, `H2`, `H5`, `H6`, `H9`, `M1`, `M3`), so merging requires careful rebasing/porting rather than a blind merge.

### 1.3 IHP CMOS5L SRAM Macro Upgrade Path (`RM_IHPSG13_1P_256x16_c2_bm_bist`)
Already scaffolded (opt-in) in `src/sram_bb.v`, `src/cw_imem_sram.sv`, `sram/config_sram.json`, and `sram/pdn_cfg.tcl`:
- **Capacity & Area:** `256 × 16` = **4,096 bits (4× active 64×16 FF IMEM)** inside a **`236.8 × 118.78 µm`** hard macro (~0.028 mm², **~2.3% of the 8×4 tile**), replacing 1,024 IMEM FFs + mux trees with ~20–25 arbiter/pipeline FFs.
- **Port semantics:** Single-port, **1-cycle synchronous read** (`A_CLK`, `A_MEN`, `A_WEN`, `A_REN`, `A_ADDR[7:0]`, `A_DIN[15:0]`, `A_BM=16'hFFFF`, **`A_DLY=1'b1` mandatory tie-high**, `A_DOUT[15:0]`, all `A_BIST_* = 0`).
- **PDN constraints:** Vertical Metal4 columns (`VDD!`, `VDDARRAY!`, `VSS!`) on an **`11.24 µm` pitch** (`2.81 µm` width). Requires `PDN_VPITCH=44.96` (`4 × 11.24`), `PDN_VWIDTH=2.1`, `PDN_VSPACING=3.52`, **recomputed `PDN_VOFFSET`** for the 8×4 macro X coordinate (the `6.15 µm` reference is for 2×2!), and the `Project.ExtendPowerStripes` LibreLane plugin (`librelane_plugin_sram_pdn.py` + `odb_stripes.py`).
- **DRC / Sign-off caveats:** `RUN_MAGIC_DRC=0` is allowed to ignore *macro-internal* overlap markers per Jane Street FAQ, but **`RUN_KLAYOUT_DRC=1` is mandatory** and must be completely clean; verify LVS (`VDD!`, `VDDARRAY!`, `VSS!`), OpenROAD `analyze_power_grid` IR drop, and exact PDK `.v`/`.lef`/`.lib` polarities and `clk-to-Q` before enabling `USE_IHP_SRAM`.

### 1.4 Doc-vs-RTL Discrepancies Found During Inspection
Addressing these documentation/RTL gaps keeps v2 decisions honest:
1. **IMEM depth mismatch:** [architecture.md](architecture.md) §2/§6 says 128×16, while `tt_um_wayne_protocol_emulator.sv` instantiates **`cw_imem #(.DEPTH(64), .ADDR_W(6), .RESET_MEM(1'b0))`** (tying `host_imem_addr[6]` and `barrel_imem_addr[6]` into `_unused`, causing addresses `64..127` to alias — audit `H8`).
2. **Undocumented CSR `0x09`:** `glb_slot_wheel_q` (`[3:0] wheel_cfg`, `[7] auto_skip`, reset `8'h8A`) is live in `tt_um_wayne_protocol_emulator.sv` and [demo_board.md](demo_board.md), but missing from [architecture.md](architecture.md) §6.
3. **`OUT FE_TX, 8` / `OUT CRC, 8` sketch mismatch:** `firmware/usb_ls_tx_sketch.asm` and `firmware/eth_10baset_tx_sketch.asm` assume byte-wide `OUT FE_TX, 8` / `OUT CRC, 8`, whereas actual RTL (`tt_um_wayne_protocol_emulator.sv`) drives `fe_tx_b_in = ... : sm_fe_tx_data[g][0]` and `sm_crc_bit = ... : sm_crc_wdata[1][0]` (audit `M8` — 1 bit per instruction!). Working tests in `test/test.py` use `OUT FE_TX, 1`.
4. **Fixed-on-branch status:** `feat/flex-protocols-sprint`'s `docs/protocols_catalog.md` notes single-ended FE TX (`fe_out_val`) and loopback (`out_bus_q`) bugs — **both are already fixed on `12c7ca5`** (`d683259` and audit `C2`).
5. **`fe_period_q8_4` is actually Q12.4:** `cw_front_end.sv` interprets `[15:4]` as integer cycles and `[3:0]` as 1/16ths (`1.0` to `4095.9375` clk/bit). Thus the minimum FE bit rate is **14.65 kbaud @ 60 MHz** / **9.77 kbaud @ 40 MHz** (so 9.6 kbaud HDLC overflows Q12.4).
6. **Already-computed signals tied to `_unused` in `tt_um_wayne_protocol_emulator.sv`:** `fe_rx_bit[0:1]`, `fe_dpll_unlock[0:1]`, `crc_result[31:16]`, `crc_raw[31:0]`, and `sm_stalled[0:1]` are already synthesized as live wires and discarded at top level!

### 1.5 Unused ISA & CSR Encoding Headroom
| Space | Free / Reserved Slots | Clean Reuse Potential |
|---|---|---|
| `OP_PUSH_PULL` (`100`) | `sub[4:0]` (32 slots) | Unused payload bits |
| `OP_MOV` (`101`) | `op[4:3] = 2'b11` | Swap/byte-rev/zero-extend/etc. |
| `OP_IRQ_CTRL` (`110`, `is_ctrl=1`) | `cmd[4:0] = 6..31` (26 slots), `[6:5]` | `CRC_HI_SEL`, `FE_TX_BYTE`, `TS_PUSH`, `WAIT_FE` extensions |
| `OP_IRQ_CTRL` (`110`, `is_ctrl=0`) | `bits[4:3]` | Cross-SM event options |
| `OP_SET` (`111`) | `dst[7:5] = 6, 7` (2 slots) | `SET FE_STUFF`, `SET JMP_BASE_HI` (for 8-bit SRAM PCs!) |
| Global CSRs | `0x0A..0x0F`, `0x10..0x1F`, `0x30..0x3F`, `0x50..0xFF` | Bounds-trap status, TS FIFO, 2nd CRC, ext pin/diff config |
| Per-SM CSRs | `PIN_JMP[7:5]`, `EXEC_WRAP/2/JMP_BASE[7]`, **`FE_CFG1[7]`**, `STATUS_CFG[7:4]` & sel `7..15` | `IMEM_ADDR_W=8`, `stuff_both_pol`, `fe_rx_bit`, `dpll_unlock`, idle timeout |

---

## 2. Architectural Improvements — Ranked Matrix

Scoring scale: **Silicon Cost** (Low < 150 cells / Med 150–1,500 cells / High > 1,500 cells or macro), **Timing Impact** (Positive = helps Fmax, Neutral = off critical path, Risk = lengthens critical path), **Tapeout Fit** (`v1.0` = safe before Jan 18, 2027; `v1.x` = stretch/if early; `v2` = future shuttle).

| Rank | Proposal | Exact RTL Modules / Regs Affected | Silicon Cost | Timing Impact | Protocol / Capability Unlock | Target |
|---:|---|---|---|---|---|---|
| **1** | **Dual-polarity bit stuffing (`BOTH_POL`)** | `cw_front_end.sv` (`tx_stuff_cnt`, `rx_stuff_cnt`, `tx_stuff_pending`), `tt_um_wayne_protocol_emulator.sv` (`FE_CFG1[7]`, `cfg_stuff_both_pol_q`) | **Very Low** (~15–30 cells, 2 FFs) | **Neutral** (off SM path) | **Unlocks true ISO 11898 CAN 2.0A/2.0B** bit-stuffing (after 5 consecutive `0`s **OR** `1`s) alongside USB (`pol=1`) & HDLC (`pol=1`) | **v1.0 / v1.x** |
| **2** | **Wire already-existing `_unused` signals (`CRC_HI`, `fe_rx_bit`, `fe_dpll_unlock`)** | `tt_um_wayne_protocol_emulator.sv` (`crc_result[31:16]`, `fe_rx_bit`, `fe_dpll_unlock`), `cw_sm_exec.sv` (`CTRL` cmd `6` or `STATUS_CFG` sel `7..9`, `FE_RX` bit mode) | **Very Low** (~40–80 cells, 2 FFs) | **Neutral** | Autonomous **10BASE-T 4-byte CRC-32 FCS TX** without host polling; **1-bit destuffed RX** (CAN/USB PID/bit-level decoding); DPLL lock-loss diagnostics | **v1.x** |
| **3** | **Fix `feat/60mhz-timing` 2-stage pipeline hazards (`H1` + `M4`) + port `12c7ca5` fixes** | `cw_sm_barrel.sv` (`ts_cnt` increment independent of Fetch, gate `exec_valid_q` on `en[act_sm_q]`, `fe_ev_consume`), `cw_front_end.sv` (`tx_tick_q`) | **Very Low** (~10–25 cells) | **Strongly Positive** (enables 60 MHz target + SRAM readiness) | Removes single-cycle Fetch→Exec wall; makes `ts_cnt` cycle-exact at `clkdiv=0/1`; prevents phantom post-halt execution | **v1.0** |
| **4** | **`RM_IHPSG13_1P_256x16` SRAM macro upgrade (1× macro)** | `cw_imem_sram.sv`, `cw_host_spi.sv` (`imem_rd_req`/`host_rvalid`), `cw_sm_barrel.sv`, `cw_pkg.sv` (`IMEM_ADDR_W=8`, `EXEC_WRAP/2/JMP_BASE[7]`), `sram/` | **Macro: 2.3% die** (saves 1,024 FFs) | **Positive** (drops FF mux tree; verify slow `clk-to-Q`) | **4× IMEM (256×16)** — lets complex multi-protocol images (full USB stack + CAN + 10BASE-T + fuzzer) coexist on-chip; fixes audit `H8` aliasing | **v1.x** (if PDN/KLayout DRC closes cleanly) |
| **5** | **Multi-bit `OUT FE_TX, N>1` & `OUT CRC, N>1` (bit serializer / parallel byte CRC)** | `cw_front_end.sv` (8-bit TX shift reg + `tx_byte_ready`), `cw_crc_lfsr.sv` (**already has 8-bit `byte_step_state`!**), `cw_sm_exec.sv` | **Low–Med** (~150–350 cells, ~20 FFs) | **Risk** if CRC byte loop hits SM path (register `crc_din_q`!) | **8× SM throughput speedup** on USB LS, 10BASE-T, HDLC, SD/MMC — makes **40 MHz 10BASE-T TX+RX** and full-packet **USB CRC-16** effortless | **v2** |
| **6** | **Fractional `clkdiv` (Q16.4 phase accumulator)** | `cw_sm_barrel.sv` (`ctx*_q.clkdiv_cnt` → frac acc), `tt_um_wayne_protocol_emulator.sv` (`CSR 0x30/0x50` frac nibble) | **Low** (~80–160 cells, 8 FFs) | **Neutral–Low Risk** (register `clkdiv_zero_q`) | Hits **UART 921.6 kbps** (vs +8.5% err @ 40 MHz!), **DShot600/1200** (0.0% err), **I2S 48.000 kHz** (vs -2.34% @ 60 MHz), **WS2812B** exact @ 40 MHz | **v2** |
| **7** | **Hardware edge-timestamp capture FIFO (logic analyzer / side-channel mode)** | New small `cw_edge_cap` (or reuse RX FIFO with edge-mux), `cw_front_end.sv` (`edge_det`), `cw_sm_barrel.sv` (`ts_cnt`) | **Med** (~400–800 cells, 64–128 FFs) | **Neutral** (separate sink) | Zero-SM-overhead **16.7 ns-resolution** (60 MHz) / **25 ns** (40 MHz) continuous edge-delta streaming to host SPI (burst logic analyzer / RF / IR / glitch capture) | **v2** |
| **8** | **Second GF(2) CRC/LFSR context (or dual-bank shadow CSR)** | `cw_crc_lfsr.sv` (2nd `state_msb` or instantiate 2×), `tt_um_wayne_protocol_emulator.sv` (`crc_sel` per SM) | **Med–High** (~900–1,400 cells for full 2nd 32b engine; ~300 for dual `state_msb` only) | **Neutral** | Simultaneous **SM0 + SM1 CRC** (e.g., USB CRC-5 token + CRC-16 data, or full-duplex TX+RX FCS checking, or PRBS noise + CRC check) | **v2** |
| **9** | **Hardware Manchester preamble/idle recovery & RX idle timeout (`H3`)** | `cw_front_end.sv` (`rx_active`, idle watchdog counter, SFD match helper) | **Low** (~60–120 cells, 12 FFs) | **Neutral** | Fixes audit **H3** (single-ended `RAW`/`NRZI` auto-idle after silence), enables **10BASE-T NLP link-pulse** detect & packet-boundary framing without `fe_rx_en` toggling | **v2** |
| **10** | **Richer `fe_events` branching (`JMP FE_EV`) & `CTRL` sub-commands** | `cw_sm_exec.sv` (decode unused `OP_PUSH_PULL sub` or `OP_IRQ_CTRL`), `cw_sm_barrel.sv` (consume latch on `JMP FE_EV`) | **Low** (~50–90 cells) | **Low Risk** (`pc_override` path) | Eliminates polling loops (`WAIT`/`JMP`) in **CAN arbitration loss**, **USB SE0 abort**, and **10BASE-T RX EOP** framing | **v2** |
| **11** | **Open-drain + differential combined improvements** | `tt_um_wayne_protocol_emulator.sv` (`out_bus_drv`, `uio_oe_drv`, guard `p0 == 7` vs `host_miso`), `cw_front_end.sv` (`tx_eop` idle/SE0 polarities, `arb_lost` flag) | **Low** (~40–80 cells) | **Neutral** | Hardware **CAN/I2C arbitration-loss detect** (`tx_bit=1 && rx_bit==0`), clean differential disable/Hi-Z (`tx_eop` M10 fix), prevents `fe_out_pin=7` colliding with `uo_out[0]` | **v2** |
| **12** | **`cw_imem` address-bounds check (hardware trap + `asm.py --check`)** | `tt_um_wayne_protocol_emulator.sv` (`imem_oob_q` sticky flag in `GLB_STATUS2` / `0x0A`), `tools/asm.py` (64-word warning/flag) | **Very Low** (~10 cells, 1 FF) | **Neutral** | Prevents silent aliasing on 64×16 FF build (audit **H8**) during host bring-up (`host_imem_addr >= DEPTH`) | **v1.x** |
| **13** | **Host SPI burst/DMA-style streaming & error-flag hardening** | `cw_host_spi.sv` (fix `CMD_CRC_WRITE` `DATA_IN` 1-byte mode, `PUSH_TX` overflow sticky flag, status byte returned during CMD byte), `cw_crc_lfsr.sv` (fix `H7` drop) | **Low** (~60–120 cells) | **Neutral** (SPI domain slow) | Cuts SPI overhead for **DMX512 (512B)**, **10BASE-T**, and **SD 512B blocks**; surfaces FIFO overrun (`M12`) & CRC write collision (`H7`) | **v2** |
| **14** | **2× `256×16` SRAM macros (dual-bank, one per SM)** | `cw_imem_sram.sv` ×2, `cw_sm_barrel.sv` | **Macro: ~4.6% die** + 2× PDN routing | **High Routing Risk** | Eliminates single-port SM0/SM1 fetch contention and opens path back to **true 2-issue dual-SM @ 60 MIPS each** — overkill while `cw_sm_barrel` shares 1 exec unit | **v2+** (only if dual `cw_sm_exec` returns) |

### Key Trade-Off Notes on Specific Proposals
- **Proposal 2 (`CRC_HI`):** `cw_crc_lfsr.sv` already maintains the full 32-bit `crc_result[31:0]`, and `tt_um_wayne_protocol_emulator.sv` throws away `[31:16]` in `_unused`! Adding a single `CTRL CRC_HI_TOGGLE` (or `IN CRC_HI` via `MOV` / `STATUS_CFG` mux) takes **< 40 cells** and turns `eth_10baset_tx_sketch.asm` into a fully autonomous 4-byte FCS transmitter.
- **Proposal 4 (1× vs 2× SRAM macro):** With `cw_sm_barrel` sharing **one** `cw_sm_exec` engine, 2× SRAM macros provide zero bandwidth benefit unless you also duplicate `cw_sm_exec` (+~6.7K generic cells) and re-run PDN alignment across two macros. **1× `RM_IHPSG13_1P_256x16_c2_bm_bist`** is the sweet spot.
- **Proposal 5 (Parallel byte CRC):** `cw_crc_lfsr.sv` already implements an 8-bit unrolled `byte_step_state` loop for host `REG_DATA_IN`! Reusing that loop for `OUT CRC, 8` costs almost zero extra XOR gates — *provided* we register the 8-bit input (`crc_sm_byte_q`) to avoid lengthening the `cw_sm_exec → cw_crc_lfsr` critical path.
- **Proposal 5 (`OUT FE_TX, 8`):** A huge win for both **40 MHz** and **60 MHz** timing margins: instead of the SM executing `OUT FE_TX, 1` + `JMP !OSRE` every bit (2–5 cycles/bit), the SM pushes a byte once every **8 bit times** (`320 clk` for USB LS @ 60 MHz, `48 clk` for 10BASE-T @ 60 MHz, `32 clk` for 10BASE-T @ 40 MHz!).
- **Proposal 6 (Fractional `clkdiv`):** Specifically eliminates the worst real-world integer-divider misses measured at 40 MHz / 60 MHz (see §3.2): UART 921.6k (+8.5% → 0.0%), WS2812B @ 40 MHz (+11.1% → 0.0%), DShot600 (-3.85%/+4.17% → 0.0%), and I2S 48 kHz (-2.34% → 0.0%).

---

## 3. Protocol Expansion Feasibility (40 MHz vs 60 MHz)

### 3.1 Exact Timing Formula Reference
- **Sequencer (`clkdiv`):** `f_tick = f_clk / (clkdiv + 1)` (integer `0..65535`).
- **Front-End (`fe_period_q8_4`, actually Q12.4):** `T_bit = fe_period_q8_4 / 16` clk cycles (`1.0 .. 4095.9375` clk/bit).
  - Minimum FE bit rate: **14.65 kbaud @ 60 MHz**, **9.77 kbaud @ 40 MHz**.
  - Manchester RX mid-bit window in `cw_front_end.sv`: `[0.75T, 1.25T]` (`manch_win_min .. manch_win_max`).

### 3.2 Full Protocol Feasibility & Cycle-Budget Matrix

| Protocol | Target Rate / Std | **40 MHz** Setting & Error | **60 MHz** Setting & Error | SM Budget (cyc/bit) | Pins | v1.0 Frozen RTL? | Minimal v2 Hook Needed |
|---|---|---|---|---|---|---|---|
| **USB Low-Speed** (full pkt + CRC-5/16 + ACK) | 1.5 Mbps (±1.5%) | `FE_PERIOD=0x01AB` (`26.6875`, **-781 ppm**) | `FE_PERIOD=0x0280` (`40.0`, **0 ppm**) | 40M: **26.7**; 60M: **40.0** (1-bit CRC+TX loop ≈ 4–5 cyc/bit → fits!) | `uio[1:0]` (D−, D+) + 1.5 kΩ PU on D− + 22–33 Ω | **Yes (TX/RX + CRC-16)** — ACK turnaround (2–6.5 bit times = 53–173 cyc @ 40M; 80–260 cyc @ 60M) tight for full host+CRC switch | **P5** (`OUT FE_TX/CRC, 8`) + **P8** (dual CRC-5/CRC-16) + **P2** (`fe_rx_bit`) for full autonomous token/ACK responder |
| **10BASE-T Ethernet** (preamble + SFD + frame + FCS + NLP) | 10 Mbps (±100 ppm) | `FE_PERIOD=0x0040` (`4.0`, 2 cyc/half-bit, **0 ppm**) | `FE_PERIOD=0x0060` (`6.0`, 3 cyc/half-bit, **0 ppm**) | 40M: **4.0** (tight!); 60M: **6.0** (use `wheel=0x88` for 75/25) | `uio[3:2]` (TD−, TD+) + magnetics Pmod + **±25–50 ppm ext osc!** | **Partial** — TX+RX loopback works @ 60M (`['0x55','0xd5','0xa3']`). **Caveats:** (1) SM cannot read `CRC_HI` (`[31:16]`), so host supplies FCS[3:2]. (2) RP2350 clock is **+92 ppm** (only 8 ppm margin vs ±100 ppm!). (3) NLP (100 ns pulse every 16 ms) requires software loop/timer. | **P2** (`CRC_HI`) + **P5** (`OUT FE_TX/CRC, 8`, frees 48 cyc/byte @ 60M & 32 cyc/byte @ 40M!) + **P9** (idle/preamble/NLP helper) |
| **CAN 2.0B** (up to 1 Mbps + stuff + CRC-15 + arb/ACK) | 500k / 1 Mbps | 1M: `div=9` (4 tpb) or `FE=0x0280` (40 cyc/bit) | 1M: `div=14` (4 tpb) or `FE=0x03C0` (60 cyc/bit) | 40M: **40**; 60M: **60** (1 Mbps) | `uio[0]` (TX/RX OD) or `uio[1:0]` w/ CAN transceiver | **CRC-15 exact (`0x056B`/`0x059E`), wire UNSTUFFED** — frozen RTL lacks `BOTH_POL` bit stuffing! | **P1** (`FE_CFG1[7]` `BOTH_POL`!) + **P11** (OD arb-loss detect: TX=1, RX=0) + **P2** (`fe_rx_bit` for ACK slot & 29-bit ext ID) |
| **PS/2** (bidirectional, host-to-dev clock pull-low) | 10–16.7 kHz (dev-clk) | `div=99` (400 kHz os, 24–40 samples/clk) | `div=149` (400 kHz os) | > 2,400 cyc/bit | `uio[1:0]` (`CLK`, `DATA`, `od_en=1` + 4.7 kΩ PU) | **Yes (RX verified)**; TX host-to-device (pull CLK low ≥100 µs, release, pull DATA low) fits in ~30–40 words on 64×16 (tight combined w/ RX) | **P4** (256×16 SRAM) makes full bidir PS/2 + ACK + parity + command table comfortable |
| **JTAG** (TAP Shift + TMS/TDI/TDO) | up to 8–12 MHz TCK | `div=0` → **8 MHz TCK** (5 ticks/TCK) | `div=0` → **12 MHz TCK** (5 ticks/TCK) | 5 ticks/TCK (or slower via `clkdiv`) | `uio[3:0]` (`TMS,TDI,TDO,TCK`) | **Yes** (`jtag_shift.asm` = 6 words, verified @ `out_cnt=2`, `sideset=1`) | Optional **P4** SRAM for full IR/DR scan scripts & IDCODE tables; wider FIFOs (e.g., 8×8b) for bulk flashing |
| **ARM SWD** (header + TRN + ACK + WDATA/RDATA) | 1–10 MHz SWCLK | `div=1` → **5 MHz** (4 ticks/clk) | `div=2` → **5 MHz** (4 ticks/clk) | 4 ticks/clk | `uio[1:0]` (`SWDIO`, `SWCLK`) | **Yes** (`swd_write.asm` = 13 words, Hi-Z TRN + ACK verified) | **P4** SRAM for full DP/AP + parity + WDATA/RDATA sequence |
| **LIN 2.x** (13b break + `0x55` sync + PID + checksum) | 19.2k / 20 kbps | 19.2k: `div=259` (**+0.16%**); 20k: `div=249` (**0.00%**) | 19.2k: `div=390` (**-0.10%**); 20k: `div=374` (**0.00%**) | > 2,000 cyc/bit | `uo_out[1]`/`uio[0]` + LIN transceiver | **Yes** (fits easily in ~20 words, 8N1 + 13-bit break + parity/checksum in SW) | None required (optional **P4** SRAM for schedule tables) |
| **MIDI** (31.25 kbps, 8N1) | 31.25 kbps | `div=159` (**0.000%**) | `div=239` (**0.000%**) | > 1,280 cyc/bit | `uo_out[1]` / `uio[0]` + 220 Ω current loop / opto | **Yes** (reuse `uart_tx.asm` / `uart_rx.asm`, 7–8 words!) | None required |
| **RS-485 / Modbus RTU** (DE/RE + CRC-16/Modbus + 3.5T gap) | 9.6k–115.2k | 115.2k: `div=42` (**+0.94%**) | 115.2k: `div=64` (**+0.16%**) | > 347 cyc/bit @ 115.2k | `uio[2:0]` (`TX, RX, DE/RE`) + RS-485 xcvr | **Yes** (`sideset=1` controls `DE/RE` turnaround cleanly; CRC-16/Modbus supported in `cw_crc_lfsr`!) | **P6** frac `clkdiv` for high-baud accuracy; **P5** byte CRC for fast 256B RTU frames |
| **DMX512-A** (Break + MAB + 512 slots @ 250 kbaud) | 250 kbaud | `div=39` (4 tpb, **0.000%**) | `div=59` (4 tpb, **0.000%**) | 160 / 240 cyc/bit | `uo_out[1]`/`uio[0]` + RS-485 xcvr | **Yes** (`dmx512_tx.asm` = 17 words, Break 92T / MAB 12T verified) | **P13** / wider FIFOs (e.g., 8×8b) to avoid host SPI starving 512-slot universe bursts |
| **NEC / RC5 IR** (modulated 38 kHz carrier) | 38 kHz carrier | Carrier: `div=525` (**+0.06%**); NEC 0.25T: `div=5624` (**0.00%**) | Carrier: `div=788` (**+0.06%**); NEC 0.25T: `div=8436` (**+0.006%**) | > 5,000 cyc/bit | `uio[1:0]` (env + 38 kHz AND/FET) | **Yes** (`nec_ir_tx.asm` = 15 words verified; **SM1** can generate 38 kHz carrier gated via `IRQ` or external 74HC08/transistor) | RC5 fits natively via `CODEC_MANCH` in SW (~12 words; carrier too slow for Q12.4 FE) |
| **I2S Stereo Audio** (16/24-bit TX/RX) | 48 kHz (1.536M / 2.304M BCLK) | 16b: `div=12` (**+0.16%**, 48.08 kHz) | 16b: `div=19` (**-2.34%**, 46.88 kHz) | 26 / 40 cyc/BCLK | `uio[2:0]` (`DATA`, `LRCLK`, `BCLK`) | **Yes** (`i2s_tx.asm` = 8 words, 8b/ch verified; `SET X, 15`/`23` for 16/24b) | **P6** frac `clkdiv` (exact **48.000 kHz** @ 60 MHz) + wider FIFOs (8×8b) for glitch-free stereo audio |
| **Dallas 1-Wire** (Standard + **Overdrive**) | 15k (std) / ~143k (OD, 1 µs slot) | Std: `div=399` (10 µs/t); **OD: `div=39` (1 µs/t, 0.00%)** | Std: `div=599`; **OD: `div=59` (1 µs/t, 0.00%)** | 40 / 60 cyc/µs (OD) | `uio[0]` (`od_en=1`, 4.7 kΩ / 1 kΩ PU) | **Yes** (`onewire_tx.asm` = 21 words verified; Overdrive just lowers `clkdiv` 10×!) | None required |
| **DShot** (150/300/600/1200) | 150k–1.2 Mbps (8 tpb) | 150: `div=32` (+1.0%); 300: `div=16` (-2.0%); **600: `div=7` (+4.2%)**; 1200: `div=3` (+4.2%) | **150: `div=49` (0.0%)**; **300: `div=24` (0.0%)**; **600: `div=12` (-3.8%)**; 1200: `div=5` (+4.2%) | 4–6 cyc/tick | `uo_out[1]` / `uio[0]` | **Yes** (`dshot_tx.asm` = 14 words, exact 3H/5L & 6H/2L duty verified) | **P6** frac `clkdiv` brings DShot600/1200 to **0.00% error** |
| **HDLC / AX.25** (flag + stuff N=5 + CRC-16/X.25) | 9.6k / 1 Mbps | 1M: `FE=0x0280` (0 ppm); **9.6k: overflows Q12.4!** | 1M: `FE=0x03C0` (0 ppm); **9.6k: overflows Q12.4!** | 40 / 60 cyc/bit @ 1M | `uio[1:0]` (or SE on `12c7ca5`!) | **Yes @ ≥15 kbps** (`hdlc_tx.asm` = 10 words, CRC-16/X.25 `0x906E` verified; disable `stuff_n` around `0x7E` flags) | Q16.4 `fe_period` or SW `clkdiv` for 9.6k; **P5** (`OUT FE_TX/CRC, 8`) |
| **Quadrature Encoder / Decoder** (4× A/B) | up to ~2–5 MHz edges | `div=0`, 4-state `JMP PIN` / `IN PINS` | `div=0`, 4-state `JMP PIN` / `IN PINS` | ~6–10 cyc/edge → **4–6M edges/s @ 60M** | `uio[1:0]` (A, B) | **Yes** (encoder TX trivial ~8 words; decoder RX via 2-bit `IN PINS` + `X`/`Y` compare ~16–22 words) | **P7** edge-timestamp FIFO for velocity measurement without polling |
| **Smart LEDs** (WS2812B / SK6812 RGBW / APA102) | 800 kHz / SPI | **WS/SK @ 15 tpb: `div=2` (+11.1%!)** → use 10 tpb (`div=4`, 0.0%, 3t/6t = 375/750 ns); APA102: SPI any rate | **WS/SK @ 15 tpb: `div=4` (0.00%)** (25/50 clk); APA102: up to 12–15 MHz | 50 / 75 cyc/bit | `uo_out[1]` (WS/SK) or `uio[1:0]` (APA102) | **Yes** (`ws2812b_tx.asm` = 7 words verified @ 60M; SK6812 just pushes 4 bytes GRBW; APA102 = SPI Mode 0!) | **P6** frac `clkdiv` for exact WS/SK timing at arbitrary clock |
| **SD / MMC 1-bit SPI Mode** (CMD CRC-7 + 512B CRC-16/CCITT) | 400 kHz init / 10–15 MHz data | `div=0..24` (SPI Mode 0) | `div=0..37` (SPI Mode 0) | 4 ticks/SCK | `uio[3:0]` (`MOSI,SCK,CS_n,MISO`) | **Yes (basic)** — reuse `spi_mode0_ctrl.asm`; `cw_crc_lfsr` covers **both CRC-7 (`0x09`) & CRC-16/CCITT (`0x1021`)**! | **P5** (`OUT CRC, 8`) + **P13** host burst streaming for 512B sectors (4B FIFO too small for fast bursts without host pacing) |

> **Honest Highlight on 40 MHz vs 60 MHz:** Almost every protocol works cleanly at **both** 40 MHz and 60 MHz. The three real pressure points at 40 MHz are: **(1)** `10BASE-T` (only 4 clk/bit, ±25% half-bit quantization), **(2)** `UART 921.6k` (+8.5% error w/o fractional `clkdiv`), and **(3)** `WS2812B` if keeping the 60 MHz 15-tick firmware unchanged (+11.1% error unless retuned to 10 ticks/bit).

### 3.3 Concrete Firmware Sketch Ideas for Key Complex Protocols

- **USB LS Full Handshake / ACK Turnaround (`usb_ls_tx_rx.asm`):**  
  *v1.0:* SM0 runs TX (CRC-16 live via `OUT CRC, 1` interleaved with `OUT FE_TX, 1` using `Y` as byte scratch — fits in ~4–5 cyc/bit inside 40 cyc/bit @ 60 MHz or 26.7 cyc/bit @ 40 MHz), emits `CTRL FE_EOP`, pulses `IRQ 0` to wake SM1 RX. SM1 sits on `WAIT 1 FE RX_BYTE` (timeout via `X--` loop) to catch the ACK/NAK PID (`0xD2`/`0x5A`).  
  *v2:* With `OUT FE_TX, 8` + `OUT CRC, 8`, SM0 handles full SETUP/IN/OUT/DATA0/DATA1 state machine cleanly in 256×16 SRAM.
- **CAN 2.0B Arbitration & ACK Sketch (with v2 `BOTH_POL`):**  
  Use `od_en=1` on `uio[0]`. Transmit each bit via `OUT PINS, 1` (or `FE_TX` w/ `BOTH_POL=1`), wait sample point (75% of bit period), sample physical `uio_in[0]` via `JMP PIN`. If sent recessive (`1`) and sampled dominant (`0`) during the 11/29-bit ID field → **arbitration lost**, jump immediately to passive RX handler without corrupting the bus!
- **10BASE-T NLP Keepalive Sketch:**  
  Between frames, set a loop counting 16 ms (`960,000` clk @ 60 MHz = nested `SET X, 31` × delay loops with `clkdiv=299`), then pulse `TD+` high / `TD-` low for 100 ns (`6` clk @ 60 MHz / `4` clk @ 40 MHz). Add `P2` (`CRC_HI`) so the entire preamble + SFD + payload + 4-byte FCS runs autonomously from chip memory.

### 3.4 Novel Non-Standard, Reverse-Engineering & Jane Street-Aligned Uses
ChronoWire's orthogonal primitives unlock capabilities **no fixed-function peripheral** can offer:

1. **Programmable Hardware Protocol Fuzzer (`fault_mask` + `TS_SNAP`)** — *Already proven in `feat/flex-protocols-sprint:firmware/fault_fuzz_ts.asm` (45/64 words, zero jumper wires)!*  
   Host updates `CRC_WRITE FAULT_MASK` (`reg 0x05`) on the fly to inject deterministic single-bit, burst, or inverted CRC/LFSR faults into live traffic while **zero firmware reload** occurs. Combine with `LFSR_MODE=1` (`REG_CFG[8]`) to drive autonomous PRBS fuzz payloads directly into a DUT.
2. **Cycle-Accurate Timing-Glitch Injector** — Use SM0 as the golden bus master and SM1 triggered by `IRQ` (or `WAIT PIN`) to inject a **1-cycle (16.7 ns @ 60 MHz)** runt pulse, clock-stretch violation, or early `SE0` onto `uio` (via `od_en=1` wired-AND override or `SET PINS`). Ideal for testing target silicon brownout/CDC/parser robustness.
3. **Side-Channel Trigger Generator** — SM1 passively sniffs a differential or single-ended protocol (`fe_rx_en=1` or `IN PINS`), matches a target PID/byte/CRC value (`JMP X!=Y`), and raises a single-cycle rising edge on `uo_out[7]` to arm an oscilloscope or EM-probe capture right at the cryptographic/state-transition window (sub-20 ns jitter).
4. **Logic-Analyzer Edge-Delta Streamer** — On v1.0, SM1 executes `WAIT 1 FE EDGE` → `CTRL TS_SNAP` → `CTRL TS_RST` → `IN TS, 8` → `PUSH` (delta-T run-length encoding at 16.7 ns/tick @ 60 MHz, 25 ns/tick @ 40 MHz!). On v2, **Proposal P7** offloads this to a dedicated hardware edge-delta FIFO so sustained 10+ MHz bursts never drop edges.
5. **Hardware Watchdog / Silent Bus Monitor** — SM1 monitors `SCL`/`SDA`, `CAN`, or `USB D+/D-` in Hi-Z (`uio_oe=0`), verifying inter-frame gaps, max LOW hold time (SMBus 25 ms timeout), or illegal `SE0` duration (`se0_det` debounced ≥2 cycles). On violation, asserts `GLB_IRQ` or pulls a reset pin `uo_out[6]` low immediately without waiting for the RP2350 host.

---

## 4. Prioritized Action Plan to January 18, 2027 AoE (23 Days)

### Guiding Rule: Freeze RTL Early for Sign-Off
Every RTL change invalidates prior GLS, `test/fuzz`, `formal/`, and post-RCX GDS runs. Partition work strictly into **Safe Pre-Tapeout** vs **Post-Tapeout v2 / Next Shuttle**.

```mermaid
flowchart LR
    W1["Dec 26–31\nStabilize RTL & Audit Fixes\n(merge 12c7ca5 + BOTH_POL\n+ H1/M4 + _unused hooks)"] --> W2["Jan 1–6\nSRAM Decision Gate\n(1× 256×16 PDN/KLayout DRC\nvs stay 64×16 FF)"]
    W2 --> W3["Jan 7–13\nFull Verification & Sign-Off\n(cocotb + fuzz + formal +\nGLS + OpenSTA post-RCX)"]
    W3 --> W4["Jan 14–18 AoE\nFreeze, Docs, Demo Scripts\n& Final TT Submission"]
```

| Phase | Action Items | Verification Cost | Risk |
|---|---|---|---|
| **Phase 1: Safe Pre-Tapeout RTL** *(Dec 26–31)* | 1. Port `fix/audit-critical-high` (`12c7ca5`: C1–C4, H2, H5, H6, H9, M1, M3) onto the integration branch.<br>2. If keeping `feat/60mhz-timing` 2-stage pipeline, **fix `H1` (`ts_cnt`) and `M4` (in-flight exec)** first.<br>3. Add **P1 (`BOTH_POL` bit stuffing, ~20 cells)** and **P2 (`CRC_HI` + `fe_rx_bit` + `fe_dpll_unlock`, ~60 cells)** + **P12 (`imem_oob_q`, ~10 cells)**.<br>4. Merge `feat/flex-protocols-sprint` tests & update `usb_ls_tx_sketch.asm`/`eth_10baset_tx_sketch.asm` to match actual RTL (1-bit or `CRC_HI`). | **Low–Med:**<br>• `cocotb`: `test/test.py` + `test/flex/` (~10s) + new CAN `BOTH_POL` & `CRC_HI` tests<br>• `test/fuzz`: update ISS for `BOTH_POL`/`CRC_HI` & rerun differential fuzz<br>• `formal/`: extend `stuffer_roundtrip.sby` bind to `cw_front_end` (`BOTH_POL`), rerun all 9 CRC/FIFO specs (~2 min) | **Low** — tiny isolated logic deltas, off critical path |
| **Phase 2: SRAM Macro Go/No-Go Gate** *(Jan 1–6)* | Attempt **P4 (`RM_IHPSG13_1P_256x16_c2_bm_bist`)** hardening with vendored `Project.ExtendPowerStripes` + recomputed `PDN_VOFFSET` for 8×4 tile.<br>**Hard Go/No-Go Gate (Jan 6):** Only adopt if **(a)** KLayout DRC = 0 errors, **(b)** Netgen LVS clean, **(c)** IR-drop report clean, **(d)** slow-corner STA meets ≥ 40 MHz (ideally 60 MHz), and **(e)** GLS (`GATES=yes`) passes X-free. Otherwise fall back cleanly to FF 64×16 (already verified!). | **High:**<br>• Full LibreLane GDS flow + KLayout DRC + LVS + `analyze_power_grid`<br>• `cw_host_spi.sv` 1-cycle read change + `cocotb` regression<br>• `GATES=yes` GLS with PDK SRAM Verilog model | **Medium–High** — PDN/DRC iterations can burn days; time-box strictly! |
| **Phase 3: Final Sign-Off & Clock Closure** *(Jan 7–13)* | • Run full `cocotb` RTL + **post-PnR GLS (`GATES=yes`)**.<br>• Run full `test/fuzz` differential campaign + `formal/` suite.<br>• Run **post-RCX `.spef` OpenSTA** across all 3 corners (`slow`/`typ`/`fast`). If 60 MHz fails slow-corner post-RCX by a small margin, document **40 MHz guaranteed / 60 MHz typ** honestly rather than risking broken hold fixes.<br>• Sync `docs/architecture.md` with CSR `0x09`, real `IMEM_DEPTH`, and verified PPA/Fmax numbers. | **High:**<br>• Full GDS build, KLayout DRC, LVS, multi-corner STA, GLS (~1–3 hrs per run) | **Low** if RTL frozen by Jan 6 |
| **Phase 4: Submission Freeze** *(Jan 14–18 AoE)* | • Freeze RTL & GDS (zero functional commits after Jan 13).<br>• Finalize `docs/demo_board.md`, `tools/rp2350_loader.py` tests, `docs/info.md` datasheet, and judge-facing pitch summary. | **Low:**<br>• Docs/links sanity check + TT CI precheck green | **Very Low** |
| **Deferred to v2 / Future Shuttle** | **P5** (multi-bit `OUT FE_TX/CRC, 8`), **P6** (fractional `clkdiv`), **P7** (dedicated edge-timestamp FIFO), **P8** (2nd CRC engine), **P9** (Manchester preamble/idle timeout), **P10** (`JMP FE_EV`), **P11** (arb-loss HW), **P13** (SPI burst/error hardening), **P14** (2× SRAM macro). | High verification cost (major ISA/ISS/fuzz/formal/GLS rewrite) | **Too risky** for Jan 18 freeze |

---

## 5. Judge-Facing Standout Narrative Draft

Use these concise points in the README, `docs/info.md`, or final demo video to clearly differentiate ChronoWire from hardcoded peripherals and vanilla PIO clones:

- **Zero Hardcoded Protocols — True Composable Silicon:** Rather than stitching fixed UART/SPI/I2C blocks together or copying a bare RP2040 PIO, ChronoWire factors wire protocols into orthogonal mathematical primitives: a **barrel-threaded dual-context 16-bit sequencer** paired with a **programmable codec (`RAW`/`NRZI`/`Manchester`)**, **bit-stuffer**, **Q12.4 micro-DPLL**, **differential/open-drain drivers**, and a **1–32 bit GF(2) CRC/LFSR/PRBS engine**.
- **From 100 kHz I2C to 10 Mbps Ethernet & 1.5 Mbps USB on One Tiny Tile:** The exact same 24-pin, ~1.225 mm² die runs **18+ protocols** — verified end-to-end in full-chip `cocotb` simulations (including open-drain I2C with clock stretching, SPI with 10 ns pad delay, WS2812B, 1-Wire, SWD, JTAG, DMX512, I2S, DShot, HDLC/AX.25, **Low-Speed USB 1.5 Mbps loopback with live CRC-16**, and **10BASE-T Ethernet 10 Mbps Manchester loopback**) — without touching a single line of RTL.
- **Built-In "Second Life" as a Hardware Fuzzer & Protocol Sniffer:** Register-controlled `fault_mask` XOR injection, autonomous `LFSR_MODE`, internal loopback, and `TS_SNAP` cycle-accurate edge timestamping let the chip double as a **zero-wire hardware protocol fuzzer, glitch injector, and reverse-engineering probe** long after bring-up.
- **Silicon-Serious Engineering & Verification Rigor:** Zero-CDC oversampled Host SPI with full readback and **single-step hardware debug** (`CTRL[2]`), **SymbiYosys formal proofs** (k-induction on bit-stuffing and 8 split CRC specs that caught a real RTL reset/width-alignment bug!), **Verilator `-Wall` clean**, **RTL-vs-ISS differential fuzzing**, an **adversarial edge-case audit** fixing 10 real bugs, and a documented **IHP 256×16 SRAM macro upgrade path**.
- **Radical Honesty:** We publish exact measured slow/typ/fast corner limits (44.35 / 70.22 / 106.73 MHz), flag the RP2350 board's +92 ppm clock margin against IEEE 802.3's ±100 ppm tolerance, call out frozen-RTL limits like single-polarity CAN stuffing, and separate implemented silicon from v2 proposals.
