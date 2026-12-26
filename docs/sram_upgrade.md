# IHP CMOS5L SRAM Macro Upgrade Guide (`RM_IHPSG13_1P_256x16_c2_bm_bist`)

**Status:** Research & Scaffold Only (default `main` build remains FF-based `64x16` via [cw_imem.sv](../src/cw_imem.sv))  
**Target Macro:** `RM_IHPSG13_1P_256x16_c2_bm_bist` (single-port `256 x 16`, column mux 2, bit-masking, BIST)  
**Target Tile Area:** Tiny Tapeout IHP SG13CMOS5L **8×4 tiles** (`1724.16 x 710.64 um`, ~1.225 mm²)  
**References:** `TinyTapeout/ttihp-cmos5l-sram-example`, Ken Pettit's IHP CMOS5L SRAM walkthrough, Jane Street Protocol Emulator FAQ

> [!IMPORTANT]
> This branch adds **opt-in** SRAM scaffolding ([sram_bb.v](../src/sram_bb.v), [cw_imem_sram.sv](../src/cw_imem_sram.sv), `sram/` draft configs) without altering `src/config.json`, `test/Makefile`, or default FF RTL. No hardening run has been executed in this workspace. Items requiring verification against the installed `ihp-sg13cmos5l` PDK are explicitly flagged below.

---

## 1. Macro Physical Specs & Area Savings

| Metric | Current `main` FF IMEM (`64x16`) | IHP SRAM Macro (`256x16`) | Delta |
|---|---|---|---|
| Capacity | 64 words × 16 b (1,024 b) | **256 words × 16 b (4,096 b)** | **4× IMEM capacity** |
| Read ports | 2× combinational (Host + SM0) | 1× synchronous (1-cycle latency, arbitrated) | Requires 2-stage pipeline + arbiter |
| Macro footprint | Distributed standard cells | **`236.8 x 118.78 um`** (~0.028 mm², ~2.3% of 8×4 tile) | Predictable compact block |
| Cell / FF impact | 1,024 FFs + read mux trees (~5.6K cells estimated for FF IMEM; whole chip measured at 3,267 FFs / 39,897 generic ABC cells in [verification.md](verification.md)) | **0 IMEM FFs** (only pipeline/arbiter regs: ~20–25 FFs) | Large routing & congestion relief |
| Macro orientation | N/A | `FS` (recommended, pins facing core) or `N` | Check pin edge vs routing channels |
| Address width | 6 b (`host_imem_addr[5:0]`, `barrel_imem_addr[5:0]`; `cw_pkg::IMEM_ADDR_W = 7`) | **8 b (`[7:0]`)** | Needs CSR widening or bank bit (see §1.1) |

### 1.1 Addressing All 256 Words
- `cw_host_spi.sv` already accepts an 8-bit address byte on `CMD_WRITE_IMEM` (`0x01`) and `CMD_READ_IMEM` (`0x02`).
- `cfg_wrap_top_q`, `cfg_wrap_bot_q`, and `cfg_jmp_base_q` in [tt_um_wayne_protocol_emulator.sv](../src/tt_um_wayne_protocol_emulator.sv) are currently **7-bit** (`[6:0]`).
- Two clean options to reach all 256 words:
  1. **Widen `IMEM_ADDR_W` to 8** and use bit `[7]` of `EXEC_WRAP` (`0x06`), `EXEC_WRAP2` (`0x07`), `JMP_BASE` (`0x08`) (all currently have bit `[7]` unused!) plus widen `SM0_PC`/`SM1_PC` readback to 8 bits. Zero CSR address map changes!
  2. Keep 7-bit SM PCs and add a 1-bit `imem_page` CSR per SM to select upper/lower 128-word banks.

Option 1 is cleaner and preserves single-flat-address-space semantics across `asm.py`, `iss.py`, and `cw_host_spi.sv`.

---

## 2. `RM_IHPSG13_1P_256x16_c2_bm_bist` Port Mapping & Tie-Offs

> [!WARNING]
> **Verify against installed PDK before tapeout:** inspect `$PDK_ROOT/ihp-sg13cmos5l/libs.ref/sg13cmos5l_sram/verilog/RM_IHPSG13_1P_256x16_c2_bm_bist.v`, `.lef`, and `.lib` for exact port ordering, active polarities, `A_BIST_*` widths, and PG pin names.

| Macro Pin | Dir | Width | Wrapper Connection (`cw_imem_sram.sv`) | Notes |
|---|---|---|---|---|
| `A_CLK` | In | 1 | `clk` | Rising-edge synchronous sampling |
| `A_MEN` | In | 1 | `host_req \|\| sm_req` | Master memory enable (verify polarity) |
| `A_WEN` | In | 1 | `host_req && host_wr` | Write enable (verify polarity) |
| `A_REN` | In | 1 | `(host_req && !host_wr) \|\| (!host_req && sm_req)` | Read enable (verify polarity) |
| `A_ADDR` | In | 8 | `host_req ? host_addr : sm_addr` | 256-word address |
| `A_DIN` | In | 16 | `host_wdata` | Write data (host only) |
| `A_BM` | In | 16 | `16'hFFFF` | Full-word writes (verify active-high mask) |
| `A_DLY` | In | 1 | `1'b1` | **Mandatory tie-high** delay trim input per IHP macro docs |
| `A_DOUT` | Out | 16 | `sram_dout` → `host_rdata` / `sm_rdata` | Registered 1-cycle synchronous read output |
| `A_BIST_CLK` | In | 1 | `1'b0` | Unused BIST tie-off |
| `A_BIST_EN` | In | 1 | `1'b0` | Selects normal functional port |
| `A_BIST_MEN` | In | 1 | `1'b0` | Unused BIST tie-off |
| `A_BIST_WEN` | In | 1 | `1'b0` | Unused BIST tie-off |
| `A_BIST_REN` | In | 1 | `1'b0` | Unused BIST tie-off |
| `A_BIST_ADDR` | In | 8 | `8'd0` | Unused BIST tie-off |
| `A_BIST_DIN` | In | 16 | `16'd0` | Unused BIST tie-off |
| `A_BIST_BM` | In | 16 | `16'd0` | Unused BIST tie-off |
| `VDD!` | PG | — | `VPWR` | Core supply, Metal4 column |
| `VDDARRAY!` | PG | — | `VPWR` | Bit-cell array supply, Metal4 column |
| `VSS!` | PG | — | `VGND` | Ground return, Metal4 column |

*Unverified extra pins:* double-check in the installed PDK `.v` whether any additional timing/assist pins exist in the exact `ttihp27a` snapshot.

---

## 3. Required 2-Stage Fetch/Execute Pipeline & Hazard Analysis

The current [cw_sm_barrel.sv](../src/cw_sm_barrel.sv) assumes **zero-latency combinational reads**: it drives `imem_addr = act_sm ? ctx1_q.pc : ctx0_q.pc`, feeds `imem_rdata` directly into `cw_sm_exec`, and commits `ctx0_q`/`ctx1_q` on the same posedge.

Replacing `cw_imem` with the **1-port, 1-cycle synchronous** `RM_IHPSG13_1P_256x16_c2_bm_bist` requires splitting execution into **Stage F (Fetch)** and **Stage E (Execute)**:

```mermaid
flowchart LR
    subgraph F["Stage F (Cycle t)"]
      ARB["Arbiter\n(Host > SM Wheel)"] --> SRAM["RM_IHPSG13_1P_256x16\n(1-cycle sync read)"]
    end
    subgraph E["Stage E (Cycle t+1)"]
      IR["Per-SM IR / Valid\n(+ ir_hold_q on stall/delay)"] --> EXEC["Shared cw_sm_exec\n(combinational)"]
      EXEC --> CTX["Commit ctx0_q / ctx1_q\n& side effects"]
    end
    SRAM -->|"A_DOUT (1 cyc)"| IR
    CTX -.->|"next PC / redirect"| ARB
```

### 3.1 Hazard Analysis Across Execution Modes

| Execution Pattern | Hazard Type | Behavior With 2-Stage Pipeline | Throughput / Timing Impact |
|---|---|---|---|
| **Alternating 2-SM barrel** (`wheel_cfg = 4'b1010`, both `clkdiv = 0`: `SM0, SM1, SM0, SM1`) | Control (`JMP`, `OUT PC`), `WAIT` stall, `SET JMP_BASE_LO` | Cycle `t`: **F** fetches `SM0.pc`, **E** executes `SM1` (from cycle `t-1`). Cycle `t+1`: **F** fetches `SM1.pc` (already updated in cycle `t`!), **E** executes `SM0`. Every redirect/stall resolves **1 full cycle before** the same SM fetches again. | **0 bubbles, 0 stalls.** Full alternating throughput (30/30 MHz @ 60 MHz clk; 20/20 MHz @ 40 MHz clk). |
| **Single active SM** (`auto_skip = 1`, `clkdiv = 0`: `SM0, SM0, SM0, ...`) | Control hazard (`JMP` taken, `OUT PC`) | Stage F speculatively fetches sequential fall-through `pc_seq = (pc == wrap_top) ? wrap_bot : pc + 1`. When Stage E takes a branch, flush Stage F's in-flight word (`f_valid_q <= 0`) and re-fetch target PC. | **1-cycle bubble** on taken branch (2 cycles total); **1 inst/cycle** on straight-line code! |
| **Single active SM** (`WAIT` stall or `delay_cnt != 0`) | Re-fetch / wasted SRAM toggle | Latch the stalled instruction in `ir_hold_q[sm]` and hold `ir_hold_valid_q[sm]`. Stage F does **not** need to re-read SRAM while `stall` or `delay_cnt != 0`. | **0 extra bubbles on unstall** if `pc_seq` was pre-fetched, and lower dynamic SRAM power. |
| **Asymmetric wheel** (e.g., `wheel_cfg = 4'b1000`, 75/25: `SM0, SM0, SM0, SM1`) | Mixed transitions | `SM0 -> SM1` and `SM1 -> SM0` transitions are **bubble-free**; consecutive `SM0 -> SM0` transitions use the single-SM speculative fetch + 1-cycle taken-branch flush rule above. | Minimal penalty (only on taken branches during consecutive same-SM slots). |
| **Non-zero `clkdiv >= 1`** | Timing alignment | Issue Stage F **1 cycle before** `clkdiv_cnt == 0` (`clkdiv_cnt == 1` prefetch, or absorb 1 cycle in `clkdiv_cnt` reload) so the instruction executes on the exact target baud/SCK cycle! | **Exact** clock-divided baud/SCK timing preserved. |
| **Host `WRITE_IMEM` / `READ_IMEM` (1P structural hazard)** | Single-port collision | Host gets priority (`host_gnt`). Any blocked SM fetch suppresses `sm_gnt` (`f_valid_q` unchanged / retry next cycle). On `host_wr`, invalidate any prefetched IR matching `host_addr` (or invalidate both IR slots for 1 cycle). | Safe even while SMs run; normally host writes IMEM while SMs are halted (`en == 2'b00`). |
| **`fe_rx_byte_pend_q` / `fe_rx_bit_pend_q` clearing** | Early clear | Clear pending FE RX pulse flags only on **Stage E commit** (`sel0_ex` / `sel1_ex`), never on Stage F issue. | Prevents dropped or double-read RX events. |

### 3.2 `cw_host_spi.sv` Read Timing Adjustment
In [cw_host_spi.sv](../src/cw_host_spi.sv), `CMD_READ_IMEM` currently asserts `imem_addr` and `prep_rd_q` on the 8th `sck_rise`, then latches `imem_rdata` on the **very next `clk` cycle**. With a 1-cycle synchronous SRAM:
- Drive a 1-cycle `imem_rd_req` pulse on the 8th `sck_rise` (holding `imem_addr`).
- Latch `word_buf_q[15:0] <= host_rdata` and shift out on `host_rvalid` (1 extra `clk` cycle — trivial since max host SCK ≤ 12 MHz gives ≥ 5 `clk` cycles per SCK bit, or ≥ 3.3 @ 40 MHz).
- Gate `shift_out_q` load on `host_rvalid` so fast-SCK edge cases never sample stale `A_DOUT`.

### 3.3 Subtle Bring-Up Benefit: Critical Path Split
Today's combinational path runs `pc_q -> FF IMEM 64:1 mux -> cw_sm_exec -> next_ctx_d / pin_out_q`. Splitting into Fetch (SRAM registered output) and Execute (`ir_q -> cw_sm_exec -> ctx_q`) **removes the IMEM read mux from the execute critical path**, helping recover slow-corner STA headroom toward the 60 MHz RP2350 target. *(Must be verified via post-route OpenSTA against `RM_IHPSG13_1P_256x16_c2_bm_bist`'s slow-corner `clk-to-Q`!)*

---

## 4. Power Distribution Network (PDN) & Hardening Approach

Key facts from `TinyTapeout/ttihp-cmos5l-sram-example` and Ken Pettit's walkthrough:

1. **Column Alignment:** The SRAM macro exposes vertical Metal4 power columns (`VDD!`, `VDDARRAY!`, `VSS!`) on an **`11.24 um` pitch** (`2.81 um` column width).
2. **PDN Grid Parameters (LibreLane 3.1.0 `PDN_*` vs legacy `FP_PDN_*`):**
   - `PDN_VPITCH`: `44.96` (`4 x 11.24 um`)
   - `PDN_VWIDTH`: `2.1` (fits inside `2.81 um` power column)
   - `PDN_VSPACING`: `3.52`
   - `PDN_VOFFSET`: `6.15` *(from the 2×2 reference — **MUST be recomputed** for our 8×4 macro X placement!)*
   - Note: LibreLane **does not** auto-scale PDN pitch/offset by 4× for smaller designs.
3. **Custom LibreLane Step:**
   - Standard `OpenROAD.GeneratePDN` cuts vertical Metal4 stripes around hard macros.
   - `sram/pdn_cfg.tcl` omits default per-macro cutting, and `Project.ExtendPowerStripes` (from `librelane_plugin_sram_pdn.py` + `odb_stripes.py` in `ttihp-cmos5l-sram-example`, hooked via `meta.substituting_steps` right after `OpenROAD.GeneratePDN`) extends and aligns Metal4 stripes across the macro's power columns.
4. **Draft Config Flags:** See [sram/config_sram.json](../sram/config_sram.json) and [sram/pdn_cfg.tcl](../sram/pdn_cfg.tcl).

---

## 5. Precheck & Sign-Off Checklist (Jane Street FAQ)

- [ ] **Magic DRC (`RUN_MAGIC_DRC: 0`):** Internal overlap markers reported by Magic *inside* the SRAM macro are expected and non-fatal per the Jane Street FAQ. Confirm **zero** Magic DRC issues outside the macro boundary if running Magic manually.
- [ ] **KLayout DRC (`RUN_KLAYOUT_DRC: 1`):** **Mandatory** shuttle sign-off check. Final SRAM GDS must pass KLayout DRC cleanly with zero violations.
- [ ] **PDN Violations & Illegal Overlaps (`ERROR_ON_PDN_VIOLATIONS: 0`, `ERROR_ON_ILLEGAL_OVERLAPS: 0`):** Only relax these to bypass known macro-internal false positives — manually inspect OpenROAD PDN logs and layout to confirm **no** floating/disconnected stripes or shorts exist anywhere in top-level logic or macro power columns.
- [ ] **LVS Clean:** Netgen LVS must pass cleanly against the macro CDL/SPICE view, confirming `VDD!`, `VDDARRAY!`, and `VSS!` all tie to the correct `VPWR`/`VGND` nets with zero opens or shorts.
- [ ] **IR-Drop Report:** Inspect OpenROAD `analyze_power_grid` report across both `VPWR` and `VGND` — verify continuous power shapes across the macro columns and acceptable worst-case drop at the slow corner (`1.08 V–1.20 V` nominal supply constraints).
- [ ] **Power-Pin Precheck:** Ensure Tiny Tapeout precheck verifies power pin connectivity and LEF-to-GDS alignment after `ExtendPowerStripes`.
- [ ] **Gate-Level Simulation (`GATES=yes`):** Run cocotb GLS using the PDK's behavioral Verilog model for `RM_IHPSG13_1P_256x16_c2_bm_bist` (confirm X-free behavior after host initializes IMEM, since SRAM arrays do not reset).
- [ ] **Slow-Corner STA:** Verify setup/hold across `nom_slow_1p08V_125C`, `nom_typ_1p20V_25C`, and `nom_fast_1p32V_m40C` corners including SRAM `clk-to-Q` and `setup` arcs.
- [ ] **Exact PDK Verification Items:** Check `sram/README.md` items (port polarities, `A_DLY`, `A_BIST_*`, `MACROS` schema, `PDN_*` vs `FP_PDN_*`, `PDN_VOFFSET` for 8×4 macro coordinates, and vendored `librelane_plugin_sram_pdn.py` / `odb_stripes.py`).
