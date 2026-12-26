# ChronoWire Adversarial Edge-Case Audit

This document tracks the findings from the read-only adversarial audit performed against the `4bb5e90` baseline (40 MHz tapeout baseline + `fe_out_dp` single-ended TX fix) and the parallel `feat/60mhz-timing` branch (`3d26643`).

## Fixed on `fix/audit-critical-high`

| ID | Severity | File | Bug | Fix | Verification |
|----|----------|------|-----|-----|--------------|
| **C1** | Critical | `cw_sm_exec.sv`, `cw_sm_barrel.sv` | `fe_rx_byte_pend_q` / `fe_rx_bit_pend_q` were cleared on *any* slot execution (and cross-cleared), so `WAIT 1 FE RX_BYTE` could hang forever if the pulse arrived during a non-WAIT instruction or delay. | Added `fe_ev_consume[7:0]` from `cw_sm_exec` (asserted only on satisfied `WAIT 1 FE` or unstalled `IN FE_RX`). Pending latches hold until explicitly consumed, preserving simultaneous new pulses. | `test_audit_fe_event_latch_and_rx_hold` |
| **C2** | Critical | `tt_um_wayne_protocol_emulator.sv` | Internal loopback (`GLB_CTRL[4]/[5]`) read `out_bus_q` (missing FE TX overlay), always returned `0` for `od_en=1` pins, and did not loop `D−` when `diff_en=1`. | Sourced loopback from `out_bus_drv`, resolved `od_en` release (`!uio_oe_drv`) to `1`, and mirrored `D−` (`lp+1`) for differential `uio` pairs (`lp < 7`). | `test_audit_internal_loopback_fe_od_diff` |
| **C3** | Critical | `cw_front_end.sv` | A 1-cycle `D+`/`D−` transition skew asserted `se0_det=1`, aborting an active RX packet and firing a spurious `rx_eop`. | Added 1-bit `se0_prev_q` debounce (`se0_det = se0_raw & se0_prev_q`), requiring 2 consecutive SE0 cycles to abort RX or fire `rx_eop`. | `test_audit_se0_skew_reject` |
| **C4** | Critical | `cw_front_end.sv` | Manchester `rx_manch_first` false-start recovery committed a phantom `rx_bit_valid=1, rx_bit=0` on the leading edge of a `'1'` bit, corrupting `rx_stuff_cnt` / `stuff_err` and skipping `rx_bit_valid` on the true mid-bit. | Added `rx_manch_pend_q` and `rx_manch_bit0_q` to defer bit-0 commit until `0.75T` (`manch_win_min`) or false-start recovery, emitting `rx_bit_valid` exactly once. | `test_audit_manch_false_start_and_stuff` + `test_eth_10baset_fe_loopback` |
| **H2** | High | `cw_front_end.sv` | `rx_byte` had no holding register, so the first bit of the next byte shifted in and overwrote an unread byte. | Split into 7-bit internal shift register `rx_byte_shift_q` and holding register `rx_byte` latched only when `rx_bit_cnt == 3'd7`. | `test_audit_fe_event_latch_and_rx_hold` |
| **H5** | High | `cw_sm_exec.sv`, `cw_sm_barrel.sv` | 1-cycle `fe_rx_eop` (`[7]`) and `edge_det` (`[3]`) pulses were not latched across non-WAIT cycles or TDM waits. | Added `fe_eop_pend_q` and `fe_edge_pend_q` with the same `fe_ev_consume`-gated clear policy as C1. | `test_audit_fe_event_latch_and_rx_hold` |
| **H6** | High | `cw_host_spi.sv`, `tt_um_wayne_protocol_emulator.sv` | `CMD_PULL_RX` armed `rx_pop_armed_q` even when the RX FIFO was empty; a concurrent SM push before dummy bit 0 got discarded while returning `0x00`. | Added `rx_empty` port to `cw_host_spi`, returning `8'h00` explicitly and arming `rx_pop_armed_q <= !rx_empty`. | `test_audit_pull_rx_empty_race_and_irq_rw1c` |
| **H9** | High | `tt_um_wayne_protocol_emulator.sv` | `diff_en=1, fe_out_pin=15` wrapped `p1 = 15 + 1 = 0` onto `uio[0]`. | Guarded `out_bus_drv[p1]` / `uio_oe_drv[p1]` with `if (p0 < 4'd15)`. *(Note: `diff_en=1, fe_out_pin=7` maps `D−` to `uo_out[0]`, shared with `host_miso` when CS is low.)* | `test_audit_internal_loopback_fe_od_diff` |
| **M1** | Medium | `tt_um_wayne_protocol_emulator.sv` | Host RW1C write to `GLB_IRQ` (`0x03`) dropped simultaneous `sm_irq_clr[0]/[1]` pulses. | Changed clear mask on `8'h03` write to `~(host_csr_wdata \| sm_irq_clr[0] \| sm_irq_clr[1])`. | `test_audit_pull_rx_empty_race_and_irq_rw1c` |
| **M3** | Medium | `cw_sm_barrel.sv` | `ts_cnt` stopped incrementing when `en[s] && clkdiv_cnt == 0 && !sel_s` (waiting on a TDM slot). | Incremented `ts_cnt` on every cycle `en[s]` is high (even during TDM arbitration waits). | `test_audit_ts_cnt_tdm_wait` |
| **H1** | High | `cw_sm_barrel.sv` | In the 2-stage pipeline (`feat/60mhz-timing`), `ts_cnt` dropped 1 cycle on every Fetch cycle. | Removed `&& !clkdiv_zero_q[s]` guard so `ts_cnt` ticks on every cycle `en[s]` is high. | `test_audit_ts_cnt_tdm_wait` |
| **M4** | Medium | `cw_sm_barrel.sv` | In the 2-stage pipeline (`feat/60mhz-timing`), clearing `en[s]` still executed 1 in-flight instruction already fetched into `ir_q`. | Added `exec_is_step_q` and gated `exec_valid = exec_valid_q && (exec_is_step_q \|\| en[act_sm_q])`, squashing halted run instructions while preserving single-step. | `test_single_step_debug` + review |

## Fixed on `fix/audit-deferred-post-merge`

| ID | Severity | File | Bug | Fix | Verification |
|----|----------|------|-----|-----|--------------|
| **M13** | Medium | `cw_front_end.sv` | Interaction of **C3** (2-cycle SE0 debounce) + **C4** (Manchester false-start recovery): a 1-cycle `D+`/`D-` skew on the initial differential edge asserted `edge_det` on consecutive cycles (`rx_phase == 0x10`), falsely triggering recovery and emitting a phantom bit. | Guarded both combinational and sequential `rx_manch_first` false-start recovery branches with `(rx_phase >= 17'h00020)`. | `test_audit_manch_skew_reject` + `test_eth_10baset_fe_loopback` |
| **M14** | Medium | `cw_sm_barrel.sv` | `CTRL CLR_ERR` reset `cw_front_end` RX state (**H4**), leaving stale latched pulses in `fe_rx_bit_pend_q` / `fe_rx_byte_pend_q` / `fe_edge_pend_q` / `fe_eop_pend_q` that could immediately satisfy the next frame's `WAIT 1 FE`. | Cleared the owning SM's four `fe_*_pend_q` latches on `sel_s && ex_fe_clr_err` (same gate as `ex_fe_ev_consume`, no critical-path impact). | `test_audit_clr_err_clears_fe_pend` |
| **L1** | Low | `cw_sm_barrel.sv` | A queued `pend_step_q[s]` latched while halted (`en[s]=0`) remained set if the SM transitioned into run mode (`en[s]=1`) and later halted before its first fetch, causing an unexpected single-step. | Cleared `pend_step_q[s]` whenever `en[s]` is high. | `test_single_step_debug` + `test_diff_fuzz_random` |
| **SIM-1** | Tooling | `sim/iss.py`, `test/fuzz/test_diff_fuzz.py` | Differential fuzzing failed against the merged 2-stage Fetch/Execute `cw_sm_barrel` pipeline because `ChronoWireISS` only modeled 1-stage execution. | Added opt-in `pipeline_2stage=True` to `ChronoWireISS` (default `False` keeps all 52 unit tests unchanged) and switched `test_diff_fuzz.py` to `ChronoWireISS(pipeline_2stage=True)`. | `test/fuzz`: 100/100 (seed=1337, 4,000 cyc) + 300/300 (seed=2026, 18,000 cyc) |

## Deferred / Open Findings

### Deferred Low-Risk / Documented Constraints
- **H3 (`cw_front_end.sv`):** Single-ended `RAW`/`NRZI` `rx_active` does not return to idle after long line silence. (Firmware can toggle `fe_rx_en` or issue `CTRL CLR_ERR` between frames.)
- **H4 (`cw_front_end.sv`):** `CTRL CLR_ERR` also resets active RX state (and `soft_rst_pulse` shares `clr_err`). Post-merge **M14** now also clears `fe_*_pend_q` on `CTRL CLR_ERR` so inter-frame reset discards stale event latches cleanly.
- **H7 (`cw_crc_lfsr.sv`):** Host CSR write silently drops a concurrent `sm_bit_valid` cycle only for conflicting `state_msb` writes (`REG_INIT`, width-changing `REG_CFG`, `REG_DATA_IN`); non-conflicting config writes (`REG_XOROUT`, `REG_FAULT_MASK`, same-width `REG_CFG`) still allow `sm_bit_valid`. (Configure CRC while SM is idle.)
- **H8 (`tt_um_wayne_protocol_emulator.sv`):** On the default 64×16 FF build, IMEM addresses `64..127` alias onto `0..63`. (Resolved automatically by the 256×16 SRAM macro upgrade; checked by `tools/asm.py --check`.)
- **H10 (`tt_um_wayne_protocol_emulator.sv`):** External protocol pins (`uio_in`, `ui_in[7:5]`) have 0/1-FF sync into the core domain (trade-off for 1-cycle latency on synchronous protocols like SPI/I2C; `cw_front_end` registers `rx_dp_q`/`rx_dm_q` once).
- **H11 (`cw_imem.sv`):** `RESET_MEM=0` leaves unwritten IMEM locations `X` in simulation (always load full program image before running).
- **M2:** `soft_rst` leaves `glb_irq_q`, CRC registers, and `cfg_fe_tx_en_q` unchanged (intended for warm SM restart without wiping config).
- **M6–M12:** `wrap_top < wrap_bot` wraps past top (matches RP2040/RP2350 PIO semantics); `in_right` autopush assumes `push_thresh == 8` (for `<8`, bits are MSB-justified in `new_isr[15:8]`); `OUT FE_TX/CRC, N>1` uses bit `[0]` only; `fe_period` `0x0011..0x001F` clamps half-period to `0x0010` in Manchester (2 clk/bit physical minimum); `tx_eop` forces differential SE0 (`{D+, D-} = 00`) regardless of `inv_tx` (USB-compliant for FS and LS; post-SE0 idle J respects `inv_tx`); `CMD_CRC_WRITE` `DATA_IN` takes 4 bytes (BE word, feeding `[7:0]`); `PUSH_TX` overflow is unflagged (`GLB_STATUS`/`FE_STATUS` have no free bits).

## Verified Clean
- `cw_fifo.sv` (pointers, full/empty, simultaneous push/pop)
- `fe_out_dp` single-ended/OD mux fix (`d683259`)
- `cw_sm_exec.sv` pin wrapping, single-step, `SET JMP_BASE_LO`, `IRQ SET+WAIT`
- Single-issue mutual exclusion across SM0/SM1
- `cw_crc_lfsr.sv` widths 1..32 and LFSR mode
