# ChronoWire Formal Verification Collateral

This directory contains SymbiYosys (`.sby`) specifications and `` `ifdef FORMAL `` SystemVerilog wrappers aligned with [docs/architecture.md](../docs/architecture.md) (v1.0) and [src/cw_pkg.sv](../src/cw_pkg.sv).

## Environment Setup

```bash
source ~/oss-cad-suite/environment
```

Verified available tools in `~/oss-cad-suite/bin`:
- `sby` (SymbiYosys v0.72)
- `yosys` (0.72+113)
- `yosys-smtbmc`
- SMT solvers: `z3`, `bitwuzla`, `boolector`, `yices` / `yices-smt2`, `cvc5`, `cvc4`
- Model checkers: `pono`, `btormc`, `avy` / `avybmc`

All `.sby` files avoid SVA sequence syntax so they run cleanly with Yosys native `read -formal -sv`. Note: `smtbmc bitwuzla` is significantly faster than `z3` for bit-vector FIFO and CRC proofs.

## Targets & Verified Status

All runtimes below are exact `Elapsed clock time` values measured from `sby` logs on commit `581f321` (with `src/cw_crc_lfsr.sv` unmodified).

| Spec | Wrapper | Engine | Tasks & Runtime | Status | Properties |
|---|---|---|---|---|---|
| `stuffer_roundtrip.sby` | `stuffer_roundtrip.sv` | `smtbmc z3` | `prove` (k-induction d=12): **0s**<br>`cover` (d=20): **0s** (6 points) | **PASS** | Unbounded proof for both **USB (`N=6`, single-polarity)** and **CAN/HDLC (`N=5`, both-polarity, ISO 11898 chained stuffing)**: lockstep invariants, `destuff(stuff(x)) == x`, zero false `stuff_err`, wire run-length `<= N`, 1-cycle bounded stall |
| `fifo.sby` | `fifo_props.sv` | `smtbmc bitwuzla` | `bmc` (d=24): **35s**<br>`cover` (d=24): **0s** (8 points) | **PASS** | Bound to `src/cw_fifo.sv`: reset empty (`rd_data==0`), `count` in `0..DEPTH`, `full`/`empty` consistency, full-depth shadow-queue FWFT data integrity, no corruption on overflow/underflow, boundary simultaneous push+pop, synchronous `clr` |
| `crc_induct.sby` | `crc_induct_props.sv` | `smtbmc bitwuzla` | `prove` (k-induction d=4): **0s**<br>`cover` (d=6): **0s** (3 points) | **PASS** | Unbounded black-box invariants on `src/cw_crc_lfsr.sv`: reset defaults, `REG_DATA_IN` reads `0`, `REG_RESULT`/`REG_RAW_STATE` readback, `REG_CFG[31:9]==0`, RO write-ignore (`0x06`/`0x07`), `POLY`/`XOROUT`/`FAULT_MASK` non-interference with `crc_raw`, idle hold, next-cycle CSR commit visibility |
| `crc_csr.sby` | `crc_csr_props.sv` | `smtbmc bitwuzla` | `bmc` (d=10): **21s**<br>`cover` (d=10): **0s** (6 points) | **PASS** | All 8 CSR readbacks, width clamping (`0`/`>32 -> 32`), RO write-ignore (`0x06`/`0x07`), same-effective-width `REG_CFG` state preservation, simultaneous `sm_rst` + `REG_CFG` (including `32 -> 1` regression witness), simultaneous `sm_rst` + `REG_INIT`, override priority over `sm_bit_valid` |
| `crc_bit_equiv.sby` | `crc_bit_props.sv` | `smtbmc bitwuzla` | `bmc` (d=8): **18s**<br>`cover` (d=10): **0s** (4 points) | **PASS** | Golden GF(2) single-bit step, wire-permutation vs naive `ref_bits` equivalence (`(* anyconst *)`), `ref_out`, autonomous `lfsr_mode` (ignores `sm_bit`), `crc_raw`/`crc_result` across all widths `1..32` and all 32-bit polynomials |
| `crc_byte_equiv.sby` | `crc_byte_props.sv` | `smtbmc bitwuzla` | `bmc` (d=17): **0s**<br>`cover` (d=17): **1s** (5 points) | **PASS** | Universal RTL-vs-RTL compositional miter (`(* anyconst *)` CSRs + `sym_init`): proves `REG_DATA_IN` (1-cycle byte feed) == 8x `sm_bit_valid` across all reachable states, widths `1..32`, polynomials, modes, and bytes; also proves `REG_DATA_IN` beats `sm_bit_valid`, `sm_rst` beats `REG_DATA_IN`, `REG_INIT`/width-change `REG_CFG` beat `sm_bit_valid`, and same-width `REG_CFG` allows `sm_bit_valid` |
| `crc_fault_mask.sby` | `crc_fault_props.sv` | `smtbmc bitwuzla` | `bmc` (d=12): **0s**<br>`cover` (d=12): **0s** (3 points) | **PASS** | Universal two-DUT miter: proves `fault_raw == clean_raw` and `(fault_res ^ clean_res) == (fault_mask & width_mask)` across all states, widths `1..32`, modes, and fault masks — including active `REG_DATA_IN`, `sm_bit_valid`, `sm_rst`, overwrite delta, and restore-to-zero |
| `crc_usb5.sby` | `crc_usb5_props.sv` | `smtbmc bitwuzla` | `bmc` (d=20): **0s**<br>`cover` (d=20): **1s** (1 point) | **PASS** | Drives verified USB 2.0 CRC-5 vectors directly through `src/cw_crc_lfsr.sv` (`width=5`, `poly=0x05`, `init=0x1F`, `xorout=0x1F`, `ref=1`): `11'h000 -> 5'h02`, `11'h710 -> 5'h05` (both 11x bit feed and 1x `REG_DATA_IN` byte + 3x bit feed), `11'h100 -> 5'h07`, `11'h7FF -> 5'h08`, plus `REG_RESULT`/`REG_RAW_STATE` readbacks |
| `crc.sby` | `crc_props.sv` | `smtbmc bitwuzla` | `bmc` (d=6): **60s**<br>`cover` (d=6): **0s** (2 points) | **PASS** | Bounded end-to-end smoke/regression spec combining `REG_DATA_IN`, `sm_bit_valid`, CSRs, `sm_rst` collisions, `FAULT_MASK`, and RO writes (full depth-16 symbolic unrolling split into the focused targets above) |

> **Note on `src/cw_crc_lfsr.sv`:** The previously reported simultaneous `sm_rst` + `REG_CFG` width-change bug (old line 196) is already fixed on `main` (`581f321`) by aligning `state_msb` with `wr_init_msb`. Both `crc_csr.sby` (including an explicit `32 -> 1` with `init=32'h0000_0401` cover witness) and `crc.sby` pass cleanly.

> **Note on `async2sync` depth:** In Yosys `prep`, `always @(posedge clk)` assertions and covers on a step-counter wrapper (`crc_byte_props.sv`, `crc_fault_props.sv`, `crc_usb5_props.sv`) are evaluated one cycle after the guarded `step == K` cycle; each `.sby` depth is sized so `cover` explicitly proves the final assertion cycle is reached (non-vacuous).

## Running

Invoke from the repository root:
```bash
source ~/oss-cad-suite/environment

sby -f formal/stuffer_roundtrip.sby
sby -f formal/fifo.sby bmc
sby -f formal/fifo.sby cover

# Split CRC formal suite (fast focused targets)
sby -f formal/crc_induct.sby
sby -f formal/crc_csr.sby
sby -f formal/crc_bit_equiv.sby
sby -f formal/crc_byte_equiv.sby
sby -f formal/crc_fault_mask.sby
sby -f formal/crc_usb5.sby

# Bounded CRC smoke/regression spec
sby -f formal/crc.sby
```

## M5 Integration Checklist (Front-End & Host/CSR Protocol)

- [ ] Bind/compare `cw_front_end` stuffer/destuffer against `cw_ref_stuffer` / `cw_ref_destuffer` in `stuffer_roundtrip.sv`.
- [x] Split `formal/crc.sby` into fast focused bounded + inductive targets and verify `sm_rst` + `REG_CFG`/`REG_INIT` collision fix in `src/cw_crc_lfsr.sv`.
- [ ] Host SPI slave (`cw_host_spi.sv`):
  - [ ] No spurious register writes while `host_cs_n == 1`.
  - [ ] All CSR/IMEM writes commit strictly once per byte/word frame.
  - [ ] `uo_out[0]` switches to `host_miso` whenever `host_cs_n == 0` and restores `out_bus[8]` when `host_cs_n == 1`.
  - [ ] `rst_n == 0` forces `uio_oe == 8'h00` and `uo_out == 8'h00`.
- [ ] CSR & SM invariants:
  - [ ] `GLB_STATUS` flags (`tx_full`, `tx_empty`, `rx_full`, `rx_empty`) match FIFO outputs.
  - [ ] `GLB_IRQ` RW1C clears only written `1` bits.
  - [ ] Per-SM `pc` wraps cleanly within `[wrap_bot, wrap_top]`.
  - [ ] `od_en == 1` guarantees `uio_out[pin] == 1'b0` whenever `uio_oe[pin] == 1'b1` (never drives push-pull HIGH).
  - [x] `CRC_WRITE` to `RESULT` (`0x06`) / `RAW_STATE` (`0x07`) is ignored (RO registers) — proved in `crc_induct.sby` and `crc_csr.sby`.
