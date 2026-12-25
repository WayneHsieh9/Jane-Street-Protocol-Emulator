# ChronoWire Formal Verification Collateral

This directory contains SymbiYosys (`.sby`) specifications and `ifdef FORMAL` SystemVerilog wrappers aligned with [docs/architecture.md](../docs/architecture.md) (v1.0) and [src/cw_pkg.sv](../src/cw_pkg.sv).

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

All `.sby` files avoid SVA sequence syntax so they run cleanly with Yosys native `read -formal -sv`. Note: `smtbmc bitwuzla` is significantly faster than `z3` for bit-vector FIFO proofs.

## Targets & Verified Status

| Spec | Wrapper | Engine | Status | Properties |
|---|---|---|---|---|
| `stuffer_roundtrip.sby` | `stuffer_roundtrip.sv` | `smtbmc z3` | **PASS** (`prove` k-induction in 1s, `cover` 5/5 traces in 2s) | Unbounded proof for both **USB (`N=6`, single-polarity)** and **CAN/HDLC (`N=5`, both-polarity, ISO 11898 chained stuffing)**: lockstep invariants, `destuff(stuff(x)) == x`, zero false `stuff_err`, wire run-length `<= N`, 1-cycle bounded stall |
| `fifo.sby` | `fifo_props.sv` | `smtbmc bitwuzla` | **PASS** (`bmc` depth 24 in 37s, `cover` 7/7 traces / 8 points in <1s) | Bound to `src/cw_fifo.sv`: reset empty (`rd_data==0`), `count` in `0..DEPTH`, `full`/`empty` consistency, full-depth shadow-queue FWFT data integrity, no corruption on overflow/underflow, boundary simultaneous push+pop, synchronous `clr` |
| `crc.sby` | `crc_props.sv` | `smtbmc z3` | **FAIL (real RTL corner-case found at step 4!)** | Bound to `src/cw_crc_lfsr.sv`: reset state, golden GF(2) state/result equivalence, 8x single-bit vs byte-feed equivalence, `FAULT_MASK` XOR linearity, RO register write-ignore (`0x06`/`0x07`), verified USB 2.0 CRC-5 vectors (`11'h000 -> 5'h02`, `11'h710 -> 5'h05`, `11'h100 -> 5'h07`, `11'h7FF -> 5'h08`) |

### Finding in `src/cw_crc_lfsr.sv` (Line 196)

Reproduce with:
```bash
sby -f formal/crc.sby bmc
```
Counterexample (4 cycles after reset):
1. Reset (`rst_n=0`) sets `cfg_width=32`, `init_reg=0`.
2. Write `REG_INIT = 32'h0000_0401`.
3. Assert `sm_rst=1` **simultaneously** with `reg_wr=1, reg_addr=REG_CFG, reg_wdata[5:0]=6'd1` (changing width `32 -> 1`).
4. `src/cw_crc_lfsr.sv:196` gives `sm_rst` priority over the `REG_CFG` width-change branch, so `state_msb` loads `init_msb` shifted with the **old** `shift_amt=0` (`32'h0000_0401`), leaving lower unused bits non-zero after `cfg_width` updates to `1`. Consequently `crc_raw = 32'h0000_0401 >> 31 = 0` while the expected masked seed is `1` (`crc_props.sv:231-232`).

Suggested RTL fix (when owner edits `src/cw_crc_lfsr.sv`): handle simultaneous `sm_rst` + `REG_CFG` width change using `wr_init_msb` (and consider `REG_INIT` simultaneous write priority too).

## Running

Invoke from the repository root:
```bash
sby -f formal/stuffer_roundtrip.sby
sby -f formal/fifo.sby bmc
sby -f formal/fifo.sby cover
sby -f formal/crc.sby bmc
```

## M5 Integration Checklist (Front-End & Host/CSR Protocol)

- [ ] Bind/compare `cw_front_end` stuffer/destuffer against `cw_ref_stuffer` / `cw_ref_destuffer` in `stuffer_roundtrip.sv`.
- [ ] Re-run `sby -f formal/crc.sby bmc` after fixing `sm_rst` + `REG_CFG` collision in `src/cw_crc_lfsr.sv`.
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
  - [ ] `CRC_WRITE` to `RESULT` (`0x06`) / `RAW_STATE` (`0x07`) is ignored (RO registers).
