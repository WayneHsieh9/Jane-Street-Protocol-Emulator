# SRAM Upgrade Collateral (Draft — Not Active on `main`)

This directory holds **draft** LibreLane / OpenROAD configuration collateral for
upgrading ChronoWire's IMEM from the default `64x16` FF array (`src/cw_imem.sv`)
to the IHP SG13CMOS5L hard macro **`RM_IHPSG13_1P_256x16_c2_bm_bist`** (`256x16`).

See [docs/sram_upgrade.md](../docs/sram_upgrade.md) for the full architecture,
2-stage Fetch/Execute pipeline hazard analysis, port tie-offs, area trade-offs,
and Jane Street FAQ precheck checklist.

## Status: Draft — Items Required Before Hardening

These files were authored without direct access to the pinned `ttihp27a`
LibreLane container or `$PDK_ROOT/ihp-sg13cmos5l`. **Do not expect
`config_sram.json` or `pdn_cfg.tcl` to run unmodified on the first try.**

Before hardening:

1. **Vendor upstream PDN plugin scripts** from `TinyTapeout/ttihp-cmos5l-sram-example`:
   - `librelane_plugin_sram_pdn.py` (registers `Project.ExtendPowerStripes`)
   - `odb_stripes.py` (OpenDB script that extends/aligns Metal4 stripes across the SRAM macro's `VDD!` / `VDDARRAY!` / `VSS!` columns)
   - Wire into `config_sram.json` under `meta.substituting_steps` right after `OpenROAD.GeneratePDN`.
2. **Verify exact PDK macro views** under `$PDK_ROOT/ihp-sg13cmos5l/libs.ref/sg13cmos5l_sram/`:
   - Verilog model (`RM_IHPSG13_1P_256x16_c2_bm_bist.v`) — confirm exact port list, active polarities (`A_MEN`, `A_WEN`, `A_REN`, `A_BM`), `A_DLY` tie-off, and BIST pin widths.
   - LEF — confirm exact PG pin names (`VDD!`, `VDDARRAY!`, `VSS!`), macro size (`236.8 x 118.78 um`), Metal4 column pitch (`11.24 um`), and column width (`2.81 um`).
   - GDS & Liberty corners — replace placeholder `../pdk_verify/*` paths in `config_sram.json` with `pdk_dir::...` or resolved PDK paths accepted by your pinned LibreLane version.
3. **Verify LibreLane 3.1.x configuration keys:**
   - `PDN_VPITCH`, `PDN_VWIDTH`, `PDN_VSPACING`, `PDN_VOFFSET` (3.1.x) vs legacy `FP_PDN_*`.
   - `PDN_CFG` vs legacy `FP_PDN_CFG`.
   - Note that LibreLane does **not** auto-scale PDN pitch/offset by 4× for small blocks.
   - Recompute `PDN_VOFFSET` for the chosen macro X coordinate inside the **8×4 CMOS5L tile (`1724.16 x 710.64 um`)**. The `6.15 um` value in `config_sram.json` is from the `2x2` reference example.
4. **Verify env var names inside `pdn_cfg.tcl`** (`FP_PDN_*` vs `PDN_*` exported into OpenROAD).
5. **Update RTL pipeline first:** `cw_sm_barrel.sv` and `cw_host_spi.sv` must be updated for 1-cycle synchronous SRAM reads + single-port arbitration before switching `tt_um_wayne_protocol_emulator.sv` to `cw_imem_sram.sv`.
