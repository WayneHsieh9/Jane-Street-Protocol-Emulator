# DRAFT pdn_cfg.tcl for RM_IHPSG13_1P_256x16_c2_bm_bist on IHP SG13CMOS5L
#
# STATUS: DRAFT / UNVERIFIED — DO NOT RUN UNMODIFIED WITHOUT DIFFING AGAINST
#   1. The default OpenROAD PDN script inside the pinned ttihp27a LibreLane version
#   2. TinyTapeout/ttihp-cmos5l-sram-example/src/pdn_cfg.tcl
#
# Why a custom pdn_cfg.tcl is required:
#   - On IHP SG13CMOS5L, the SRAM macro exposes vertical Metal4 power columns
#     (VDD!, VDDARRAY!, VSS!) on an 11.24 um column pitch (2.81 um column width).
#   - Standard OpenROAD.GeneratePDN macro rules cut vertical Metal4 stripes around
#     hard macros, which can leave SRAM power columns unconnected or fail the
#     Tiny Tapeout power-pin precheck.
#   - Following Ken Pettit's ttihp-cmos5l-sram-example approach:
#       1) Keep standard-cell followpin + top-level Metal4 vertical stripes aligned
#          to VPITCH=44.96 um (4 x 11.24 um), VWIDTH=2.1 um, VSPACING=3.52 um.
#       2) Suppress default per-macro grid/halo cutting for the SRAM macro.
#       3) Run Project.ExtendPowerStripes (librelane_plugin_sram_pdn.py +
#          odb_stripes.py) immediately after OpenROAD.GeneratePDN to extend and
#          align Metal4 stripes directly across the SRAM power columns.

source $::env(SCRIPTS_DIR)/openroad/common/set_global_connections.tcl
set_global_connections

# Standard cell power grid (verify env var names in LibreLane 3.1.0!)
# NOTE: Confirm exact layer names (Metal1 / Metal4) and pin names
# (VDD! / VDDARRAY! / VSS!) against $PDK_ROOT/ihp-sg13cmos5l LEF files.
set secondary []
foreach vdd $::env(VDD_NETS) gnd $::env(GND_NETS) {
    if { $vdd != $::env(VDD_NET) } {
        lappend secondary $vdd
        set db_net [[ord::get_db_block] findNet $vdd]
        if { $db_net == "NULL" } {
            set net [odb::dbNet_create [ord::get_db_block] $vdd]
            $net setSpecial
            $net setSigType "POWER"
        }
    }
    if { $gnd != $::env(GND_NET) } {
        lappend secondary $gnd
        set db_net [[ord::get_db_block] findNet $gnd]
        if { $db_net == "NULL" } {
            set net [odb::dbNet_create [ord::get_db_block] $gnd]
            $net setSpecial
            $net setSigType "GROUND"
        }
    }
}

# Verify macro global connections match exact LEF PG pin names:
#   VDD! / VDDARRAY! -> VPWR
#   VSS!             -> VGND
add_global_connection -net $::env(VDD_NET) -inst_pattern {.*u_sram.*} -pin_pattern {VDD!}      -power
add_global_connection -net $::env(VDD_NET) -inst_pattern {.*u_sram.*} -pin_pattern {VDDARRAY!} -power
add_global_connection -net $::env(GND_NET) -inst_pattern {.*u_sram.*} -pin_pattern {VSS!}      -ground
global_connect

set_voltage_domain -name CORE -power $::env(VDD_NET) -ground $::env(GND_NET) \
    -secondary_power $secondary

# Core grid definition (Metal1 followpins + Metal4 vertical stripes).
# Exact stripes/offset are verified in LibreLane via PDN_VPITCH/VWIDTH/VSPACING/VOFFSET.
define_pdn_grid -name stdcell_grid \
    -starts_with POWER \
    -voltage_domain CORE \
    -pins [list $::env(FP_PDN_VERTICAL_LAYER)]

add_pdn_stripe \
    -grid stdcell_grid \
    -layer $::env(FP_PDN_RAIL_LAYER) \
    -width $::env(FP_PDN_RAIL_WIDTH) \
    -followpins

add_pdn_stripe \
    -grid stdcell_grid \
    -layer $::env(FP_PDN_VERTICAL_LAYER) \
    -width $::env(FP_PDN_VWIDTH) \
    -pitch $::env(FP_PDN_VPITCH) \
    -spacing $::env(FP_PDN_VSPACING) \
    -offset $::env(FP_PDN_VOFFSET) \
    -starts_with POWER \
    -extend_to_core_ring

# Intentionally omit define_pdn_grid -macro for RM_IHPSG13_1P_256x16_c2_bm_bist;
# Project.ExtendPowerStripes (post-GeneratePDN OpenDB script) extends/aligns the
# Metal4 stripes over the macro's internal VDD!/VDDARRAY!/VSS! columns.
#
# TODO (verify during hardening):
#   1. Confirm whether LibreLane 3.1.0 exports FP_PDN_* or PDN_* env vars into pdn_cfg.tcl.
#   2. Check if add_pdn_connect for Metal1 -> Metal4 is needed on stdcell_grid.
#   3. Confirm macro power columns pass OpenROAD analyze_power_grid (IR-drop) and LVS.
