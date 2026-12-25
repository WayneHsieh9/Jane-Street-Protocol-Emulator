// Blackbox stub for IHP CMOS5L 256x16 single-port SRAM macro
// Reference: TinyTapeout/ttihp-cmos5l-sram-example & IHP-Open-PDK sg13cmos5l_sram
//
// WARNING (UNVERIFIED AGAINST INSTALLED PDK):
//   Before running synthesis/P&R with USE_IHP_SRAM enabled, verify the exact
//   port list, bus widths, active polarities, and power-pin convention against:
//     $PDK_ROOT/ihp-sg13cmos5l/libs.ref/sg13cmos5l_sram/verilog/RM_IHPSG13_1P_256x16_c2_bm_bist.v
//   Do NOT instantiate this stub in place of the PDK behavioral model during
//   RTL/GL simulation.
//
// SPDX-License-Identifier: Apache-2.0
`default_nettype none

/* verilator lint_off DECLFILENAME */
/* verilator lint_off UNUSEDSIGNAL */
/* verilator lint_off UNDRIVEN */
(* blackbox *)
module RM_IHPSG13_1P_256x16_c2_bm_bist (
`ifdef USE_POWER_PINS
  inout  wire        VDD,       // Verify exact PG pin names in LEF/CDL (VDD! / VDDARRAY! / VSS!)
  inout  wire        VDDARRAY,
  inout  wire        VSS,
`endif
  input  wire        A_CLK,
  input  wire        A_MEN,       // Memory enable (verify active polarity in PDK .v/.lib)
  input  wire        A_WEN,       // Write enable
  input  wire        A_REN,       // Read enable
  input  wire [7:0]  A_ADDR,      // 256-word address
  input  wire [15:0] A_DIN,       // 16-bit write data
  input  wire [15:0] A_BM,        // 16-bit write bit-mask
  input  wire        A_DLY,       // Timing delay control (tie to 1'b1 per IHP macro docs)
  output wire [15:0] A_DOUT,      // 16-bit synchronous read data

  // BIST interface (tie all inputs to 0 when unused)
  input  wire        A_BIST_CLK,
  input  wire        A_BIST_EN,
  input  wire        A_BIST_MEN,
  input  wire        A_BIST_WEN,
  input  wire        A_BIST_REN,
  input  wire [7:0]  A_BIST_ADDR,
  input  wire [15:0] A_BIST_DIN,
  input  wire [15:0] A_BIST_BM
);
endmodule
/* verilator lint_on UNDRIVEN */
/* verilator lint_on UNUSEDSIGNAL */
/* verilator lint_on DECLFILENAME */

`default_nettype wire
