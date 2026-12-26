// Black-box declaration of the IHP CMOS5L 256x16 single-port SRAM macro
// for synthesis (Yosys/LibreLane) and Verilator linting.
// Physical layout views come from the PDK (MACROS in src/config.json).
// RTL and gate-level simulations use the official IHP behavioral models in
// test/sram_model/ with -DFUNCTIONAL -DSIM, which skips this blackbox.
// Reference: TinyTapeout/ttihp-cmos5l-sram-example
// SPDX-License-Identifier: Apache-2.0
`default_nettype none

`ifndef SIM
/* verilator lint_off DECLFILENAME */
/* verilator lint_off UNDRIVEN */
/* verilator lint_off UNUSEDSIGNAL */
(* blackbox *)
module RM_IHPSG13_1P_256x16_c2_bm_bist (
    input  wire        A_CLK,
    input  wire        A_MEN,
    input  wire        A_WEN,
    input  wire        A_REN,
    input  wire [7:0]  A_ADDR,
    input  wire [15:0] A_DIN,
    input  wire        A_DLY,
    output wire [15:0] A_DOUT,
    input  wire [15:0] A_BM,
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
/* verilator lint_on UNUSEDSIGNAL */
/* verilator lint_on UNDRIVEN */
/* verilator lint_on DECLFILENAME */
`endif

`default_nettype wire
