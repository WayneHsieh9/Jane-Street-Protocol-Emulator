// ChronoWire 256x16 Single-Port Synchronous IMEM Wrapper
// Directly instantiates the IHP SG13CMOS5L hard macro
// RM_IHPSG13_1P_256x16_c2_bm_bist (zero IMEM flip-flops, 4x capacity over
// the prior 64x16 FF array, 1-cycle synchronous read latency feeding Stage 2
// Execute directly in cw_sm_barrel).
//
// Arbitration:
//   - Host port (WRITE_IMEM / READ_IMEM) has strict priority over SM fetch.
//   - Synthesis/lint uses the blackbox stub in src/sram_bb.v.
//   - RTL and GL simulations use test/sram_model/*.v with -DFUNCTIONAL -DSIM.
//
// SPDX-License-Identifier: Apache-2.0
`default_nettype none

module cw_imem_sram #(
  parameter int DEPTH  = cw_pkg::IMEM_DEPTH,
  parameter int ADDR_W = 8,
  parameter int DATA_W = 16
) (
  input  logic              clk,
  input  logic              rst_n,

  // Host single-port request (strict priority over SM fetch)
  input  logic              host_req,
  input  logic              host_wr,
  input  logic [ADDR_W-1:0] host_addr,
  input  logic [DATA_W-1:0] host_wdata,
  output logic              host_gnt,
  output logic              host_rvalid,
  output logic [DATA_W-1:0] host_rdata,

  // Shared SM instruction fetch port (read-only)
  input  logic              sm_req,
  input  logic [ADDR_W-1:0] sm_addr,
  output logic              sm_gnt,
  output logic              sm_rvalid,
  output logic [DATA_W-1:0] sm_rdata
);

  // -------------------------------------------------------------------------
  // Single-Port Arbiter (Host > SM)
  // -------------------------------------------------------------------------
  logic              sram_men;
  logic              sram_wen;
  logic              sram_ren;
  logic [ADDR_W-1:0] sram_addr;
  logic [DATA_W-1:0] sram_din;
  logic [DATA_W-1:0] sram_dout;

  always_comb begin
    host_gnt  = 1'b0;
    sm_gnt    = 1'b0;
    sram_men  = 1'b0;
    sram_wen  = 1'b0;
    sram_ren  = 1'b0;
    sram_addr = '0;
    sram_din  = host_wdata;

    if (host_req) begin
      host_gnt  = 1'b1;
      sram_men  = 1'b1;
      sram_wen  = host_wr;
      sram_ren  = !host_wr;
      sram_addr = host_addr;
    end else if (sm_req) begin
      sm_gnt    = 1'b1;
      sram_men  = 1'b1;
      sram_wen  = 1'b0;
      sram_ren  = 1'b1;
      sram_addr = sm_addr;
    end
  end

  // Track which requester owns the registered A_DOUT on the following cycle
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      host_rvalid <= 1'b0;
      sm_rvalid   <= 1'b0;
    end else begin
      host_rvalid <= host_gnt && !host_wr;
      sm_rvalid   <= sm_gnt;
    end
  end

  // Hard IHP SG13CMOS5L 256x16 SRAM macro (instance name "u_sram" referenced
  // by MACROS and PDN_MACRO_CONNECTIONS in src/config.json as "u_imem.u_sram")
  RM_IHPSG13_1P_256x16_c2_bm_bist u_sram (
    .A_CLK       (clk),
    .A_MEN       (sram_men),
    .A_WEN       (sram_wen),
    .A_REN       (sram_ren),
    .A_ADDR      (sram_addr[7:0]),
    .A_DIN       (sram_din[15:0]),
    .A_BM        (16'hFFFF),
    .A_DLY       (1'b1),       // mandatory tie-high per IHP macro datasheet
    .A_DOUT      (sram_dout[15:0]),
    .A_BIST_CLK  (1'b0),
    .A_BIST_EN   (1'b0),
    .A_BIST_MEN  (1'b0),
    .A_BIST_WEN  (1'b0),
    .A_BIST_REN  (1'b0),
    .A_BIST_ADDR (8'd0),
    .A_BIST_DIN  (16'd0),
    .A_BIST_BM   (16'd0)
  );

  assign host_rdata = sram_dout;
  assign sm_rdata   = sram_dout;

  wire _unused_depth = &{1'b0, DEPTH[0]};

endmodule
`default_nettype wire
