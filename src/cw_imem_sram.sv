// ChronoWire 256x16 Single-Port Synchronous IMEM Wrapper (SRAM Upgrade Seam)
//
// NOT enabled in default main build (src/config.json / test/Makefile continue
// to use src/cw_imem.sv FF array). Use this wrapper when migrating cw_sm_barrel
// to the 2-stage Fetch/Execute pipeline documented in docs/sram_upgrade.md.
//
// Modes:
//   - Define USE_IHP_SRAM : instantiates RM_IHPSG13_1P_256x16_c2_bm_bist macro
//                           with safe BIST tie-offs (all 0) and A_DLY=1'b1.
//   - Default (undefined) : 1-cycle synchronous behavioral model matching the
//                           single-port arbitration and latency of the SRAM
//                           macro for pre-hardening Verilator/Icarus/cocotb sims.
//
// Arbitration:
//   - Host port has strict priority over SM fetch on the single 1P port.
//   - Outputs host_gnt / sm_gnt (same-cycle) and host_rvalid / sm_rvalid
//     (1-cycle registered) so callers know when rdata is valid.
//   - Read-during-write on the same address returns undefined data in real
//     1P SRAM; the arbiter prevents simultaneous host and SM access.
//
// NOTE: Verify exact macro pin polarities (A_MEN/A_WEN/A_REN/A_BM) against the
// installed ihp-sg13cmos5l PDK before enabling USE_IHP_SRAM for tapeout.
//
// SPDX-License-Identifier: Apache-2.0
`default_nettype none

module cw_imem_sram #(
  parameter int DEPTH  = 256,
  parameter int ADDR_W = 8,
  parameter int DATA_W = 16
) (
  input  logic              clk,
  input  logic              rst_n,

  // Host single-port request (priority over SM fetch)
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

  // Track which requester receives next cycle's synchronous sram_dout
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      host_rvalid <= 1'b0;
      sm_rvalid   <= 1'b0;
    end else begin
      host_rvalid <= host_gnt && !host_wr;
      sm_rvalid   <= sm_gnt;
    end
  end

  // -------------------------------------------------------------------------
  // Backing Storage: Hard IHP Macro or 1-Cycle Synchronous Behavioral Model
  // -------------------------------------------------------------------------
`ifdef USE_IHP_SRAM
  // Confirm active polarities, bus widths, and PG pins against installed PDK!
  wire _unused_rst_n = &{1'b0, rst_n, DEPTH[0]};

  RM_IHPSG13_1P_256x16_c2_bm_bist u_sram (
    .A_CLK       (clk),
    .A_MEN       (sram_men),
    .A_WEN       (sram_wen),
    .A_REN       (sram_ren),
    .A_ADDR      (sram_addr[7:0]),
    .A_DIN       (sram_din[15:0]),
    .A_BM        (16'hFFFF),
    .A_DLY       (1'b1),
    .A_DOUT      (sram_dout[15:0]),
    // Unused BIST interface safely tied off to 0
    .A_BIST_CLK  (1'b0),
    .A_BIST_EN   (1'b0),
    .A_BIST_MEN  (1'b0),
    .A_BIST_WEN  (1'b0),
    .A_BIST_REN  (1'b0),
    .A_BIST_ADDR (8'd0),
    .A_BIST_DIN  (16'd0),
    .A_BIST_BM   (16'd0)
  );
`else
  // 1-cycle synchronous single-port behavioral model (no bulk array reset,
  // matching physical SRAM power-up semantics).
  wire _unused_rst_n = &{1'b0, rst_n};

  logic [DATA_W-1:0] mem [0:DEPTH-1];
  logic [DATA_W-1:0] dout_q;

  always_ff @(posedge clk) begin
    if (sram_men) begin
      if (sram_wen) begin
        mem[sram_addr] <= sram_din;
      end else if (sram_ren) begin
        dout_q <= mem[sram_addr];
      end
    end
  end

  assign sram_dout = dout_q;
`endif

  assign host_rdata = sram_dout;
  assign sm_rdata   = sram_dout;

endmodule

`default_nettype wire
