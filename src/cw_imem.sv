// ChronoWire Instruction Memory Wrapper (SRAM-Ready)
// Currently implemented as a synchronous-write / combinational-read FF array
// (default 128 x 16 = 2,048 FFs) for zero-latency single-cycle SM execution
// and X-free gate-level simulation.
//
// ---------------------------------------------------------------------------
// IHP CMOS5L SRAM Macro Drop-In Guide (Future Upgrade Seam)
// ---------------------------------------------------------------------------
// To replace the FF array with an IHP SG13G2 / CMOS5L SRAM macro (e.g.,
// 1P 128x16 or 256x16 macro):
//   1. Instantiate the SRAM macro(s) inside this wrapper keeping the same
//      port list (or adding a 1-cycle stall/valid handshake).
//   2. Trade-off: SRAM reads are synchronous (1-cycle read latency), whereas
//      the v1.0 FF array provides combinational zero-latency read ports.
//      Options when adopting a 1RW macro:
//        a) Replicate 2 macros (one per SM, shared write broadcast) + add a
//           1-cycle fetch register / branch-bubble stall in cw_sm_core.
//        b) Use a single 1RW macro with a 3-slot TDM arbiter (SM0/SM1/Host)
//           paired with a barrel-threaded slot wheel dispatcher.
//   3. Tie test/BIST pins safely and omit bulk array reset when backed by SRAM.
// ---------------------------------------------------------------------------
// SPDX-License-Identifier: Apache-2.0
`default_nettype none

module cw_imem #(
  parameter int DEPTH     = cw_pkg::IMEM_DEPTH,
  parameter int ADDR_W    = cw_pkg::IMEM_ADDR_W,
  parameter int DATA_W    = cw_pkg::INSTR_W,
  parameter bit RESET_MEM = 1'b1
) (
  input  logic              clk,
  input  logic              rst_n,

  // Host R/W port (combinational read, synchronous write)
  input  logic              host_wr,
  input  logic [ADDR_W-1:0] host_addr,
  input  logic [DATA_W-1:0] host_wdata,
  output logic [DATA_W-1:0] host_rdata,

  // SM0 combinational read port
  input  logic [ADDR_W-1:0] sm0_addr,
  output logic [DATA_W-1:0] sm0_rdata,

  // SM1 combinational read port
  input  logic [ADDR_W-1:0] sm1_addr,
  output logic [DATA_W-1:0] sm1_rdata
);

  logic [DATA_W-1:0] mem [0:DEPTH-1];

  // Synchronous write with optional full active-low reset (zero-X in GLS)
  generate
    if (RESET_MEM) begin : gen_rst_mem
      always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
          for (int i = 0; i < DEPTH; i++) begin
            mem[i] <= '0;
          end
        end else if (host_wr) begin
          mem[host_addr] <= host_wdata;
        end
      end
    end else begin : gen_no_rst_mem
      // Note: rst_n unused in this configuration; suitable for SRAM macro drop-in
      wire _unused_rst_n = &{1'b0, rst_n};
      always_ff @(posedge clk) begin
        if (host_wr) begin
          mem[host_addr] <= host_wdata;
        end
      end
    end
  endgenerate

  // Combinational read ports (single-cycle SM fetch & immediate host readback)
  assign host_rdata = mem[host_addr];
  assign sm0_rdata  = mem[sm0_addr];
  assign sm1_rdata  = mem[sm1_addr];

endmodule
`default_nettype wire
