// ChronoWire Parameterized Synchronous FIFO (FWFT)
// Default: 4 x 8-bit, CNT_W = 3 (range 0..4).
//
// Simultaneous push/pop & boundary behavior (strict no-overflow / no-underflow):
//   - Normal (!full && !empty && push && pop): both accepted; wr_ptr & rd_ptr
//     advance by 1; count unchanged.
//   - Empty  (empty && push && pop):           push accepted, pop suppressed;
//     count becomes 1 (no underflow corruption).
//   - Full   (full  && push && pop):           pop accepted, push suppressed;
//     count becomes DEPTH-1 (no overflow overwrite; preserves clean ready = !full).
//   - rd_data is first-word-fall-through (FWFT) and driven to '0 when empty.
//
// SPDX-License-Identifier: Apache-2.0
`default_nettype none

module cw_fifo #(
  parameter int DEPTH  = cw_pkg::FIFO_DEPTH,
  parameter int DATA_W = cw_pkg::FIFO_DATA_W,
  parameter int CNT_W  = cw_pkg::FIFO_CNT_W
) (
  input  logic              clk,
  input  logic              rst_n,
  input  logic              clr,      // Synchronous soft reset

  input  logic              push,
  input  logic [DATA_W-1:0] wr_data,

  input  logic              pop,
  output logic [DATA_W-1:0] rd_data,

  output logic              full,
  output logic              empty,
  output logic [CNT_W-1:0]  count
);

  localparam int PTR_W = (DEPTH <= 1) ? 1 : $clog2(DEPTH);

  logic [DATA_W-1:0] mem [0:DEPTH-1];
  logic [PTR_W-1:0]  wr_ptr;
  logic [PTR_W-1:0]  rd_ptr;
  logic [CNT_W-1:0]  cnt_q;

  logic do_push;
  logic do_pop;

  assign empty   = (cnt_q == '0);
  assign full    = (cnt_q == CNT_W'(DEPTH));
  assign count   = cnt_q;
  assign rd_data = empty ? '0 : mem[rd_ptr];

  assign do_push = push && !full;
  assign do_pop  = pop  && !empty;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      wr_ptr <= '0;
      rd_ptr <= '0;
      cnt_q  <= '0;
      for (int i = 0; i < DEPTH; i++) begin
        mem[i] <= '0;
      end
    end else if (clr) begin
      wr_ptr <= '0;
      rd_ptr <= '0;
      cnt_q  <= '0;
    end else begin
      if (do_push) begin
        mem[wr_ptr] <= wr_data;
        if (wr_ptr == PTR_W'(DEPTH - 1)) begin
          wr_ptr <= '0;
        end else begin
          wr_ptr <= wr_ptr + PTR_W'(1);
        end
      end

      if (do_pop) begin
        if (rd_ptr == PTR_W'(DEPTH - 1)) begin
          rd_ptr <= '0;
        end else begin
          rd_ptr <= rd_ptr + PTR_W'(1);
        end
      end

      unique case ({do_push, do_pop})
        2'b10:   cnt_q <= cnt_q + CNT_W'(1);
        2'b01:   cnt_q <= cnt_q - CNT_W'(1);
        default: cnt_q <= cnt_q;
      endcase
    end
  end

endmodule
`default_nettype wire
