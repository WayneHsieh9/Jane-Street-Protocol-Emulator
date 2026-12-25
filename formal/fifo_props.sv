// SymbiYosys formal verification wrapper for cw_fifo (src/cw_fifo.sv)
// SPDX-License-Identifier: Apache-2.0
//
// Verifies strict FIFO invariants matching src/cw_fifo.sv:
//   - Reset empty (empty=1, full=0, count=0, rd_data=0)
//   - Synchronous clear restores empty
//   - count bounds (0..DEPTH) and full/empty flag consistency
//   - Exact full-depth shadow-queue data integrity (FWFT)
//   - No corruption on overflow (full && push && !pop) or underflow (empty && pop && !push)
//   - Boundary simultaneous push+pop:
//       empty && push && pop -> push accepted, pop suppressed (count=1)
//       full  && push && pop -> pop accepted, push suppressed (count=DEPTH-1)
`default_nettype none

module cw_fifo_formal #(
    parameter int DATA_W = cw_pkg::FIFO_DATA_W,
    parameter int DEPTH  = cw_pkg::FIFO_DEPTH,
    parameter int CNT_W  = cw_pkg::FIFO_CNT_W
) (
    input  wire              clk,
    input  wire              rst_n,
    input  wire              clr,
    input  wire              push,
    input  wire [DATA_W-1:0] wr_data,
    input  wire              pop,
    output wire [DATA_W-1:0] rd_data,
    output wire              full,
    output wire              empty,
    output wire [CNT_W-1:0]  count
);

  // Unit Under Verification (src/cw_fifo.sv)
  cw_fifo #(
      .DEPTH (DEPTH),
      .DATA_W(DATA_W),
      .CNT_W (CNT_W)
  ) dut (
      .clk    (clk),
      .rst_n  (rst_n),
      .clr    (clr),
      .push   (push),
      .wr_data(wr_data),
      .pop    (pop),
      .rd_data(rd_data),
      .full   (full),
      .empty  (empty),
      .count  (count)
  );

`ifdef FORMAL
  reg f_past_valid = 1'b0;

  always @(posedge clk) begin
    f_past_valid <= 1'b1;
  end

  always @(*) begin
    if (!f_past_valid) begin
      assume (!rst_n);
    end
  end

  // Reference shadow queue for exact full-depth data integrity proof
  reg [DATA_W-1:0] ref_q [0:DEPTH-1];
  reg [CNT_W-1:0]  ref_cnt;

  wire accept_push = push && !full;
  wire accept_pop  = pop  && !empty;

  integer i;
  always @(posedge clk) begin
    if (!rst_n || clr) begin
      ref_cnt <= '0;
      for (i = 0; i < DEPTH; i = i + 1) begin
        ref_q[i] <= '0;
      end
    end else begin
      case ({accept_push, accept_pop})
        2'b10: begin
          ref_q[ref_cnt] <= wr_data;
          ref_cnt <= ref_cnt + {{(CNT_W - 1){1'b0}}, 1'b1};
        end
        2'b01: begin
          for (i = 0; i < DEPTH - 1; i = i + 1) begin
            ref_q[i] <= ref_q[i + 1];
          end
          ref_q[DEPTH - 1] <= '0;
          ref_cnt <= ref_cnt - {{(CNT_W - 1){1'b0}}, 1'b1};
        end
        2'b11: begin
          for (i = 0; i < DEPTH - 1; i = i + 1) begin
            if (i == ref_cnt - 1) begin
              ref_q[i] <= wr_data;
            end else begin
              ref_q[i] <= ref_q[i + 1];
            end
          end
          // ref_cnt unchanged
        end
        default: begin
          // Hold state (also verifies overflow/underflow attempts do not corrupt)
        end
      endcase
    end
  end

  always @(posedge clk) begin
    if (f_past_valid && !$past(rst_n)) begin
      // 1. Reset empty invariants
      assert (empty == 1'b1);
      assert (full  == 1'b0);
      assert (count == '0);
      assert (rd_data == '0);
    end

    if (rst_n) begin
      // 2. Count bounds and flag consistency
      assert (count <= DEPTH[CNT_W-1:0]);
      assert (count == ref_cnt);
      assert (empty == (count == '0));
      assert (full  == (count == DEPTH[CNT_W-1:0]));
      assert (!(full && empty));

      // 3. Exact FWFT head data integrity (zero when empty)
      if (empty) begin
        assert (rd_data == '0);
      end else begin
        assert (rd_data == ref_q[0]);
      end

      // 4. Synchronous clear restores empty state
      if (f_past_valid && $past(rst_n) && $past(clr)) begin
        assert (empty == 1'b1);
        assert (full  == 1'b0);
        assert (count == '0);
      end

      // 5. No corruption on overflow attempt (full && push && !pop)
      if (f_past_valid && $past(rst_n) && !$past(clr) &&
          $past(full) && $past(push) && !$past(pop)) begin
        assert (full == 1'b1);
        assert (count == DEPTH[CNT_W-1:0]);
        assert (rd_data == $past(rd_data));
      end

      // 6. No corruption on underflow attempt (empty && pop && !push)
      if (f_past_valid && $past(rst_n) && !$past(clr) &&
          $past(empty) && $past(pop) && !$past(push)) begin
        assert (empty == 1'b1);
        assert (count == '0);
      end

      // 7. Boundary simultaneous push+pop behavior
      if (f_past_valid && $past(rst_n) && !$past(clr) &&
          $past(empty) && $past(push) && $past(pop)) begin
        assert (count == {{(CNT_W - 1){1'b0}}, 1'b1});
        assert (rd_data == $past(wr_data));
      end
      if (f_past_valid && $past(rst_n) && !$past(clr) &&
          $past(full) && $past(push) && $past(pop)) begin
        assert (count == (DEPTH[CNT_W-1:0] - {{(CNT_W - 1){1'b0}}, 1'b1}));
      end

      // 8. Reachability covers
      cover (full);
      cover (full && push && !pop);           // overflow attempt
      cover (empty && pop && !push);          // underflow attempt
      cover (empty && push && pop);           // empty simultaneous R/W
      cover (full && push && pop);            // full simultaneous R/W
      cover (!empty && !full && push && pop); // mid-level simultaneous R/W
      if (f_past_valid && $past(rst_n)) begin
        cover ($past(full) && !full);
        cover ($past(count == 1) && empty);
      end
    end
  end
`endif

endmodule
`default_nettype wire
