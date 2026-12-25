// Self-contained formal proof for parameterized bit-stuffing & destuffing
// SPDX-License-Identifier: Apache-2.0
//
// Proves round-trip identity (destuff(stuff(x)) == x), zero false stuff errors,
// wire run-length bound (<= N consecutive matching bits), and bounded stall
// for ALL infinite bitstreams via k-induction for BOTH:
//   - USB mode: N=6, POL=1, BOTH_POL=0 (6 consecutive 1s -> stuff 0)
//   - CAN/HDLC mode: N=5, BOTH_POL=1 (5 consecutive 1s or 0s -> stuff opposite;
//     stuffed bit counts toward next run per ISO 11898)
`default_nettype none

module cw_ref_stuffer #(
    parameter int N        = 6,
    parameter bit POL      = 1'b1,
    parameter bit BOTH_POL = 1'b0,
    parameter int CNT_W    = 4
) (
    input  wire             clk,
    input  wire             rst_n,
    input  wire             in_valid,
    input  wire             in_bit,
    output wire             in_ready,
    output wire             out_valid,
    output wire             out_bit,
    output wire             out_is_stuff,
    output reg  [CNT_W-1:0] run_cnt,
    output reg              last_bit,
    output reg              stuff_pending,
    output reg              stuff_bit
);

  wire [CNT_W-1:0] next_cnt_single = (in_bit == POL) ? (run_cnt + {{(CNT_W-1){1'b0}}, 1'b1}) : '0;
  wire [CNT_W-1:0] next_cnt_both   = ((run_cnt != '0) && (in_bit == last_bit))
                                     ? (run_cnt + {{(CNT_W-1){1'b0}}, 1'b1})
                                     : {{(CNT_W-1){1'b0}}, 1'b1};
  wire [CNT_W-1:0] next_cnt        = BOTH_POL ? next_cnt_both : next_cnt_single;

  assign in_ready     = !stuff_pending;
  assign out_valid    = stuff_pending ? 1'b1      : in_valid;
  assign out_bit      = stuff_pending ? stuff_bit : in_bit;
  assign out_is_stuff = stuff_pending;

  always @(posedge clk) begin
    if (!rst_n) begin
      run_cnt       <= '0;
      last_bit      <= 1'b0;
      stuff_pending <= 1'b0;
      stuff_bit     <= 1'b0;
    end else if (stuff_pending) begin
      stuff_pending <= 1'b0;
      last_bit      <= stuff_bit;
      if (BOTH_POL) begin
        // Per ISO 11898 CAN, the stuffed bit starts a new run of length 1.
        run_cnt <= {{(CNT_W-1){1'b0}}, 1'b1};
      end else begin
        run_cnt <= '0;
      end
    end else if (in_valid) begin
      last_bit <= in_bit;
      if (next_cnt == N[CNT_W-1:0]) begin
        stuff_pending <= 1'b1;
        stuff_bit     <= BOTH_POL ? ~in_bit : ~POL;
        run_cnt       <= '0;
      end else begin
        run_cnt <= next_cnt;
      end
    end
  end

endmodule


module cw_ref_destuffer #(
    parameter int N        = 6,
    parameter bit POL      = 1'b1,
    parameter bit BOTH_POL = 1'b0,
    parameter int CNT_W    = 4
) (
    input  wire             clk,
    input  wire             rst_n,
    input  wire             in_valid,
    input  wire             in_bit,
    output wire             out_valid,
    output wire             out_bit,
    output wire             stuff_err,
    output reg  [CNT_W-1:0] run_cnt,
    output reg              last_bit,
    output reg              expect_stuff,
    output reg              expected_stuff_bit
);

  wire [CNT_W-1:0] next_cnt_single = (in_bit == POL) ? (run_cnt + {{(CNT_W-1){1'b0}}, 1'b1}) : '0;
  wire [CNT_W-1:0] next_cnt_both   = ((run_cnt != '0) && (in_bit == last_bit))
                                     ? (run_cnt + {{(CNT_W-1){1'b0}}, 1'b1})
                                     : {{(CNT_W-1){1'b0}}, 1'b1};
  wire [CNT_W-1:0] next_cnt        = BOTH_POL ? next_cnt_both : next_cnt_single;

  assign out_valid = in_valid && !expect_stuff;
  assign out_bit   = in_bit;
  assign stuff_err = in_valid && expect_stuff && (in_bit != expected_stuff_bit);

  always @(posedge clk) begin
    if (!rst_n) begin
      run_cnt            <= '0;
      last_bit           <= 1'b0;
      expect_stuff       <= 1'b0;
      expected_stuff_bit <= 1'b0;
    end else if (in_valid) begin
      if (expect_stuff) begin
        expect_stuff <= 1'b0;
        last_bit     <= in_bit;
        if (BOTH_POL) begin
          run_cnt <= {{(CNT_W-1){1'b0}}, 1'b1};
        end else begin
          run_cnt <= '0;
        end
      end else begin
        last_bit <= in_bit;
        if (next_cnt == N[CNT_W-1:0]) begin
          expect_stuff       <= 1'b1;
          expected_stuff_bit <= BOTH_POL ? ~in_bit : ~POL;
          run_cnt            <= '0;
        end else begin
          run_cnt <= next_cnt;
        end
      end
    end
  end

endmodule


module cw_stuffer_pair_check #(
    parameter int N        = 6,
    parameter bit POL      = 1'b1,
    parameter bit BOTH_POL = 1'b0,
    parameter int CNT_W    = 4
) (
    input wire clk,
    input wire rst_n,
    input wire in_valid,
    input wire in_bit
);

  wire             st_ready;
  wire             wire_valid;
  wire             wire_bit;
  wire             wire_is_stuff;
  wire [CNT_W-1:0] st_run_cnt;
  wire             st_last_bit;
  wire             st_pending;
  wire             st_stuff_bit;

  wire             ds_valid;
  wire             ds_bit;
  wire             ds_err;
  wire [CNT_W-1:0] ds_run_cnt;
  wire             ds_last_bit;
  wire             ds_expect;
  wire             ds_exp_bit;

  cw_ref_stuffer #(
      .N       (N),
      .POL     (POL),
      .BOTH_POL(BOTH_POL),
      .CNT_W   (CNT_W)
  ) u_stuff (
      .clk          (clk),
      .rst_n        (rst_n),
      .in_valid     (in_valid),
      .in_bit       (in_bit),
      .in_ready     (st_ready),
      .out_valid    (wire_valid),
      .out_bit      (wire_bit),
      .out_is_stuff (wire_is_stuff),
      .run_cnt      (st_run_cnt),
      .last_bit     (st_last_bit),
      .stuff_pending(st_pending),
      .stuff_bit    (st_stuff_bit)
  );

  cw_ref_destuffer #(
      .N       (N),
      .POL     (POL),
      .BOTH_POL(BOTH_POL),
      .CNT_W   (CNT_W)
  ) u_destuff (
      .clk               (clk),
      .rst_n             (rst_n),
      .in_valid          (wire_valid),
      .in_bit            (wire_bit),
      .out_valid         (ds_valid),
      .out_bit           (ds_bit),
      .stuff_err         (ds_err),
      .run_cnt           (ds_run_cnt),
      .last_bit          (ds_last_bit),
      .expect_stuff      (ds_expect),
      .expected_stuff_bit(ds_exp_bit)
  );

  // Independent wire observer tracking consecutive matching bits on the wire
  reg [CNT_W-1:0] obs_run;
  reg             obs_last;
  reg [3:0]       stuff_count;
  reg             prev_was_stuff;
  reg             chained_stuff_seen;

  always @(posedge clk) begin
    if (!rst_n) begin
      obs_run            <= '0;
      obs_last           <= 1'b0;
      stuff_count        <= '0;
      prev_was_stuff     <= 1'b0;
      chained_stuff_seen <= 1'b0;
    end else if (wire_valid) begin
      obs_last <= wire_bit;
      if (BOTH_POL) begin
        obs_run <= ((obs_run != '0) && (wire_bit == obs_last))
                   ? (obs_run + {{(CNT_W-1){1'b0}}, 1'b1})
                   : {{(CNT_W-1){1'b0}}, 1'b1};
      end else begin
        obs_run <= (wire_bit == POL) ? (obs_run + {{(CNT_W-1){1'b0}}, 1'b1}) : '0;
      end

      if (wire_is_stuff) begin
        stuff_count    <= stuff_count + 4'd1;
        prev_was_stuff <= 1'b1;
        if (prev_was_stuff) begin
          chained_stuff_seen <= 1'b1;
        end
      end
    end
  end

`ifdef FORMAL
  reg f_past_valid = 1'b0;
  always @(posedge clk) begin
    f_past_valid <= 1'b1;
  end

  always @(posedge clk) begin
    if (rst_n) begin
      // 1. Inductive lockstep invariants (enable unbounded k-induction proof)
      assert (st_run_cnt < N[CNT_W-1:0]);
      assert (ds_run_cnt < N[CNT_W-1:0]);
      assert (st_pending == ds_expect);
      assert (st_run_cnt == ds_run_cnt);
      if (st_pending) begin
        assert (st_run_cnt == '0);
        assert (st_stuff_bit == ds_exp_bit);
      end
      if (BOTH_POL && ((st_run_cnt != '0) || st_pending)) begin
        assert (st_last_bit == ds_last_bit);
      end

      // Tie independent wire observer cleanly to encoder state for k-induction
      assert (obs_run <= N[CNT_W-1:0]);
      if (st_pending) begin
        assert (obs_run == N[CNT_W-1:0]);
        if (BOTH_POL) begin
          assert (obs_last == ~st_stuff_bit);
        end
      end else begin
        assert (obs_run == st_run_cnt);
        if (BOTH_POL && (st_run_cnt != '0)) begin
          assert (obs_last == st_last_bit);
        end
      end

      // 2. Round-trip identity: destuff(stuff(x)) == x cycle-for-cycle on accepted bits
      assert (ds_valid == (in_valid && st_ready));
      if (in_valid && st_ready) begin
        assert (ds_bit == in_bit);
      end

      // 3. Zero false stuff errors
      assert (!ds_err);

      // 4. Bounded stall: stuff bit takes strictly 1 cycle (no back-to-back stalls)
      if (f_past_valid && $past(rst_n) && $past(st_pending)) begin
        assert (!st_pending);
      end

      // 5. Cover: verify stuffing genuinely triggers (and multiple times)
      cover (wire_valid && wire_is_stuff);
      cover (stuff_count >= 4'd2);
      if (BOTH_POL) begin
        // Verify chained CAN stuff (stuffed bit followed by 4 same bits triggers stuff #2)
        cover (wire_valid && wire_is_stuff && obs_run == N[CNT_W-1:0] && stuff_count >= 4'd1);
        cover (chained_stuff_seen);
      end
    end
  end
`endif

endmodule


module stuffer_roundtrip (
    input wire clk,
    input wire rst_n,
    input wire in_valid_usb,
    input wire in_bit_usb,
    input wire in_valid_can,
    input wire in_bit_can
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
`endif

  // USB 2.0 mode: after 6 consecutive 1s, insert/expect 0
  cw_stuffer_pair_check #(
      .N       (6),
      .POL     (1'b1),
      .BOTH_POL(1'b0),
      .CNT_W   (4)
  ) u_usb (
      .clk     (clk),
      .rst_n   (rst_n),
      .in_valid(in_valid_usb),
      .in_bit  (in_bit_usb)
  );

  // CAN / HDLC mode: after 5 consecutive identical bits, insert/expect opposite
  cw_stuffer_pair_check #(
      .N       (5),
      .POL     (1'b1),
      .BOTH_POL(1'b1),
      .CNT_W   (4)
  ) u_can (
      .clk     (clk),
      .rst_n   (rst_n),
      .in_valid(in_valid_can),
      .in_bit  (in_bit_can)
  );

endmodule
`default_nettype wire
