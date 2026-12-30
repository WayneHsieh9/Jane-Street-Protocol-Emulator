// SymbiYosys formal proof for P1 CAN 2.0 dual-polarity bit stuffing
// (ISO 11898: stuff_both_pol = 1, stuff_n = 5)
// SPDX-License-Identifier: Apache-2.0
//
// Instantiates the ACTUAL RTL src/cw_front_end.sv (TX -> RX loopback) in
// CODEC_RAW, diff_en=0, dpll_en=0, stuff_both_pol=1, stuff_n=5 mode at
// fe_period_q8_4 = 16'h0020 (2 clk/bit) and verifies:
//   1. Never >5 consecutive identical wire bits (both 0s AND 1s!) on TX output.
//   2. Stuff bit counts as bit 1 of the opposite-polarity run (chained stuffing).
//   3. TX -> RX destuffer round-trips every arbitrary input bit stream losslessly
//      with stuff_err == 0.
//   4. Covers:
//        - 5 consecutive 0s followed by a 1 stuff bit
//        - 5 consecutive 1s followed by a 0 stuff bit
//        - Alternating worst-case input sequence 00000_11111_00000
`default_nettype none

module can_stuff_dual_formal (
    input wire clk,
    input wire rst_n,
    input wire in_valid,
    input wire in_bit
);

`ifdef FORMAL
  // Cycle counter from reset release to cleanly initialize 1-cycle config regs
  // and enforce CAN SOF (first transmitted bit is dominant 0 so RX locks).
  reg       f_past_valid = 1'b0;
  reg [1:0] init_phase;
  reg       first_bit_sent;

  always @(posedge clk) begin
    f_past_valid <= 1'b1;
  end

  always @(*) begin
    if (!f_past_valid) begin
      assume (!rst_n);
    end
  end

  always @(posedge clk) begin
    if (!rst_n) begin
      init_phase <= 2'd0;
    end else if (init_phase < 2'd2) begin
      init_phase <= init_phase + 2'd1;
    end
  end

  wire fe_en = (init_phase >= 2'd2);
  // First valid bit must be dominant 0 (ISO 11898 CAN Start-of-Frame) so RX
  // detects the recessive-to-dominant edge cleanly from idle-HIGH bus.
  wire tx_valid_i = fe_en && in_valid;
  wire tx_bit_i   = first_bit_sent ? in_bit : 1'b0;

  wire       tx_ready;
  wire       fe_out_val;
  wire       fe_out_dp;
  wire       fe_out_dm;
  wire       fe_out_oe_n;
  wire       rx_bit_valid;
  wire       rx_bit;
  wire       rx_byte_valid;
  wire [7:0] rx_byte;
  wire       se0_det;
  wire       rx_eop;
  wire       edge_det;
  wire       stuff_err;
  wire       dpll_lock;
  wire       dpll_unlock;

  // Ideal single-ended CAN bus loopback (recessive HIGH when idle)
  wire bus_line = fe_out_val ? fe_out_dp : 1'b1;

  // Unit Under Verification: ACTUAL src/cw_front_end.sv
  cw_front_end dut (
      .clk            (clk),
      .rst_n          (rst_n),
      .codec_mode     (cw_pkg::CODEC_RAW),
      .diff_en        (1'b0),
      .inv_tx         (1'b0),
      .inv_rx         (1'b0),
      .fe_tx_en       (fe_en),
      .fe_rx_en       (fe_en),
      .dpll_en        (1'b0),
      .stuff_n        (3'd5),
      .stuff_pol      (1'b0),
      .stuff_both_pol (1'b1),
      .dpll_gain      (3'd0),
      .fe_period_q8_4 (16'h0020), // 2 clk/bit exact integer sampling
      .clr_err        (1'b0),
      .tx_valid       (tx_valid_i),
      .tx_bit         (tx_bit_i),
      .tx_data_hi     (7'd0),
      .tx_cnt_m1      (3'd0),
      .tx_flush       (1'b0),
      .tx_eop         (1'b0),
      .tx_ready       (tx_ready),
      .fe_out_val     (fe_out_val),
      .fe_out_dp      (fe_out_dp),
      .fe_out_dm      (fe_out_dm),
      .fe_out_oe_n    (fe_out_oe_n),
      .rx_dp_in       (bus_line),
      .rx_dm_in       (1'b0),
      .rx_bit_valid   (rx_bit_valid),
      .rx_bit         (rx_bit),
      .rx_byte_valid  (rx_byte_valid),
      .rx_byte        (rx_byte),
      .se0_det        (se0_det),
      .rx_eop         (rx_eop),
      .edge_det       (edge_det),
      .stuff_err      (stuff_err),
      .dpll_lock      (dpll_lock),
      .dpll_unlock    (dpll_unlock)
  );

  // Track accepted TX data bits in a small scoreboard FIFO (max in-flight <= 4)
  localparam int SB_DEPTH = 8;
  reg [SB_DEPTH-1:0] sb_mem;
  reg [2:0]          sb_wr;
  reg [2:0]          sb_rd;
  reg [3:0]          sb_cnt;

  wire tx_accept = tx_valid_i && tx_ready;
  wire rx_accept = rx_bit_valid;

  // Independent TX wire-bit sampler: fe_out_val rises on first active bit;
  // at 2 clk/bit, every even cycle while fe_out_val == 1 is a distinct wire bit.
  reg       tx_half_phase;
  reg [3:0] wire_run_cnt;
  reg       wire_last_bit;
  reg [3:0] stuff_total;
  reg [4:0] rx_bits_total;
  reg       saw_stuff_after_5_zeros;
  reg       saw_stuff_after_5_ones;
  reg       saw_chained_stuff;

  // Pattern matcher for worst-case input sequence 00000_11111_00000 (MSB-first index 0..14)
  // Bit 0..4 = 0, Bit 5..9 = 1, Bit 10..14 = 0
  reg [3:0] pat_idx;
  reg       saw_worst_case_pat;
  wire      pat_expect = (pat_idx >= 4'd5) && (pat_idx <= 4'd9);

  // Detect stuff insertion directly from wire observer:
  // When wire_run_cnt hits 5 on the prior wire bit, the current wire bit MUST
  // be the inverted stuff bit (~wire_last_bit) and starts run length 1 of ~wire_last_bit.
  wire wire_bit_ev    = fe_en && fe_out_val && !tx_half_phase;

  // Track consecutive identical wire bits immediately after a stuff bit of
  // polarity `post_stuff_pol`: after 4 matching data bits (= 5 total including
  // the stuff bit itself!), the next wire bit MUST be an opposite stuff bit.
  reg       check_post_stuff;
  reg       post_stuff_pol;
  reg [2:0] post_stuff_data_cnt;

  // Also avoid stalling indefinitely between bits so wire stream stays clean
  // (free unconstrained tx_bit, and valid every cycle during active frame).
  always @(*) begin
    if (fe_en) begin
      assume (in_valid);
    end
  end

  always @(posedge clk) begin
    if (!rst_n || !fe_en) begin
      first_bit_sent          <= 1'b0;
      sb_mem                  <= '0;
      sb_wr                   <= 3'd0;
      sb_rd                   <= 3'd0;
      sb_cnt                  <= 4'd0;
      tx_half_phase           <= 1'b0;
      wire_run_cnt            <= 4'd0;
      wire_last_bit           <= 1'b1;
      stuff_total             <= 4'd0;
      rx_bits_total           <= 5'd0;
      saw_stuff_after_5_zeros <= 1'b0;
      saw_stuff_after_5_ones  <= 1'b0;
      saw_chained_stuff       <= 1'b0;
      pat_idx                 <= 4'd0;
      saw_worst_case_pat      <= 1'b0;
      check_post_stuff        <= 1'b0;
      post_stuff_pol          <= 1'b0;
      post_stuff_data_cnt     <= 3'd0;
    end else begin
      if (tx_accept) begin
        first_bit_sent <= 1'b1;
        // Update 00000_11111_00000 sequence matcher
        if (tx_bit_i == pat_expect) begin
          if (pat_idx == 4'd14) begin
            saw_worst_case_pat <= 1'b1;
            pat_idx            <= 4'd0;
          end else begin
            pat_idx <= pat_idx + 4'd1;
          end
        end else begin
          pat_idx <= (tx_bit_i == 1'b0) ? 4'd1 : 4'd0;
        end
      end

      // Scoreboard push/pop
      if (tx_accept) begin
        sb_mem[sb_wr] <= tx_bit_i;
        sb_wr         <= sb_wr + 3'd1;
      end
      if (rx_accept) begin
        sb_rd         <= sb_rd + 3'd1;
        rx_bits_total <= rx_bits_total + 5'd1;
      end
      case ({tx_accept, rx_accept})
        2'b10:   sb_cnt <= sb_cnt + 4'd1;
        2'b01:   sb_cnt <= sb_cnt - 4'd1;
        default: sb_cnt <= sb_cnt;
      endcase

      // Track 2 clk/bit TX wire framing
      if (fe_out_val) begin
        tx_half_phase <= ~tx_half_phase;
      end else begin
        tx_half_phase <= 1'b0;
      end

      // Independent wire-bit run-length observer
      if (wire_bit_ev) begin
        wire_last_bit <= fe_out_dp;
        if (wire_run_cnt == 4'd0) begin
          wire_run_cnt <= 4'd1;
        end else if (fe_out_dp == wire_last_bit) begin
          wire_run_cnt <= wire_run_cnt + 4'd1;
        end else begin
          wire_run_cnt <= 4'd1;
        end

        // Check stuff insertion tracking
        if (wire_run_cnt == 4'd5) begin
          // This wire bit MUST be the complement stuff bit
          stuff_total <= stuff_total + 4'd1;
          if (wire_last_bit == 1'b0) begin
            saw_stuff_after_5_zeros <= 1'b1;
          end else begin
            saw_stuff_after_5_ones <= 1'b1;
          end
          if (check_post_stuff && (post_stuff_data_cnt == 3'd4) && (wire_last_bit == post_stuff_pol)) begin
            saw_chained_stuff <= 1'b1;
          end
          // Stuff bit starts run of length 1 of opposite polarity (~wire_last_bit)
          check_post_stuff    <= 1'b1;
          post_stuff_pol      <= ~wire_last_bit;
          post_stuff_data_cnt <= 3'd0;
        end else begin
          if (check_post_stuff) begin
            if (fe_out_dp == post_stuff_pol) begin
              post_stuff_data_cnt <= post_stuff_data_cnt + 3'd1;
            end else begin
              check_post_stuff    <= 1'b0;
              post_stuff_data_cnt <= 3'd0;
            end
          end
        end
      end
    end
  end

  // Formal assertions and covers
  always @(posedge clk) begin
    if (rst_n && fe_en) begin
      // 1. NEVER >5 consecutive identical wire bits (both 0s AND 1s!) on TX output
      assert (wire_run_cnt <= 4'd5);
      if (wire_bit_ev && (wire_run_cnt == 4'd5)) begin
        assert (fe_out_dp == ~wire_last_bit);
      end

      // 2. Stuff bit counts as bit 1 of the opposite-polarity run:
      //    after a stuff bit of polarity P followed by 4 matching wire bits P,
      //    wire_run_cnt MUST be 5 and next wire bit MUST be ~P (no 5th data bit P).
      if (wire_bit_ev && check_post_stuff && (post_stuff_data_cnt == 3'd4)) begin
        assert (wire_run_cnt == 4'd5);
        assert (fe_out_dp == ~post_stuff_pol);
      end

      // 3. Zero false stuff errors on RX destuffer
      assert (!stuff_err);

      // 4. Lossless TX -> RX destuffer round-trip for every arbitrary bit stream
      assert (sb_cnt < 4'd7);
      if (rx_accept) begin
        assert (sb_cnt > 4'd0);
        assert (rx_bit == sb_mem[sb_rd]);
      end

      // 5. Reachability covers
      cover (saw_stuff_after_5_zeros);
      cover (saw_stuff_after_5_ones);
      cover (saw_stuff_after_5_zeros && saw_stuff_after_5_ones);
      cover (saw_chained_stuff);
      cover (saw_worst_case_pat);
      cover (saw_worst_case_pat && saw_stuff_after_5_zeros && saw_stuff_after_5_ones && saw_chained_stuff);
      cover (saw_worst_case_pat && (rx_bits_total >= 5'd15) && (stuff_total >= 4'd2));
    end
  end
`endif

endmodule
`default_nettype wire
