// SymbiYosys formal verification wrapper for cw_edge_cap (src/cw_edge_cap.sv)
// Arch v2 P7: Zero-SM-overhead hardware edge-timestamp capture FIFO (8x8b)
// SPDX-License-Identifier: Apache-2.0
//
// Verifies strict architectural invariants against src/cw_edge_cap.sv:
//   1. Reset clears count == 0, empty == 1, ovf == 0, rd_data == 8'h00.
//   2. Synchronous clr clears count == 0, empty == 1, ovf == 0, rd_data == 8'h00.
//   3. Disabled (en == 0 or mode == 2'b11) never pushes and preserves count
//      (unless popped on non-empty or cleared).
//   4. Pop on empty returns 8'h00 and keeps count == 0 (no underflow when no push).
//   5. Pop without push decrements count by 1 (when !empty).
//   6. Push while full drops entry (no overwrite) and sets sticky ovf == 1;
//      ovf stays 1 until clr or ovf_w1c, and simultaneous overflow beats ovf_w1c.
//   7. Idle rollover emits {ev_lvl, 7'h7F} (delta == 127) cleanly without skipping.
//   8. Rising/falling/both mode filtering matches edge polarity exactly in both
//      raw pin mode (src_fe == 0) and FE edge_det mode (src_fe == 1).
//   9. Full 8x8b FWFT shadow-queue data integrity for all captured entries.
`default_nettype none

module cw_edge_cap_formal (
    input  wire        clk,
    input  wire        rst_n,

    input  wire        en,
    input  wire        src_fe,
    input  wire        sm_sel,
    input  wire [1:0]  mode,
    input  wire        clr,
    input  wire        ovf_w1c,
    input  wire [3:0]  pin_sel,

    input  wire [15:0] in_bus_raw,
    input  wire [1:0]  fe_edge_det,
    input  wire [1:0]  fe_rx_dp,

    input  wire        pop,
    output wire [7:0]  rd_data,
    output wire [3:0]  count,
    output wire        empty,
    output wire        ovf
);

  // Unit Under Verification (src/cw_edge_cap.sv; bounded to 8x8b for fast PDR proof,
  // default top-level instantiation uses DEPTH=32, CNT_W=6)
  cw_edge_cap #(
      .DEPTH (8),
      .CNT_W (4)
  ) dut (
      .clk         (clk),
      .rst_n       (rst_n),
      .en          (en),
      .src_fe      (src_fe),
      .sm_sel      (sm_sel),
      .mode        (mode),
      .clr         (clr),
      .ovf_w1c     (ovf_w1c),
      .pin_sel     (pin_sel),
      .in_bus_raw  (in_bus_raw),
      .fe_edge_det (fe_edge_det),
      .fe_rx_dp    (fe_rx_dp),
      .pop         (pop),
      .rd_data     (rd_data),
      .count       (count),
      .empty       (empty),
      .ovf         (ovf)
  );

`ifdef FORMAL
  localparam int EC_DEPTH = 8;

  reg f_past_valid = 1'b0;
  always @(posedge clk) begin
    f_past_valid <= 1'b1;
  end

  always @(*) begin
    if (!f_past_valid) begin
      assume (!rst_n);
    end
  end

  // Architectural shadow model matching cw_edge_cap spec
  reg       ref_sig_q;
  reg       ref_primed_q;
  reg [6:0] ref_delta_q;
  reg       ref_ovf_q;
  reg [7:0] ref_q [0:EC_DEPTH-1];
  reg [2:0] ref_wr;
  reg [2:0] ref_rd;
  reg [3:0] ref_cnt;

  // Independent idle-cycle tracker (counts active cycles without edge match)
  reg [7:0] idle_cycles;
  reg       saw_rollover_push;
  reg       saw_rollover_rd;
  reg       saw_ovf;
  reg       saw_w1c_clear;
  reg       saw_fe_rise;
  reg       saw_fe_fall;

  wire ref_raw_pin   = in_bus_raw[pin_sel];
  wire ref_fe_dp     = sm_sel ? fe_rx_dp[1]    : fe_rx_dp[0];
  wire ref_fe_ev     = sm_sel ? fe_edge_det[1] : fe_edge_det[0];
  wire ref_cur_in    = src_fe ? ref_fe_dp      : ref_raw_pin;
  wire ref_active    = en && (mode != 2'b11);
  wire ref_pin_rise  = ref_primed_q &&  ref_raw_pin && !ref_sig_q;
  wire ref_pin_fall  = ref_primed_q && !ref_raw_pin &&  ref_sig_q;
  wire ref_ev_lvl    = src_fe ? ref_sig_q : ref_raw_pin;

  reg ref_ev_match;
  always @(*) begin
    ref_ev_match = 1'b0;
    if (ref_active) begin
      if (src_fe) begin
        case (mode)
          2'b00:   ref_ev_match = ref_fe_ev;
          2'b01:   ref_ev_match = ref_fe_ev &&  ref_sig_q;
          2'b10:   ref_ev_match = ref_fe_ev && !ref_sig_q;
          default: ref_ev_match = 1'b0;
        endcase
      end else begin
        case (mode)
          2'b00:   ref_ev_match = ref_pin_rise || ref_pin_fall;
          2'b01:   ref_ev_match = ref_pin_rise;
          2'b10:   ref_ev_match = ref_pin_fall;
          default: ref_ev_match = 1'b0;
        endcase
      end
    end
  end

  wire       ref_rollover    = ref_active && (ref_delta_q == 7'h7F);
  wire       ref_push_req    = ref_ev_match || ref_rollover;
  wire [7:0] ref_push_data   = {ref_ev_lvl, ref_delta_q};
  wire       ref_full        = (ref_cnt == 4'd8);
  wire       ref_empty       = (ref_cnt == 4'd0);
  wire       ref_accept_push = ref_push_req && !ref_full;
  wire       ref_accept_pop  = pop && !ref_empty;

  integer i;
  always @(posedge clk) begin
    if (!rst_n) begin
      ref_sig_q         <= 1'b0;
      ref_primed_q      <= 1'b0;
      ref_delta_q       <= 7'd0;
      ref_ovf_q         <= 1'b0;
      ref_wr            <= 3'd0;
      ref_rd            <= 3'd0;
      ref_cnt           <= 4'd0;
      idle_cycles       <= 8'd0;
      saw_rollover_push <= 1'b0;
      saw_rollover_rd   <= 1'b0;
      saw_ovf           <= 1'b0;
      saw_w1c_clear     <= 1'b0;
      saw_fe_rise       <= 1'b0;
      saw_fe_fall       <= 1'b0;
      for (i = 0; i < EC_DEPTH; i = i + 1) begin
        ref_q[i] <= 8'h00;
      end
    end else if (clr) begin
      ref_sig_q    <= ref_cur_in;
      ref_primed_q <= 1'b0;
      ref_delta_q  <= 7'd0;
      ref_ovf_q    <= 1'b0;
      ref_wr       <= 3'd0;
      ref_rd       <= 3'd0;
      ref_cnt      <= 4'd0;
      idle_cycles  <= 8'd0;
      for (i = 0; i < EC_DEPTH; i = i + 1) begin
        ref_q[i] <= 8'h00;
      end
    end else begin
      if (ref_push_req && ref_full) begin
        ref_ovf_q <= 1'b1;
        saw_ovf   <= 1'b1;
      end else if (ovf_w1c) begin
        if (ref_ovf_q) begin
          saw_w1c_clear <= 1'b1;
        end
        ref_ovf_q <= 1'b0;
      end

      ref_sig_q <= ref_cur_in;

      if (!ref_active) begin
        ref_primed_q <= 1'b0;
        ref_delta_q  <= 7'd0;
        idle_cycles  <= 8'd0;
      end else begin
        ref_primed_q <= 1'b1;
        if (ref_push_req) begin
          ref_delta_q <= 7'd1;
          idle_cycles <= 8'd1;
          if (ref_rollover && !ref_full) begin
            saw_rollover_push <= 1'b1;
          end
        end else begin
          ref_delta_q <= ref_delta_q + 7'd1;
          idle_cycles <= idle_cycles + 8'd1;
        end
      end

      if (src_fe && ref_ev_match && !ref_full) begin
        if (ref_ev_lvl) saw_fe_rise <= 1'b1;
        else            saw_fe_fall <= 1'b1;
      end

      if (ref_accept_push) begin
        ref_q[ref_wr] <= ref_push_data;
        ref_wr        <= ref_wr + 3'd1;
      end
      if (ref_accept_pop) begin
        ref_rd <= ref_rd + 3'd1;
      end
      case ({ref_accept_push, ref_accept_pop})
        2'b10:   ref_cnt <= ref_cnt + 4'd1;
        2'b01:   ref_cnt <= ref_cnt - 4'd1;
        default: ref_cnt <= ref_cnt;
      endcase

      if (!ref_empty && (ref_q[ref_rd][6:0] == 7'h7F)) begin
        saw_rollover_rd <= 1'b1;
      end
    end
  end

  // Formal assertions and covers
  always @(posedge clk) begin
    // 1. Reset clears count == 0, empty == 1, ovf == 0, rd_data == 8'h00
    if (f_past_valid && !$past(rst_n)) begin
      assert (count   == 4'd0);
      assert (empty   == 1'b1);
      assert (ovf     == 1'b0);
      assert (rd_data == 8'h00);
    end

    if (rst_n) begin
      // 2. Structural FIFO & shadow-model consistency (exact FWFT integrity)
      assert (count <= 4'd8);
      assert (count == ref_cnt);
      assert (empty == (count == 4'd0));
      assert (ovf   == ref_ovf_q);
      if (empty) begin
        assert (rd_data == 8'h00);
      end else begin
        assert (rd_data == ref_q[ref_rd]);
      end

      // 3. Synchronous clr restores empty state and clears overflow
      if (f_past_valid && $past(rst_n) && $past(clr)) begin
        assert (count   == 4'd0);
        assert (empty   == 1'b1);
        assert (ovf     == 1'b0);
        assert (rd_data == 8'h00);
      end

      // 4. Disabled (en == 0 or mode == 2'b11) never pushes and preserves count
      if (f_past_valid && $past(rst_n) && !$past(clr) && !$past(ref_active)) begin
        if (!$past(pop)) begin
          assert (count == $past(count));
        end else if ($past(empty)) begin
          assert (count == 4'd0);
        end else begin
          assert (count == ($past(count) - 4'd1));
        end
      end

      // 5. Pop on empty returns 8'h00 and never underflows
      if (empty && pop) begin
        assert (rd_data == 8'h00);
      end
      if (f_past_valid && $past(rst_n) && !$past(clr) &&
          $past(empty) && $past(pop) && !$past(ref_push_req)) begin
        assert (count == 4'd0);
        assert (empty == 1'b1);
        assert (rd_data == 8'h00);
      end
      if (f_past_valid && $past(rst_n) && !$past(clr) &&
          $past(empty) && $past(pop) && $past(ref_push_req)) begin
        assert (count == 4'd1);
        assert (rd_data == $past(ref_push_data));
      end

      // 6. Pop without push decrements count by 1
      if (f_past_valid && $past(rst_n) && !$past(clr) &&
          !$past(empty) && $past(pop) && !$past(ref_push_req)) begin
        assert (count == ($past(count) - 4'd1));
      end

      // 7. Push while full drops entry and sets sticky ovf == 1
      //    (and simultaneous overflow beats ovf_w1c)
      if (f_past_valid && $past(rst_n) && !$past(clr) &&
          $past(ref_full) && $past(ref_push_req)) begin
        assert (ovf == 1'b1);
        if (!$past(pop)) begin
          assert (count   == 4'd8);
          assert (rd_data == $past(rd_data));
        end else begin
          assert (count   == 4'd7);
          assert (rd_data == $past(ref_q[ref_rd + 3'd1]));
        end
      end

      // 8. Sticky overflow hold & W1C clear (when no simultaneous overflow)
      if (f_past_valid && $past(rst_n) && !$past(clr)) begin
        if ($past(ovf) && !$past(ovf_w1c)) begin
          assert (ovf == 1'b1);
        end
        if ($past(ovf_w1c) && !($past(ref_full) && $past(ref_push_req))) begin
          assert (ovf == 1'b0);
        end
      end

      // 9. Idle rollover heartbeat emits 7'h7F (delta == 127) cleanly without skipping
      if (ref_active) begin
        assert (idle_cycles <= 8'd127);
        assert (ref_delta_q == idle_cycles[6:0]);
      end
      if (f_past_valid && $past(rst_n) && !$past(clr) &&
          $past(ref_rollover) && !$past(ref_full)) begin
        assert (ref_delta_q == 7'd1);
        assert ($past(ref_push_data[6:0]) == 7'h7F);
        if ($past(empty)) begin
          assert (rd_data == $past(ref_push_data));
          assert (rd_data[6:0] == 7'h7F);
        end
      end

      // 10. Rising/falling/both mode filtering polarity checks
      if (f_past_valid && $past(rst_n) && !$past(clr) && $past(ref_active) && !$past(ref_rollover)) begin
        if (!$past(src_fe)) begin
          if ($past(mode) == 2'b01 && !$past(ref_pin_rise) && !$past(pop)) begin
            assert (count == $past(count));
          end
          if ($past(mode) == 2'b10 && !$past(ref_pin_fall) && !$past(pop)) begin
            assert (count == $past(count));
          end
          if ($past(mode) == 2'b01 && $past(ref_pin_rise) && !$past(ref_full) && !$past(pop)) begin
            assert (count == ($past(count) + 4'd1));
          end
          if ($past(mode) == 2'b10 && $past(ref_pin_fall) && !$past(ref_full) && !$past(pop)) begin
            assert (count == ($past(count) + 4'd1));
          end
          if ($past(mode) == 2'b00 && ($past(ref_pin_rise) || $past(ref_pin_fall)) &&
              !$past(ref_full) && !$past(pop)) begin
            assert (count == ($past(count) + 4'd1));
          end
        end else begin
          if ($past(mode) == 2'b01 && !($past(ref_fe_ev) && $past(ref_sig_q)) && !$past(pop)) begin
            assert (count == $past(count));
          end
          if ($past(mode) == 2'b10 && !($past(ref_fe_ev) && !$past(ref_sig_q)) && !$past(pop)) begin
            assert (count == $past(count));
          end
          if ($past(mode) == 2'b00 && !$past(ref_fe_ev) && !$past(pop)) begin
            assert (count == $past(count));
          end
        end
      end

      // 11. Reachability covers
      // Normal edge push (non-rollover)
      cover (!src_fe && ref_ev_match && !ref_rollover && !ref_full);
      // Raw pin rising-only and falling-only capture
      cover (!src_fe && (mode == 2'b01) && ref_pin_rise && !ref_full);
      cover (!src_fe && (mode == 2'b10) && ref_pin_fall && !ref_full);
      // Rollover heartbeat pushed AND visible at FIFO head
      cover (saw_rollover_push);
      cover (saw_rollover_rd && !empty && (rd_data[6:0] == 7'h7F));
      // Full / overflow and simultaneous overflow + W1C priority
      cover (ref_full && ref_push_req && !clr);
      cover (ref_full && ref_push_req && ovf_w1c && !clr);
      // W1C clear of sticky overflow
      cover (saw_ovf && saw_w1c_clear && !ovf);
      // FE-mode edge capture (both rising and falling levels)
      cover (src_fe && ref_ev_match && !ref_full);
      cover (saw_fe_rise && saw_fe_fall);
    end
  end
`endif

endmodule
`default_nettype wire
