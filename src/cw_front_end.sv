// ChronoWire Composable Per-SM Front-End Conditioning Slice
// (Line Codec + Bit Stuffer/Destuffer + Micro-DPLL + Differential/SE0/EOP)
// Follows docs/architecture.md (v1.0) and src/cw_pkg.sv
// SPDX-License-Identifier: Apache-2.0
`default_nettype none

module cw_front_end (
  input  wire        clk,
  input  wire        rst_n,

  // Per-SM configuration (unpacked from sm_cfg_t for Icarus/Yosys compatibility)
  input  wire [1:0]  codec_mode,      // CODEC_RAW / CODEC_NRZI / CODEC_MANCH
  input  wire        diff_en,         // Differential D+/D- pair mode
  input  wire        inv_tx,          // Invert TX line polarity
  input  wire        inv_rx,          // Invert RX line polarity
  input  wire        fe_tx_en,        // Enable TX front-end
  input  wire        fe_rx_en,        // Enable RX front-end
  input  wire        dpll_en,         // Enable Micro-DPLL edge resync
  input  wire [2:0]  stuff_n,         // Bit stuffing threshold (0=off, 1..7)
  input  wire        stuff_pol,       // Match bit polarity triggering stuff bit
  input  wire        stuff_both_pol,  // 1=dual-polarity run stuffing (ISO 11898 CAN 2.0)
  input  wire [2:0]  dpll_gain,       // Phase-nudge gain (0..7)
  input  wire [15:0] fe_period_q8_4,  // Bit period in Q12.4/Q8.4 clk cycles/bit

  // Error clear pulse (clears sticky stuff_err and dpll_unlock)
  input  wire        clr_err,

  // Transmit interface (from SM)
  input  wire        tx_valid,        // Upstream TX word/bit valid
  input  wire        tx_bit,          // Upstream TX bit 0 (first transmitted)
  input  wire [6:0]  tx_data_hi,      // Upstream TX bits [7:1] (for multi-bit OUT FE_TX, N)
  input  wire [2:0]  tx_cnt_m1,       // Bits to transmit minus 1 (0=1 bit, 7=8 bits)
  input  wire        tx_flush,        // Pulse: reset TX stuffer/codec/timing
  input  wire        tx_eop,          // Pulse: emit SE0 EOP (2b SE0 + 1b J)
  output logic       tx_ready,        // Ready to accept tx_bit / tx_data_hi

  // Transmit pin outputs (to pin/loopback matrix)
  output logic       fe_out_val,      // 1 while FE TX is actively driving
  output logic       fe_out_dp,       // D+ (or single-ended) output
  output logic       fe_out_dm,       // D- output (0 during SE0 or !diff_en)
  output logic       fe_out_oe_n,     // Active-low output enable

  // Receive pin inputs (from pin/loopback matrix)
  input  wire        rx_dp_in,        // D+ (or single-ended) input
  input  wire        rx_dm_in,        // D- input

  // Receive interface & status events (to SM / CSR)
  output logic       rx_bit_valid,    // 1-cycle pulse: decoded & destuffed bit
  output logic       rx_bit,          // Decoded data bit
  output logic       rx_byte_valid,   // 1-cycle pulse: 8 data bits assembled (LSB-first)
  output logic [7:0] rx_byte,         // Assembled byte (LSB-first)
  output logic       se0_det,         // Differential SE0 (~D+ & ~D-)
  output logic       rx_eop,          // 1-cycle pulse: SE0 followed by return to idle
  output logic       edge_det,        // 1-cycle pulse: physical wire edge detected
  output logic       stuff_err,       // Sticky: missing stuff bit
  output logic       dpll_lock,       // Micro-DPLL locked indicator
  output logic       dpll_unlock,     // Sticky: DPLL phase slip / unlock event
  output logic       arb_lost         // Sticky: CAN/I2C arbitration loss (tx=1, rx=0)
);
  // =========================================================================
  // Shared bit-period timing helpers (Q12.4: 1 clk cycle = 16'h0010)
  // Registered from static CSR config to keep combinational paths short.
  // =========================================================================
  logic [15:0] bit_period_d;
  logic [15:0] half_period_d;
  logic [15:0] tx_step_period_d;
  logic [15:0] bit_period_q;
  logic [15:0] bit_period_m1_q;
  logic [15:0] tx_step_m1_q;
  logic [16:0] half_period_q;
  logic [16:0] qtr_period_q;
  logic [16:0] three_qtr_q;
  logic [16:0] manch_win_max_q;

  always_comb begin
    // Clamp minimum period to 1.0 clk cycle (0x0010)
    bit_period_d  = (fe_period_q8_4 < 16'h0010) ? 16'h0010 : fe_period_q8_4;
    half_period_d = {1'b0, bit_period_d[15:1]};
    if (codec_mode == cw_pkg::CODEC_MANCH) begin
      tx_step_period_d = (half_period_d < 16'h0010) ? 16'h0010 : half_period_d;
    end else begin
      tx_step_period_d = bit_period_d;
    end
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      bit_period_q    <= 16'h0280;
      bit_period_m1_q <= 16'h0270;
      tx_step_m1_q    <= 16'h0270;
      half_period_q   <= 17'h00140;
      qtr_period_q    <= 17'h000A0;
      three_qtr_q     <= 17'h001E0;
      manch_win_max_q <= 17'h00320;
    end else begin
      bit_period_q    <= bit_period_d;
      bit_period_m1_q <= bit_period_d - 16'h0010;
      tx_step_m1_q    <= tx_step_period_d - 16'h0010;
      half_period_q   <= {2'b00, bit_period_d[15:1]};
      qtr_period_q    <= {3'b000, bit_period_d[15:2]};
      three_qtr_q     <= {1'b0, bit_period_d} - {3'b000, bit_period_d[15:2]};
      manch_win_max_q <= {1'b0, bit_period_d} + {3'b000, bit_period_d[15:2]};
    end
  end

  // =========================================================================
  // Transmit Path: Bit Stuffer -> Line Codec (RAW/NRZI/MANCH) -> Driver
  // =========================================================================
  localparam logic [1:0] TX_IDLE     = 2'd0;
  localparam logic [1:0] TX_MANCH_H0 = 2'd1;
  localparam logic [1:0] TX_BIT      = 2'd2;
  localparam logic [1:0] TX_EOP      = 2'd3;

  logic [1:0]  tx_state;
  logic [15:0] tx_acc;            // Q12.4 countdown accumulator
  logic [2:0]  tx_stuff_cnt;      // Consecutive match-bit counter (0..7)
  logic        tx_stuff_last_q;   // Previous TX bit for dual-polarity CAN stuffing
  logic        tx_stuff_pending;  // Insert complement bit before next data bit/EOP
  logic [6:0]  tx_shift_q;        // Remaining bits [7:1] from multi-bit OUT FE_TX, N
  logic [2:0]  tx_rem_q;          // Number of queued bits still in tx_shift_q (0..7)
  logic        tx_nrzi_state;     // Current NRZI / idle line level (1 = J/mark)
  logic        tx_cur_bit;        // Active bit level (for Manchester H1)
  logic        tx_out_reg;        // Uninverted TX output bit
  logic        tx_se0_active;     // Force {D+, D-} = 2'b00
  logic [1:0]  tx_eop_cnt;        // 2 -> SE0 bit 1, 1 -> SE0 bit 2, 0 -> J bit
  logic        tx_eop_req;        // Latched tx_eop request during active bit

  logic        tx_tick_q;
  logic [15:0] tx_acc_reload;
  logic [15:0] tx_acc_reload_full;

  always_comb begin
    // Carry fractional remainder across bit boundaries for zero long-term drift
    tx_acc_reload      = tx_acc + tx_step_m1_q;
    tx_acc_reload_full = tx_acc + bit_period_m1_q;

    // Ready whenever TX enabled and current bit/word can accept a new bit/word.
    // Uses pre-decoded tx_tick_q so tx_acc[15:4] never feeds SM stall/FIFO paths.
    tx_ready = 1'b0;
    if (fe_tx_en && !tx_eop_req && !tx_stuff_pending && (tx_rem_q == 3'd0)) begin
      if (tx_state == TX_IDLE) begin
        tx_ready = 1'b1;
      end else if ((tx_state == TX_BIT) && tx_tick_q) begin
        tx_ready = 1'b1;
      end
    end
  end

  // Combinational output pin drive (supports single-ended and diff SE0)
  logic tx_drive_bit;

  always_comb begin
    tx_drive_bit = tx_out_reg ^ inv_tx;
    if (tx_se0_active) begin
      fe_out_dp   = 1'b0;
      fe_out_dm   = 1'b0;
      fe_out_val  = 1'b1;
      fe_out_oe_n = 1'b0;
    end else if (fe_tx_en) begin
      fe_out_dp   = tx_drive_bit;
      fe_out_dm   = diff_en ? ~tx_drive_bit : 1'b0;
      fe_out_val  = 1'b1;
      fe_out_oe_n = 1'b0;
    end else begin
      fe_out_dp   = tx_drive_bit;
      fe_out_dm   = diff_en ? ~tx_drive_bit : 1'b0;
      fe_out_val  = 1'b0;
      fe_out_oe_n = 1'b1;
    end
  end

  // Helper: encode a bit through selected line codec
  function automatic logic codec_tx_next_line(
    input logic [1:0] mode,
    input logic       b,
    input logic       nrzi_prev
  );
    begin
      case (mode)
        cw_pkg::CODEC_NRZI:  codec_tx_next_line = b ? nrzi_prev : ~nrzi_prev;
        cw_pkg::CODEC_MANCH: codec_tx_next_line = ~b; // IEEE 802.3 first half: 0=H->L, 1=L->H
        default:             codec_tx_next_line = b;  // CODEC_RAW
      endcase
    end
  endfunction

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      tx_state         <= TX_IDLE;
      tx_acc           <= 16'd0;
      tx_tick_q        <= 1'b1;
      tx_stuff_cnt     <= 3'd0;
      tx_stuff_last_q  <= 1'b0;
      tx_stuff_pending <= 1'b0;
      tx_shift_q       <= 7'd0;
      tx_rem_q         <= 3'd0;
      tx_nrzi_state    <= 1'b1;
      tx_cur_bit       <= 1'b1;
      tx_out_reg       <= 1'b1;
      tx_se0_active    <= 1'b0;
      tx_eop_cnt       <= 2'd0;
      tx_eop_req       <= 1'b0;
    end else if (!fe_tx_en || tx_flush) begin
      tx_state         <= TX_IDLE;
      tx_acc           <= 16'd0;
      tx_tick_q        <= 1'b1;
      tx_stuff_cnt     <= 3'd0;
      tx_stuff_last_q  <= 1'b0;
      tx_stuff_pending <= 1'b0;
      tx_shift_q       <= 7'd0;
      tx_rem_q         <= 3'd0;
      tx_nrzi_state    <= 1'b1;
      tx_cur_bit       <= 1'b1;
      tx_out_reg       <= 1'b1;
      tx_se0_active    <= 1'b0;
      tx_eop_cnt       <= 2'd0;
      tx_eop_req       <= 1'b0;
    end else begin
      // Latch EOP request if it arrives mid-bit
      if (tx_eop && (tx_state != TX_IDLE) && (tx_state != TX_EOP)) begin
        tx_eop_req <= 1'b1;
      end

      case (tx_state)
        TX_IDLE: begin
          tx_se0_active <= 1'b0;
          tx_acc        <= 16'd0;
          tx_tick_q     <= 1'b1;
          if (tx_stuff_pending) begin
            logic sbit;
            sbit             = stuff_both_pol ? ~tx_stuff_last_q : ~stuff_pol;
            tx_stuff_pending <= 1'b0;
            tx_stuff_last_q  <= sbit;
            tx_stuff_cnt     <= (stuff_both_pol && (stuff_n > 3'd1)) ? 3'd1 : 3'd0;
            tx_cur_bit       <= sbit;
            tx_out_reg       <= codec_tx_next_line(codec_mode, sbit, tx_nrzi_state);
            if (codec_mode == cw_pkg::CODEC_NRZI) begin
              tx_nrzi_state <= codec_tx_next_line(codec_mode, sbit, tx_nrzi_state);
            end
            tx_acc    <= tx_step_m1_q;
            tx_tick_q <= (tx_step_m1_q[15:4] == 12'd0);
            tx_state  <= (codec_mode == cw_pkg::CODEC_MANCH) ? TX_MANCH_H0 : TX_BIT;
          end else if (tx_eop || tx_eop_req) begin
            tx_eop_req    <= 1'b0;
            tx_se0_active <= 1'b1;
            tx_eop_cnt    <= 2'd2;
            tx_acc        <= bit_period_m1_q;
            tx_tick_q     <= (bit_period_m1_q[15:4] == 12'd0);
            tx_state      <= TX_EOP;
          end else if (tx_valid) begin
            // Update bit stuffer counter (single-polarity USB/HDLC or dual-polarity CAN)
            if (stuff_n != 3'd0) begin
              if (stuff_both_pol) begin
                tx_stuff_last_q <= tx_bit;
                if ((tx_stuff_cnt != 3'd0) && (tx_bit == tx_stuff_last_q)) begin
                  if ((tx_stuff_cnt + 3'd1) == stuff_n) begin
                    tx_stuff_cnt     <= 3'd0;
                    tx_stuff_pending <= 1'b1;
                  end else begin
                    tx_stuff_cnt <= tx_stuff_cnt + 3'd1;
                  end
                end else if (stuff_n == 3'd1) begin
                  tx_stuff_cnt     <= 3'd0;
                  tx_stuff_pending <= 1'b1;
                end else begin
                  tx_stuff_cnt <= 3'd1;
                end
              end else if (tx_bit == stuff_pol) begin
                if ((tx_stuff_cnt + 3'd1) == stuff_n) begin
                  tx_stuff_cnt     <= 3'd0;
                  tx_stuff_pending <= 1'b1;
                end else begin
                  tx_stuff_cnt <= tx_stuff_cnt + 3'd1;
                end
              end else begin
                tx_stuff_cnt <= 3'd0;
              end
            end else begin
              tx_stuff_cnt <= 3'd0;
            end

            tx_shift_q <= tx_data_hi;
            tx_rem_q   <= tx_cnt_m1;
            tx_cur_bit <= tx_bit;
            tx_out_reg <= codec_tx_next_line(codec_mode, tx_bit, tx_nrzi_state);
            if (codec_mode == cw_pkg::CODEC_NRZI) begin
              tx_nrzi_state <= codec_tx_next_line(codec_mode, tx_bit, tx_nrzi_state);
            end
            tx_acc    <= tx_step_m1_q;
            tx_tick_q <= (tx_step_m1_q[15:4] == 12'd0);
            tx_state  <= (codec_mode == cw_pkg::CODEC_MANCH) ? TX_MANCH_H0 : TX_BIT;
          end
        end

        TX_MANCH_H0: begin
          if (tx_tick_q) begin
            // Second half of IEEE 802.3 Manchester symbol equals data bit
            tx_out_reg <= tx_cur_bit;
            tx_acc     <= tx_acc_reload;
            tx_tick_q  <= (tx_acc_reload[15:4] == 12'd0);
            tx_state   <= TX_BIT;
          end else begin
            tx_acc    <= tx_acc - 16'h0010;
            tx_tick_q <= (tx_acc[15:4] == 12'd1);
          end
        end

        TX_BIT: begin
          if (tx_tick_q) begin
            // Emit any pending stuff bit before queued bits, EOP, or new word (USB 2.0)
            if (tx_stuff_pending) begin
              logic sbit;
              sbit             = stuff_both_pol ? ~tx_stuff_last_q : ~stuff_pol;
              tx_stuff_pending <= 1'b0;
              tx_stuff_last_q  <= sbit;
              tx_stuff_cnt     <= (stuff_both_pol && (stuff_n > 3'd1)) ? 3'd1 : 3'd0;
              tx_cur_bit       <= sbit;
              tx_out_reg       <= codec_tx_next_line(codec_mode, sbit, tx_nrzi_state);
              if (codec_mode == cw_pkg::CODEC_NRZI) begin
                tx_nrzi_state <= codec_tx_next_line(codec_mode, sbit, tx_nrzi_state);
              end
              tx_acc    <= tx_acc_reload;
              tx_tick_q <= (tx_acc_reload[15:4] == 12'd0);
              tx_state  <= (codec_mode == cw_pkg::CODEC_MANCH) ? TX_MANCH_H0 : TX_BIT;
            end else if ((tx_rem_q != 3'd0) || (!(tx_eop || tx_eop_req) && tx_valid)) begin
              logic next_b;
              if (tx_rem_q != 3'd0) begin
                next_b     = tx_shift_q[0];
                tx_shift_q <= {1'b0, tx_shift_q[6:1]};
                tx_rem_q   <= tx_rem_q - 3'd1;
              end else begin
                next_b     = tx_bit;
                tx_shift_q <= tx_data_hi;
                tx_rem_q   <= tx_cnt_m1;
              end

              if (stuff_n != 3'd0) begin
                if (stuff_both_pol) begin
                  tx_stuff_last_q <= next_b;
                  if ((tx_stuff_cnt != 3'd0) && (next_b == tx_stuff_last_q)) begin
                    if ((tx_stuff_cnt + 3'd1) == stuff_n) begin
                      tx_stuff_cnt     <= 3'd0;
                      tx_stuff_pending <= 1'b1;
                    end else begin
                      tx_stuff_cnt <= tx_stuff_cnt + 3'd1;
                    end
                  end else if (stuff_n == 3'd1) begin
                    tx_stuff_cnt     <= 3'd0;
                    tx_stuff_pending <= 1'b1;
                  end else begin
                    tx_stuff_cnt <= 3'd1;
                  end
                end else if (next_b == stuff_pol) begin
                  if ((tx_stuff_cnt + 3'd1) == stuff_n) begin
                    tx_stuff_cnt     <= 3'd0;
                    tx_stuff_pending <= 1'b1;
                  end else begin
                    tx_stuff_cnt <= tx_stuff_cnt + 3'd1;
                  end
                end else begin
                  tx_stuff_cnt <= 3'd0;
                end
              end else begin
                tx_stuff_cnt <= 3'd0;
              end

              tx_cur_bit <= next_b;
              tx_out_reg <= codec_tx_next_line(codec_mode, next_b, tx_nrzi_state);
              if (codec_mode == cw_pkg::CODEC_NRZI) begin
                tx_nrzi_state <= codec_tx_next_line(codec_mode, next_b, tx_nrzi_state);
              end
              tx_acc    <= tx_acc_reload;
              tx_tick_q <= (tx_acc_reload[15:4] == 12'd0);
              tx_state  <= (codec_mode == cw_pkg::CODEC_MANCH) ? TX_MANCH_H0 : TX_BIT;
            end else if (tx_eop || tx_eop_req) begin
              tx_eop_req    <= 1'b0;
              tx_se0_active <= 1'b1;
              tx_eop_cnt    <= 2'd2;
              tx_acc        <= tx_acc_reload_full;
              tx_tick_q     <= (tx_acc_reload_full[15:4] == 12'd0);
              tx_state      <= TX_EOP;
            end else begin
              tx_state  <= TX_IDLE;
              tx_acc    <= 16'd0;
              tx_tick_q <= 1'b1;
            end
          end else begin
            tx_acc    <= tx_acc - 16'h0010;
            tx_tick_q <= (tx_acc[15:4] == 12'd1);
          end
        end

        TX_EOP: begin
          if (tx_tick_q) begin
            if (tx_eop_cnt == 2'd2) begin
              // Second bit time of SE0
              tx_se0_active <= 1'b1;
              tx_eop_cnt    <= 2'd1;
              tx_acc        <= tx_acc_reload_full;
              tx_tick_q     <= (tx_acc_reload_full[15:4] == 12'd0);
            end else if (tx_eop_cnt == 2'd1) begin
              // 1 bit time of idle J after SE0
              tx_se0_active <= 1'b0;
              tx_out_reg    <= 1'b1;
              tx_nrzi_state <= 1'b1;
              tx_eop_cnt    <= 2'd0;
              tx_acc        <= tx_acc_reload_full;
              tx_tick_q     <= (tx_acc_reload_full[15:4] == 12'd0);
            end else begin
              tx_se0_active <= 1'b0;
              tx_out_reg    <= 1'b1;
              tx_nrzi_state <= 1'b1;
              tx_stuff_cnt  <= 3'd0;
              tx_state      <= TX_IDLE;
              tx_acc        <= 16'd0;
              tx_tick_q     <= 1'b1;
            end
          end else begin
            tx_acc    <= tx_acc - 16'h0010;
            tx_tick_q <= (tx_acc[15:4] == 12'd1);
          end
        end

        default: tx_state <= TX_IDLE;
      endcase
    end
  end

  // =========================================================================
  // Receive Path: Input Reg -> SE0/Edge -> Micro-DPLL -> Decoder -> Destuffer
  // =========================================================================
  logic rx_dp_q, rx_dm_q;
  logic rx_dp_prev, rx_dm_prev;
  logic rx_primed;
  logic rx_bit_raw;
  logic se0_raw, se0_prev_q;
  logic se0_seen;

  assign rx_bit_raw = rx_dp_q ^ inv_rx;
  assign se0_raw    = diff_en & (~rx_dp_q) & (~rx_dm_q);
  // Require 2 consecutive cycles of SE0 to reject 1-cycle D+/D- transition skew
  assign se0_det    = se0_raw & se0_prev_q;
  assign edge_det   = fe_rx_en & rx_primed &
                      ((rx_dp_q != rx_dp_prev) || (diff_en && (rx_dm_q != rx_dm_prev)));

  // DPLL phase accumulator (17-bit Q13.4 so 1.25 * T never overflows)
  wire [16:0] bit_period_17  = {1'b0, bit_period_q};
  wire [16:0] half_period_17 = half_period_q;
  wire [16:0] qtr_period_17  = qtr_period_q;
  wire [16:0] three_qtr_17   = three_qtr_q;
  wire [16:0] manch_win_min  = three_qtr_q;
  wire [16:0] manch_win_max  = manch_win_max_q;

  function automatic logic signed [17:0] calc_nudge(
    input logic signed [17:0] err,
    input logic [2:0]         gain
  );
    begin
      case (gain)
        3'd0:    calc_nudge = 18'sd0;
        3'd1:    calc_nudge = err >>> 4;
        3'd2:    calc_nudge = err >>> 3;
        3'd3:    calc_nudge = err >>> 2;
        3'd4:    calc_nudge = err >>> 1;
        3'd5:    calc_nudge = err - (err >>> 2);
        3'd6:    calc_nudge = err - (err >>> 3);
        default: calc_nudge = err; // 3'd7: full snap
      endcase
    end
  endfunction

  // Complementary error: err - nudge(err), so (rx_phase + nudge - T + 16)
  // simplifies to (16 - calc_rem_err(T - rx_phase, gain)) with no extra adder.
  function automatic logic signed [17:0] calc_rem_err(
    input logic signed [17:0] err,
    input logic [2:0]         gain
  );
    begin
      case (gain)
        3'd0:    calc_rem_err = err;
        3'd1:    calc_rem_err = err - (err >>> 4);
        3'd2:    calc_rem_err = err - (err >>> 3);
        3'd3:    calc_rem_err = err - (err >>> 2);
        3'd4:    calc_rem_err = err - (err >>> 1);
        3'd5:    calc_rem_err = err >>> 2;
        3'd6:    calc_rem_err = err >>> 3;
        default: calc_rem_err = 18'sd0; // 3'd7: full snap
      endcase
    end
  endfunction

  logic [16:0] rx_phase;
  logic        rx_active;
  logic        rx_sampled;
  logic        rx_manch_first;
  logic        rx_manch_pend_q;
  logic        rx_manch_bit0_q;
  logic        rx_nrzi_prev;
  logic [2:0]  rx_stuff_cnt;
  logic        rx_stuff_last_q;
  logic [2:0]  rx_bit_cnt;
  logic [6:0]  rx_byte_shift_q;
  logic [1:0]  rx_good_cnt;
  logic [3:0]  rx_idle_bits_q;

  // Combinational DPLL phase-error calculation for RAW/NRZI and Manchester
  logic signed [17:0] dpll_err_late;
  logic signed [17:0] dpll_err_nrzi;
  logic signed [17:0] dpll_nudge_nrzi;
  logic signed [17:0] rx_phase_nudged_nrzi;
  logic signed [17:0] dpll_rem_manch;
  logic signed [17:0] rx_phase_nudged_manch;
  logic [16:0]        rx_phase_inc;

  always_comb begin
    rx_phase_inc  = rx_phase + 17'h00010;
    dpll_err_late = $signed({1'b0, bit_period_17}) - $signed({1'b0, rx_phase});

    if (rx_phase < half_period_17) begin
      dpll_err_nrzi = -$signed({1'b0, rx_phase});
    end else begin
      dpll_err_nrzi = dpll_err_late;
    end
    dpll_nudge_nrzi      = dpll_en ? calc_nudge(dpll_err_nrzi, dpll_gain) : 18'sd0;
    rx_phase_nudged_nrzi = $signed({1'b0, rx_phase_inc}) + dpll_nudge_nrzi;

    dpll_rem_manch        = dpll_en ? calc_rem_err(dpll_err_late, dpll_gain) : 18'sd0;
    rx_phase_nudged_manch = 18'sd16 - dpll_rem_manch;
  end

  // Sampled decoded bit event (combinational feed into destuffer/byte packer)
  logic rx_raw_bit_ev;
  logic rx_raw_bit_val;

  always_comb begin
    rx_raw_bit_ev  = 1'b0;
    rx_raw_bit_val = 1'b0;

    if (fe_rx_en && rx_primed && !se0_det) begin
      if (codec_mode == cw_pkg::CODEC_MANCH) begin
        if (edge_det && rx_active && rx_manch_first &&
            (rx_phase >= 17'h00020) && (rx_phase < manch_win_min)) begin
          // False-start recovery: commit the true mid-bit value once (no phantom 0);
          // ignore 1-cycle D+/D- skew bounce (rx_phase == 0x00010).
          rx_raw_bit_ev  = 1'b1;
          rx_raw_bit_val = rx_bit_raw;
        end else if (rx_manch_pend_q && !edge_det && (rx_phase_inc >= manch_win_min)) begin
          // No early edge arrived before 0.75T -> first edge was a true mid-bit
          rx_raw_bit_ev  = 1'b1;
          rx_raw_bit_val = rx_manch_bit0_q;
        end else if (edge_det && rx_active &&
                     (rx_phase >= manch_win_min) && (rx_phase <= manch_win_max)) begin
          // Mid-bit edge: IEEE 802.3 rising=1, falling=0
          rx_raw_bit_ev  = 1'b1;
          rx_raw_bit_val = rx_bit_raw;
        end
      end else begin
        // CODEC_RAW / CODEC_NRZI: sample at mid-bit center
        if (rx_active && !rx_sampled && (rx_phase >= half_period_17)) begin
          rx_raw_bit_ev  = 1'b1;
          if (codec_mode == cw_pkg::CODEC_NRZI) begin
            rx_raw_bit_val = (rx_bit_raw == rx_nrzi_prev) ? 1'b1 : 1'b0;
          end else begin
            rx_raw_bit_val = rx_bit_raw;
          end
        end
      end
    end
  end

  // Sequential RX state, DPLL, destuffer, byte assembler, sticky error flags
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      rx_dp_q       <= 1'b1;
      rx_dm_q       <= 1'b0;
      rx_dp_prev    <= 1'b1;
      rx_dm_prev    <= 1'b0;
      rx_primed       <= 1'b0;
      se0_prev_q      <= 1'b0;
      se0_seen        <= 1'b0;
      rx_eop          <= 1'b0;
      rx_phase        <= 17'd0;
      rx_active       <= 1'b0;
      rx_sampled      <= 1'b0;
      rx_manch_first  <= 1'b0;
      rx_manch_pend_q <= 1'b0;
      rx_manch_bit0_q <= 1'b0;
      rx_nrzi_prev    <= 1'b1;
      rx_stuff_cnt    <= 3'd0;
      rx_stuff_last_q <= 1'b0;
      rx_bit_cnt      <= 3'd0;
      rx_byte_shift_q <= 7'd0;
      rx_good_cnt     <= 2'd0;
      rx_idle_bits_q  <= 4'd0;
      rx_bit_valid  <= 1'b0;
      rx_bit        <= 1'b0;
      rx_byte_valid <= 1'b0;
      rx_byte       <= 8'd0;
      stuff_err     <= 1'b0;
      dpll_lock     <= 1'b0;
      dpll_unlock   <= 1'b0;
      arb_lost      <= 1'b0;
    end else begin
      // Input register stage (1-cycle deterministic sync)
      rx_dp_q       <= rx_dp_in;
      rx_dm_q       <= rx_dm_in;
      rx_dp_prev    <= rx_dp_q;
      rx_dm_prev    <= rx_dm_q;

      // Default 1-cycle pulses
      rx_bit_valid  <= 1'b0;
      rx_byte_valid <= 1'b0;
      rx_eop        <= 1'b0;

      // Sticky error clear
      if (clr_err) begin
        stuff_err   <= 1'b0;
        dpll_unlock <= 1'b0;
      end
      if (clr_err || !fe_rx_en || !fe_tx_en) begin
        arb_lost <= 1'b0;
      end else if (rx_primed && !se0_det && !se0_seen &&
                   (codec_mode == cw_pkg::CODEC_RAW) &&
                   rx_active && !rx_sampled && (rx_phase >= half_period_17) &&
                   (tx_out_reg == 1'b1) && (rx_bit_raw == 1'b0)) begin
        arb_lost <= 1'b1;
      end

      if (!fe_rx_en || clr_err) begin
        rx_primed       <= 1'b0;
        se0_prev_q      <= 1'b0;
        se0_seen        <= 1'b0;
        rx_phase        <= 17'd0;
        rx_active       <= 1'b0;
        rx_sampled      <= 1'b0;
        rx_manch_first  <= 1'b0;
        rx_manch_pend_q <= 1'b0;
        rx_manch_bit0_q <= 1'b0;
        rx_nrzi_prev    <= rx_bit_raw;
        rx_stuff_cnt    <= 3'd0;
        rx_stuff_last_q <= 1'b0;
        rx_bit_cnt      <= 3'd0;
        rx_byte_shift_q <= 7'd0;
        rx_good_cnt     <= 2'd0;
        rx_idle_bits_q  <= 4'd0;
        dpll_lock       <= 1'b0;
      end else if (!rx_primed) begin
        // Capture idle line level on first enabled cycle to avoid false start edge
        rx_primed       <= 1'b1;
        se0_prev_q      <= 1'b0;
        rx_dp_prev      <= rx_dp_q;
        rx_dm_prev      <= rx_dm_q;
        rx_nrzi_prev    <= rx_bit_raw;
      end else begin
        // Debounce SE0 across 2 consecutive cycles to ignore 1-cycle D+/D- skew
        se0_prev_q <= se0_raw;
        // SE0 / EOP tracking
        if (se0_det) begin
          se0_seen        <= 1'b1;
          rx_active       <= 1'b0;
          rx_sampled      <= 1'b0;
          rx_manch_first  <= 1'b0;
          rx_manch_pend_q <= 1'b0;
          rx_phase        <= 17'd0;
          rx_stuff_cnt    <= 3'd0;
          rx_stuff_last_q <= 1'b0;
          rx_bit_cnt      <= 3'd0;
          rx_byte_shift_q <= 7'd0;
          rx_good_cnt     <= 2'd0;
          rx_idle_bits_q  <= 4'd0;
          dpll_lock       <= 1'b0;
        end else if (se0_seen) begin
          // SE0 ended and returned to idle -> pulse rx_eop and re-sync NRZI ref
          se0_seen     <= 1'b0;
          rx_eop       <= 1'b1;
          rx_nrzi_prev <= rx_bit_raw;
        end else if (codec_mode == cw_pkg::CODEC_MANCH) begin
          // ---------------------------------------------------------------
          // Manchester RX + Micro-DPLL (mid-bit transition lock)
          // ---------------------------------------------------------------
          rx_idle_bits_q <= 4'd0;
          if (!rx_active) begin
            if (edge_det) begin
              // Defer committing bit 0 until 0.75T (or false-start recovery)
              // so a leading edge of a '1' bit never emits a phantom '0' pulse.
              rx_active       <= 1'b1;
              rx_manch_first  <= 1'b1;
              rx_manch_pend_q <= 1'b1;
              rx_manch_bit0_q <= rx_bit_raw;
              rx_phase        <= 17'h00010;
              rx_good_cnt     <= 2'd0;
            end
          end else if (edge_det && rx_manch_first &&
                       (rx_phase >= 17'h00020) && (rx_phase < manch_win_min)) begin
            // IEEE 802.3 false-start recovery: previous edge was a 0.5T leading
            // boundary of a '1' bit (idle H -> L -> H). Re-lock on this true
            // mid-bit edge; rx_raw_bit_ev commits rx_bit_raw cleanly once.
            // Require rx_phase >= 2 clk to ignore 1-cycle D+/D- skew bounce.
            rx_manch_first  <= 1'b0;
            rx_manch_pend_q <= 1'b0;
            rx_phase        <= 17'h00010;
          end else if (rx_manch_pend_q && !edge_det && (rx_phase_inc >= manch_win_min)) begin
            // First edge confirmed as true mid-bit; rx_raw_bit_ev commits bit 0.
            rx_manch_first  <= 1'b0;
            rx_manch_pend_q <= 1'b0;
            rx_phase        <= rx_phase_inc;
          end else if (edge_det && (rx_phase >= manch_win_min) && (rx_phase <= manch_win_max)) begin
            // Valid mid-bit edge: apply DPLL phase correction and track lock
            rx_manch_first  <= 1'b0;
            rx_manch_pend_q <= 1'b0;
            if (rx_phase_nudged_manch < 18'sd0) begin
              rx_phase <= 17'd0;
            end else if (rx_phase_nudged_manch > $signed({1'b0, bit_period_17})) begin
              rx_phase <= bit_period_17;
            end else begin
              rx_phase <= rx_phase_nudged_manch[16:0];
            end

            if (dpll_en) begin
              if (rx_good_cnt != 2'd3) begin
                rx_good_cnt <= rx_good_cnt + 2'd1;
              end
              if (rx_good_cnt >= 2'd1) begin
                dpll_lock <= 1'b1;
              end
            end else begin
              dpll_lock <= 1'b0;
            end
          end else if (rx_phase_inc > manch_win_max) begin
            // Missed mid-bit edge -> drop active/lock so next edge re-locks cleanly
            rx_active       <= 1'b0;
            rx_manch_first  <= 1'b0;
            rx_manch_pend_q <= 1'b0;
            rx_phase        <= 17'd0;
            rx_good_cnt     <= 2'd0;
            if (dpll_lock) begin
              dpll_lock   <= 1'b0;
              dpll_unlock <= 1'b1;
            end
          end else begin
            rx_phase <= rx_phase_inc;
          end
        end else begin
          // ---------------------------------------------------------------
          // RAW / NRZI RX + Micro-DPLL
          // ---------------------------------------------------------------
          if (!rx_active) begin
            rx_idle_bits_q <= 4'd0;
            if (edge_det) begin
              // Preserve rx_nrzi_prev (the pre-edge line level) so the first bit decodes as 0
              rx_active   <= 1'b1;
              rx_sampled  <= 1'b0;
              rx_phase    <= 17'h00010;
              rx_good_cnt <= 2'd0;
            end else begin
              rx_nrzi_prev <= rx_bit_raw;
            end
          end else begin
            // Sample latch when mid-bit crossing executes
            if (!rx_sampled && (rx_phase >= half_period_17)) begin
              rx_sampled   <= 1'b1;
              rx_nrzi_prev <= rx_bit_raw;
            end

            if (edge_det && dpll_en) begin
              rx_idle_bits_q <= 4'd0;
              // Phase-lock quality tracking
              if ((rx_phase <= qtr_period_17) || (rx_phase >= three_qtr_17)) begin
                if (rx_good_cnt != 2'd3) begin
                  rx_good_cnt <= rx_good_cnt + 2'd1;
                end
                if (rx_good_cnt >= 2'd1) begin
                  dpll_lock <= 1'b1;
                end
              end else if (dpll_lock) begin
                dpll_lock   <= 1'b0;
                dpll_unlock <= 1'b1;
                rx_good_cnt <= 2'd0;
              end

              // Nudged phase update with wrap using algebraic identity:
              //   (rx_phase + nudge + 16) - T == 16 - rem_err == rx_phase_nudged_manch
              // Eliminates the chained >= T comparator and - T subtractor.
              if (rx_phase >= half_period_17) begin
                if (rx_phase_nudged_manch >= 18'sd0) begin
                  rx_phase   <= rx_phase_nudged_manch[16:0];
                  rx_sampled <= 1'b0;
                end else begin
                  rx_phase <= rx_phase_nudged_nrzi[16:0];
                end
              end else if (rx_phase_nudged_nrzi < 18'sd0) begin
                rx_phase <= 17'd0;
              end else begin
                rx_phase <= rx_phase_nudged_nrzi[16:0];
              end
            end else begin
              // Free-running phase increment + wrap + H3 auto-idle recovery
              if (!dpll_en) begin
                dpll_lock <= 1'b0;
              end
              if (edge_det) begin
                rx_idle_bits_q <= 4'd0;
                if (rx_phase_inc >= bit_period_17) begin
                  rx_phase   <= rx_phase_inc - bit_period_17;
                  rx_sampled <= 1'b0;
                end else begin
                  rx_phase <= rx_phase_inc;
                end
              end else if (rx_phase_inc >= bit_period_17) begin
                if (rx_idle_bits_q >= 4'd11) begin
                  rx_idle_bits_q  <= 4'd0;
                  rx_active       <= 1'b0;
                  rx_sampled      <= 1'b0;
                  rx_phase        <= 17'd0;
                  rx_stuff_cnt    <= 3'd0;
                  rx_stuff_last_q <= 1'b0;
                  rx_bit_cnt      <= 3'd0;
                  rx_byte_shift_q <= 7'd0;
                  rx_good_cnt     <= 2'd0;
                  dpll_lock       <= 1'b0;
                end else begin
                  rx_idle_bits_q <= rx_idle_bits_q + 4'd1;
                  rx_phase       <= rx_phase_inc - bit_period_17;
                  rx_sampled     <= 1'b0;
                end
              end else begin
                rx_phase <= rx_phase_inc;
              end
            end
          end
        end

        // -----------------------------------------------------------------
        // Bit Destuffer + LSB-first Byte Assembler (shared across all codecs)
        // -----------------------------------------------------------------
        if (rx_raw_bit_ev) begin
          if ((stuff_n != 3'd0) && (rx_stuff_cnt == stuff_n)) begin
            // Expect stuffed complement bit; strip from data stream.
            // In ISO 11898 CAN dual-polarity mode, the stuff bit itself counts
            // as bit 1 of a run of the opposite polarity.
            rx_stuff_last_q <= rx_raw_bit_val;
            rx_stuff_cnt    <= (stuff_both_pol && (stuff_n > 3'd1)) ? 3'd1 : 3'd0;
            if (rx_raw_bit_val != (stuff_both_pol ? ~rx_stuff_last_q : ~stuff_pol)) begin
              stuff_err <= 1'b1;
            end
          end else begin
            // Update consecutive match-bit count
            if (stuff_n != 3'd0) begin
              if (stuff_both_pol) begin
                rx_stuff_last_q <= rx_raw_bit_val;
                if ((rx_stuff_cnt != 3'd0) && (rx_raw_bit_val == rx_stuff_last_q)) begin
                  rx_stuff_cnt <= rx_stuff_cnt + 3'd1;
                end else begin
                  rx_stuff_cnt <= 3'd1;
                end
              end else if (rx_raw_bit_val == stuff_pol) begin
                rx_stuff_cnt <= rx_stuff_cnt + 3'd1;
              end else begin
                rx_stuff_cnt <= 3'd0;
              end
            end else begin
              rx_stuff_cnt <= 3'd0;
            end

            // Emit decoded data bit
            rx_bit_valid <= 1'b1;
            rx_bit       <= rx_raw_bit_val;

            // Assemble byte LSB-first in 7-bit shift register; latch complete
            // byte into rx_byte holding register so next bit never overwrites it.
            if (rx_bit_cnt == 3'd7) begin
              rx_byte       <= {rx_raw_bit_val, rx_byte_shift_q};
              rx_byte_valid <= 1'b1;
              rx_bit_cnt    <= 3'd0;
            end else begin
              rx_byte_shift_q <= {rx_raw_bit_val, rx_byte_shift_q[6:1]};
              rx_bit_cnt      <= rx_bit_cnt + 3'd1;
            end
          end
        end
      end
    end
  end

endmodule
`default_nettype wire
