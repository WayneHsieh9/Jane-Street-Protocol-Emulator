// ChronoWire Hardware Edge-Timestamp Capture FIFO (Arch v2 P7)
// Zero-SM-overhead logic-analyzer mode with a parameterized delta FIFO (default 32x8b).
//
// Entry format: {level, delta[6:0]}
//   - delta[6:0] = 0..126 : clock cycles elapsed since last captured event.
//   - delta[6:0] = 7'h7F  : rollover heartbeat emitted every 127 idle cycles
//                           so long gaps never lose total elapsed time.
//   - level               : sampled signal level at the edge (or current
//                           level on a rollover heartbeat).
//
// Source select (src_fe):
//   - 0: raw pin in_bus_raw[pin_sel] (0..15) with 1-FF edge detect.
//   - 1: fe_edge_det[sm_sel] (SM0/SM1) with registered fe_rx_dp[sm_sel] level.
//
// Polarity mode:
//   - 2'b00: both edges
//   - 2'b01: rising edge only
//   - 2'b10: falling edge only
//   - 2'b11: disabled / reserved
//
// SPDX-License-Identifier: Apache-2.0
`default_nettype none

module cw_edge_cap #(
  parameter int DEPTH = 32,
  parameter int CNT_W = 6
) (
  input  logic        clk,
  input  logic        rst_n,

  // Control / configuration (from CSR 0x0A EDGE_CAP_CTRL & 0x0B EDGE_CAP_PIN)
  input  logic        en,          // CTRL[0]: enable capture (0 stops & resets delta)
  input  logic        src_fe,      // CTRL[1]: 0=raw pin, 1=FE edge_det
  input  logic        sm_sel,      // CTRL[2]: 0=SM0, 1=SM1 (when src_fe=1)
  input  logic [1:0]  mode,        // CTRL[4:3]: 00=both, 01=rise, 10=fall, 11=disabled
  input  logic        clr,         // CTRL[5]: 1-cycle clear FIFO, delta, and ovf_q
  input  logic        ovf_w1c,     // CTRL[6]: 1-cycle W1C strobe for ovf_q
  input  logic [3:0]  pin_sel,     // EDGE_CAP_PIN[3:0]: pin index 0..15 (when src_fe=0)

  // Capture inputs
  input  logic [15:0] in_bus_raw,  // Raw external input bus
  input  logic [1:0]  fe_edge_det, // Per-SM front-end 1-cycle edge_det pulses
  input  logic [1:0]  fe_rx_dp,    // Per-SM front-end D+ / single-ended RX input

  // Host read port (CSR 0x0C EDGE_CAP_DATA)
  input  logic        pop,         // 1-cycle pop strobe on read of 0x0C
  output logic [7:0]  rd_data,     // FWFT {level, delta[6:0]}; 8'h00 when empty

  // Status (CSR 0x0D EDGE_CAP_STAT & CTRL[6])
  output logic [CNT_W-1:0] count,  // 0..DEPTH
  output logic             empty,
  output logic             ovf
);

  localparam int EC_DATA_W = 8;

  // Input selection
  logic raw_pin_sel;
  logic fe_dp_sel;
  logic fe_ev_sel;
  logic cur_in;

  assign raw_pin_sel = in_bus_raw[pin_sel];
  assign fe_dp_sel   = sm_sel ? fe_rx_dp[1]    : fe_rx_dp[0];
  assign fe_ev_sel   = sm_sel ? fe_edge_det[1] : fe_edge_det[0];
  assign cur_in      = src_fe ? fe_dp_sel      : raw_pin_sel;

  // 1-FF signal register & edge detection
  // - In pin mode (src_fe=0): primed_q suppresses a false edge on the first
  //   cycle after enable/clear; sig_q tracks cur_in while disabled so enabling
  //   on an idle-high line never emits a spurious rising edge.
  // - In FE mode (src_fe=1): sig_q is 1-cycle delayed fe_rx_dp, aligning with
  //   cw_front_end.rx_dp_q when fe_edge_det pulses.
  logic sig_q;
  logic primed_q;
  logic [6:0] delta_q;
  logic ovf_q;

  logic active;
  logic pin_rise;
  logic pin_fall;
  logic ev_lvl;
  logic ev_match;
  logic rollover;
  logic push_req;
  logic [7:0] push_data;
  logic fifo_full;

  assign active   = en && (mode != 2'b11);
  assign pin_rise = primed_q &&  raw_pin_sel && !sig_q;
  assign pin_fall = primed_q && !raw_pin_sel &&  sig_q;
  assign ev_lvl   = src_fe ? sig_q : raw_pin_sel;

  always_comb begin
    ev_match = 1'b0;
    if (active) begin
      if (src_fe) begin
        case (mode)
          2'b00:   ev_match = fe_ev_sel;
          2'b01:   ev_match = fe_ev_sel &&  sig_q;
          2'b10:   ev_match = fe_ev_sel && !sig_q;
          default: ev_match = 1'b0;
        endcase
      end else begin
        case (mode)
          2'b00:   ev_match = pin_rise || pin_fall;
          2'b01:   ev_match = pin_rise;
          2'b10:   ev_match = pin_fall;
          default: ev_match = 1'b0;
        endcase
      end
    end
  end

  assign rollover  = active && (delta_q == 7'h7F);
  assign push_req  = ev_match || rollover;
  assign push_data = {ev_lvl, delta_q};
  assign ovf       = ovf_q;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      sig_q    <= 1'b0;
      primed_q <= 1'b0;
      delta_q  <= 7'd0;
      ovf_q    <= 1'b0;
    end else if (clr) begin
      sig_q    <= cur_in;
      primed_q <= 1'b0;
      delta_q  <= 7'd0;
      ovf_q    <= 1'b0;
    end else begin
      // Sticky overflow (new drop wins over simultaneous W1C)
      if (push_req && fifo_full) begin
        ovf_q <= 1'b1;
      end else if (ovf_w1c) begin
        ovf_q <= 1'b0;
      end

      sig_q <= cur_in;

      if (!active) begin
        primed_q <= 1'b0;
        delta_q  <= 7'd0;
      end else begin
        primed_q <= 1'b1;
        if (push_req) begin
          delta_q <= 7'd1;
        end else begin
          delta_q <= delta_q + 7'd1;
        end
      end
    end
  end

  cw_fifo #(
    .DEPTH  (DEPTH),
    .DATA_W (EC_DATA_W),
    .CNT_W  (CNT_W)
  ) u_fifo (
    .clk     (clk),
    .rst_n   (rst_n),
    .clr     (clr),
    .push    (push_req),
    .wr_data (push_data),
    .pop     (pop),
    .rd_data (rd_data),
    .full    (fifo_full),
    .empty   (empty),
    .count   (count)
  );

endmodule
`default_nettype wire
