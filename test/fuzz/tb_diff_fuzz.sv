// Differential Fuzzing Testbench Wrapper for ChronoWire
// Instantiates the real RTL execution stack (cw_imem_sram + 4x cw_fifo +
// cw_sm_barrel + cw_crc_lfsr) plus the minimal pin latch, IRQ matrix,
// crc_hi_sel_q, and SET JMP_BASE_LO writeback mirroring
// tt_um_wayne_protocol_emulator.sv.
//
// SPDX-License-Identifier: Apache-2.0
`default_nettype none
`timescale 1ns/1ps

module tb_diff_fuzz (
  input  logic        clk,
  input  logic        rst_n,
  input  logic        soft_rst,
  input  logic [1:0]  en,
  input  logic        step_pulse,
  input  logic [3:0]  wheel_cfg,
  input  logic        auto_skip,

  // Host IMEM write port (256 x 16 IHP SRAM macro)
  input  logic        imem_wr,
  input  logic [7:0]  imem_waddr,
  input  logic [15:0] imem_wdata,

  // Host CRC register write port (for configuring CRC engine in fuzz tests)
  input  logic        crc_reg_wr,
  input  logic [2:0]  crc_reg_addr,
  input  logic [31:0] crc_reg_wdata,

  // Host FIFO push/pop ports
  input  logic        host_tx_push0,
  input  logic [7:0]  host_tx_wdata0,
  input  logic        host_rx_pop0,
  input  logic        host_tx_push1,
  input  logic [7:0]  host_tx_wdata1,
  input  logic        host_rx_pop1,

  // Host IRQ write-1-to-clear
  input  logic [7:0]  host_irq_w1c,

  // External pin environment
  input  logic [7:0]  ext_uio_out,
  input  logic [7:0]  ext_uio_oe,
  input  logic [7:0]  uio_pullup,
  input  logic [2:0]  ext_ui_in_proto,

  // Per-SM CSR config load (written while soft_rst=0, en=0, or loaded before run)
  input  logic        cfg_load,
  input  logic [15:0] in_cfg0_clkdiv,      in_cfg1_clkdiv,
  input  logic [7:0]  in_cfg0_clkdiv_frac, in_cfg1_clkdiv_frac,
  input  logic [3:0]  in_cfg0_in_base,     in_cfg1_in_base,
  input  logic [3:0]  in_cfg0_out_base,    in_cfg1_out_base,
  input  logic [3:0]  in_cfg0_set_base,    in_cfg1_set_base,
  input  logic [3:0]  in_cfg0_sideset_base,in_cfg1_sideset_base,
  input  logic [2:0]  in_cfg0_out_cnt_m1,  in_cfg1_out_cnt_m1,
  input  logic [2:0]  in_cfg0_set_cnt_m1,  in_cfg1_set_cnt_m1,
  input  logic [1:0]  in_cfg0_sideset_cnt, in_cfg1_sideset_cnt,
  input  logic [3:0]  in_cfg0_jmp_pin,     in_cfg1_jmp_pin,
  input  logic        in_cfg0_od_en,       in_cfg1_od_en,
  input  logic [7:0]  in_cfg0_wrap_top,    in_cfg1_wrap_top,
  input  logic [7:0]  in_cfg0_wrap_bot,    in_cfg1_wrap_bot,
  input  logic [7:0]  in_cfg0_jmp_base,    in_cfg1_jmp_base,
  input  logic        in_cfg0_in_right,    in_cfg1_in_right,
  input  logic        in_cfg0_out_right,   in_cfg1_out_right,
  input  logic        in_cfg0_autopush,    in_cfg1_autopush,
  input  logic        in_cfg0_autopull,    in_cfg1_autopull,
  input  logic [3:0]  in_cfg0_push_thresh, in_cfg1_push_thresh,
  input  logic [3:0]  in_cfg0_status_sel,  in_cfg1_status_sel,

  // Front-end stub inputs (driven deterministically by fuzzer)
  input  logic [7:0]  fe_events0,
  input  logic [7:0]  fe_rx_data0,
  input  logic [7:0]  fe_events1,
  input  logic [7:0]  fe_rx_data1,

  // Architectural state readback (flat vectors for Icarus portability)
  output logic [135:0] dbg_ctx0,
  output logic [135:0] dbg_ctx1,
  output logic [15:0]  dbg_out_bus,
  output logic [7:0]   dbg_uio_oe,
  output logic [7:0]   dbg_uio_in,
  output logic [7:0]   dbg_glb_irq,
  output logic [7:0]   dbg_jmp_base0,
  output logic [7:0]   dbg_jmp_base1,

  // FIFO contents readback (flat packed mem + pointers + count)
  output logic [127:0] dbg_tx0_mem,
  output logic [3:0]   dbg_tx0_rptr,
  output logic [4:0]   dbg_tx0_cnt,
  output logic [127:0] dbg_rx0_mem,
  output logic [3:0]   dbg_rx0_rptr,
  output logic [4:0]   dbg_rx0_cnt,
  output logic [127:0] dbg_tx1_mem,
  output logic [3:0]   dbg_tx1_rptr,
  output logic [4:0]   dbg_tx1_cnt,
  output logic [127:0] dbg_rx1_mem,
  output logic [3:0]   dbg_rx1_rptr,
  output logic [4:0]   dbg_rx1_cnt,

  // Step & CRC status
  output logic         dbg_stalled0,
  output logic         dbg_stalled1,
  output logic         dbg_active_sm,
  output logic         dbg_crc_hi_sel,
  output logic [31:0]  dbg_crc_result,
  output logic [31:0]  dbg_crc_raw
);

  /* verilator lint_off VARHIDDEN */
  localparam int IMEM_ADDR_W = cw_pkg::IMEM_ADDR_W;
  localparam int INSTR_W     = cw_pkg::INSTR_W;
  /* verilator lint_on VARHIDDEN */

  // -------------------------------------------------------------------------
  // Registered per-SM CSRs (with SET JMP_BASE_LO writeback)
  // -------------------------------------------------------------------------
  logic [15:0] cfg_clkdiv_q       [2];
  logic [7:0]  cfg_clkdiv_frac_q  [2];
  logic [3:0]  cfg_in_base_q      [2];
  logic [3:0]  cfg_out_base_q     [2];
  logic [3:0]  cfg_set_base_q     [2];
  logic [3:0]  cfg_sideset_base_q [2];
  logic [2:0]  cfg_out_cnt_m1_q   [2];
  logic [2:0]  cfg_set_cnt_m1_q   [2];
  logic [1:0]  cfg_sideset_cnt_q  [2];
  logic [3:0]  cfg_jmp_pin_q      [2];
  logic        cfg_od_en_q        [2];
  logic [7:0]  cfg_wrap_top_q     [2];
  logic [7:0]  cfg_wrap_bot_q     [2];
  logic [7:0]  cfg_jmp_base_q     [2];
  logic        cfg_in_right_q     [2];
  logic        cfg_out_right_q    [2];
  logic        cfg_autopush_q     [2];
  logic        cfg_autopull_q     [2];
  logic [3:0]  cfg_push_thresh_q  [2];
  logic [3:0]  cfg_status_sel_q   [2];

  logic [7:0]  glb_irq_q;
  logic [15:0] out_bus_q;
  logic [7:0]  uio_oe_q;
  logic        crc_hi_sel_q;

  // Barrel <-> IMEM signals
  logic                   barrel_imem_ren;
  logic [IMEM_ADDR_W-1:0] barrel_imem_addr;
  logic [INSTR_W-1:0]     barrel_imem_rdata;
  logic                   host_imem_gnt, host_imem_rvalid;
  logic                   sm_imem_gnt, sm_imem_rvalid;
  logic [INSTR_W-1:0]     unused_host_rdata;
  wire                    host_imem_busy = imem_wr;

  logic [15:0] sm_pin_out_val0, sm_pin_out_val1;
  logic [15:0] sm_pin_out_we0,  sm_pin_out_we1;
  logic [15:0] sm_pin_dir_val0, sm_pin_dir_val1;
  logic [15:0] sm_pin_dir_we0,  sm_pin_dir_we1;
  logic        sm_pin_od_en0,   sm_pin_od_en1;

  logic [7:0]  tx_rdata0, tx_rdata1;
  logic        tx_empty0, tx_empty1, tx_full0, tx_full1;
  logic [4:0]  tx_count0, tx_count1;
  logic        sm_tx_pop0, sm_tx_pop1;

  logic [7:0]  rx_rdata0, rx_rdata1;
  logic        rx_empty0, rx_empty1, rx_full0, rx_full1;
  logic [4:0]  rx_count0, rx_count1;
  logic        sm_rx_push0, sm_rx_push1;
  logic [7:0]  sm_rx_wdata0, sm_rx_wdata1;

  logic [7:0]  sm_irq_set0, sm_irq_set1;
  logic [7:0]  sm_irq_clr0, sm_irq_clr1;

  logic        sm_fe_tx_valid0, sm_fe_tx_valid1;
  logic [7:0]  sm_fe_tx_data0,  sm_fe_tx_data1;
  logic [2:0]  sm_fe_tx_cnt_m10, sm_fe_tx_cnt_m11;
  logic        sm_fe_tx_bit_we0, sm_fe_tx_bit_we1;
  logic        sm_fe_tx_bit_val0, sm_fe_tx_bit_val1;
  logic        sm_fe_flush0, sm_fe_flush1;
  logic        sm_fe_eop0, sm_fe_eop1;
  logic        sm_fe_clr_err0, sm_fe_clr_err1;

  logic        sm_crc_wr0, sm_crc_wr1;
  logic [7:0]  sm_crc_wdata0, sm_crc_wdata1;
  logic [2:0]  sm_crc_cnt_m10, sm_crc_cnt_m11;
  logic        sm_crc_rst0, sm_crc_rst1;
  logic        sm_crc_sel_we, sm_crc_sel_hi;
  logic [31:0] crc_reg_rdata, crc_result, crc_raw;

  logic        sm_jmp_base_we0, sm_jmp_base_we1;
  logic [4:0]  sm_jmp_base_wd0, sm_jmp_base_wd1;

  logic [IMEM_ADDR_W-1:0] sm_pc_out0, sm_pc_out1;
  logic                   sm_running0, sm_running1;

  // -------------------------------------------------------------------------
  // IMEM (256 x 16 IHP SG13CMOS5L SRAM macro, matching top-level RTL)
  // -------------------------------------------------------------------------
  cw_imem_sram #(
    .ADDR_W (IMEM_ADDR_W),
    .DATA_W (INSTR_W)
  ) u_imem (
    .clk         (clk),
    .rst_n       (rst_n),
    .host_req    (host_imem_busy),
    .host_wr     (imem_wr),
    .host_addr   (imem_waddr),
    .host_wdata  (imem_wdata),
    .host_gnt    (host_imem_gnt),
    .host_rvalid (host_imem_rvalid),
    .host_rdata  (unused_host_rdata),
    .sm_req      (barrel_imem_ren),
    .sm_addr     (barrel_imem_addr),
    .sm_gnt      (sm_imem_gnt),
    .sm_rvalid   (sm_imem_rvalid),
    .sm_rdata    (barrel_imem_rdata)
  );

  // -------------------------------------------------------------------------
  // TX / RX FIFOs (16 x 8-bit)
  // -------------------------------------------------------------------------
  cw_fifo u_tx_fifo0 (
    .clk(clk), .rst_n(rst_n), .clr(soft_rst),
    .push(host_tx_push0), .wr_data(host_tx_wdata0),
    .pop(sm_tx_pop0), .rd_data(tx_rdata0),
    .full(tx_full0), .empty(tx_empty0), .count(tx_count0)
  );

  cw_fifo u_rx_fifo0 (
    .clk(clk), .rst_n(rst_n), .clr(soft_rst),
    .push(sm_rx_push0), .wr_data(sm_rx_wdata0),
    .pop(host_rx_pop0), .rd_data(rx_rdata0),
    .full(rx_full0), .empty(rx_empty0), .count(rx_count0)
  );

  cw_fifo u_tx_fifo1 (
    .clk(clk), .rst_n(rst_n), .clr(soft_rst),
    .push(host_tx_push1), .wr_data(host_tx_wdata1),
    .pop(sm_tx_pop1), .rd_data(tx_rdata1),
    .full(tx_full1), .empty(tx_empty1), .count(tx_count1)
  );

  cw_fifo u_rx_fifo1 (
    .clk(clk), .rst_n(rst_n), .clr(soft_rst),
    .push(sm_rx_push1), .wr_data(sm_rx_wdata1),
    .pop(host_rx_pop1), .rd_data(rx_rdata1),
    .full(rx_full1), .empty(rx_empty1), .count(rx_count1)
  );

  // -------------------------------------------------------------------------
  // Shared GF(2) CRC Engine (same glue as tt_um_wayne_protocol_emulator.sv)
  // -------------------------------------------------------------------------
  wire       sm_crc_any_wr    = sm_crc_wr0 | sm_crc_wr1;
  wire [7:0] sm_crc_wdata_mux = sm_crc_wr0 ? sm_crc_wdata0 : sm_crc_wdata1;
  wire [2:0] sm_crc_cnt_mux   = sm_crc_wr0 ? sm_crc_cnt_m10 : sm_crc_cnt_m11;
  wire       sm_crc_bit_valid = sm_crc_any_wr && (sm_crc_cnt_mux == 3'd0);
  wire       sm_crc_bit       = sm_crc_wdata_mux[0];
  wire       sm_crc_word_v    = sm_crc_any_wr && (sm_crc_cnt_mux != 3'd0);
  wire       sm_crc_rst_any   = sm_crc_rst0 | sm_crc_rst1;

  cw_crc_lfsr u_crc (
    .clk            (clk),
    .rst_n          (rst_n),
    .reg_wr         (crc_reg_wr),
    .reg_addr       (crc_reg_addr),
    .reg_wdata      (crc_reg_wdata),
    .reg_rdata      (crc_reg_rdata),
    .sm_bit_valid   (sm_crc_bit_valid),
    .sm_bit         (sm_crc_bit),
    .sm_word_valid  (sm_crc_word_v),
    .sm_word_data   (sm_crc_wdata_mux),
    .sm_word_cnt_m1 (sm_crc_cnt_mux),
    .sm_rst         (sm_crc_rst_any),
    .crc_result     (crc_result),
    .crc_raw        (crc_raw)
  );

  // -------------------------------------------------------------------------
  // Pin & Wired-AND Resolution (matches tt_um + sim/iss.py _resolve_pins)
  // -------------------------------------------------------------------------
  logic [7:0] uio_in_resolved;
  always_comb begin
    for (int b = 0; b < 8; b++) begin
      if (uio_oe_q[b] && ext_uio_oe[b])
        uio_in_resolved[b] = out_bus_q[b] & ext_uio_out[b];
      else if (uio_oe_q[b])
        uio_in_resolved[b] = out_bus_q[b];
      else if (ext_uio_oe[b])
        uio_in_resolved[b] = ext_uio_out[b];
      else
        uio_in_resolved[b] = uio_pullup[b];
    end
  end
  wire [15:0] in_bus_common = {4'b0000, 1'b0, ext_ui_in_proto, uio_in_resolved};

  // -------------------------------------------------------------------------
  // Barrel-Threaded Execution Engine (wraps cw_sm_exec)
  // -------------------------------------------------------------------------
  cw_sm_barrel #(
    .IMEM_ADDR_W (IMEM_ADDR_W),
    .INSTR_W     (INSTR_W)
  ) u_sm_barrel (
    .clk               (clk),
    .rst_n             (rst_n),
    .soft_rst          (soft_rst),
    .en                (en),
    .step_pulse        (step_pulse),
    .wheel_cfg         (wheel_cfg),
    .auto_skip         (auto_skip),
    .host_imem_busy    (host_imem_busy),
    .imem_ren          (barrel_imem_ren),
    .imem_addr         (barrel_imem_addr),
    .imem_rdata        (barrel_imem_rdata),
    .cfg0_clkdiv       (cfg_clkdiv_q[0]),       .cfg1_clkdiv       (cfg_clkdiv_q[1]),
    .cfg0_clkdiv_frac  (cfg_clkdiv_frac_q[0]),  .cfg1_clkdiv_frac  (cfg_clkdiv_frac_q[1]),
    .cfg0_in_base      (cfg_in_base_q[0]),      .cfg1_in_base      (cfg_in_base_q[1]),
    .cfg0_out_base     (cfg_out_base_q[0]),     .cfg1_out_base     (cfg_out_base_q[1]),
    .cfg0_set_base     (cfg_set_base_q[0]),     .cfg1_set_base     (cfg_set_base_q[1]),
    .cfg0_sideset_base (cfg_sideset_base_q[0]), .cfg1_sideset_base (cfg_sideset_base_q[1]),
    .cfg0_out_cnt_m1   (cfg_out_cnt_m1_q[0]),   .cfg1_out_cnt_m1   (cfg_out_cnt_m1_q[1]),
    .cfg0_set_cnt_m1   (cfg_set_cnt_m1_q[0]),   .cfg1_set_cnt_m1   (cfg_set_cnt_m1_q[1]),
    .cfg0_sideset_cnt  (cfg_sideset_cnt_q[0]),  .cfg1_sideset_cnt  (cfg_sideset_cnt_q[1]),
    .cfg0_jmp_pin      (cfg_jmp_pin_q[0]),      .cfg1_jmp_pin      (cfg_jmp_pin_q[1]),
    .cfg0_od_en        (cfg_od_en_q[0]),        .cfg1_od_en        (cfg_od_en_q[1]),
    .cfg0_wrap_top     (cfg_wrap_top_q[0]),     .cfg1_wrap_top     (cfg_wrap_top_q[1]),
    .cfg0_wrap_bot     (cfg_wrap_bot_q[0]),     .cfg1_wrap_bot     (cfg_wrap_bot_q[1]),
    .cfg0_jmp_base     (cfg_jmp_base_q[0]),     .cfg1_jmp_base     (cfg_jmp_base_q[1]),
    .cfg0_in_right     (cfg_in_right_q[0]),     .cfg1_in_right     (cfg_in_right_q[1]),
    .cfg0_out_right    (cfg_out_right_q[0]),    .cfg1_out_right    (cfg_out_right_q[1]),
    .cfg0_autopush     (cfg_autopush_q[0]),     .cfg1_autopush     (cfg_autopush_q[1]),
    .cfg0_autopull     (cfg_autopull_q[0]),     .cfg1_autopull     (cfg_autopull_q[1]),
    .cfg0_push_thresh  (cfg_push_thresh_q[0]),  .cfg1_push_thresh  (cfg_push_thresh_q[1]),
    .cfg0_status_sel   (cfg_status_sel_q[0]),   .cfg1_status_sel   (cfg_status_sel_q[1]),
    .in_bus0           (in_bus_common),         .in_bus1           (in_bus_common),
    .pin_out_val0      (sm_pin_out_val0),       .pin_out_val1      (sm_pin_out_val1),
    .pin_out_we0       (sm_pin_out_we0),        .pin_out_we1       (sm_pin_out_we1),
    .pin_dir_val0      (sm_pin_dir_val0),       .pin_dir_val1      (sm_pin_dir_val1),
    .pin_dir_we0       (sm_pin_dir_we0),        .pin_dir_we1       (sm_pin_dir_we1),
    .pin_od_en0        (sm_pin_od_en0),         .pin_od_en1        (sm_pin_od_en1),
    .tx_rdata0         (tx_rdata0),             .tx_rdata1         (tx_rdata1),
    .tx_empty0         (tx_empty0),             .tx_empty1         (tx_empty1),
    .tx_pop0           (sm_tx_pop0),            .tx_pop1           (sm_tx_pop1),
    .rx_push0          (sm_rx_push0),           .rx_push1          (sm_rx_push1),
    .rx_wdata0         (sm_rx_wdata0),          .rx_wdata1         (sm_rx_wdata1),
    .rx_full0          (rx_full0),              .rx_full1          (rx_full1),
    .irq_in            (glb_irq_q),
    .irq_set0          (sm_irq_set0),           .irq_set1          (sm_irq_set1),
    .irq_clr0          (sm_irq_clr0),           .irq_clr1          (sm_irq_clr1),
    .fe_events0        (fe_events0),            .fe_events1        (fe_events1),
    .fe_rx_data0       (fe_rx_data0),           .fe_rx_data1       (fe_rx_data1),
    .fe_rx_bit0        (1'b0),                  .fe_rx_bit1        (1'b0),
    .fe_dpll_unlock0   (1'b0),                  .fe_dpll_unlock1   (1'b0),
    .fe_arb_lost0      (1'b0),                  .fe_arb_lost1      (1'b0),
    .fe_tx_valid0      (sm_fe_tx_valid0),       .fe_tx_valid1      (sm_fe_tx_valid1),
    .fe_tx_data0       (sm_fe_tx_data0),        .fe_tx_data1       (sm_fe_tx_data1),
    .fe_tx_cnt_m10     (sm_fe_tx_cnt_m10),      .fe_tx_cnt_m11     (sm_fe_tx_cnt_m11),
    .fe_tx_bit_we0     (sm_fe_tx_bit_we0),      .fe_tx_bit_we1     (sm_fe_tx_bit_we1),
    .fe_tx_bit_val0    (sm_fe_tx_bit_val0),     .fe_tx_bit_val1    (sm_fe_tx_bit_val1),
    .fe_flush0         (sm_fe_flush0),          .fe_flush1         (sm_fe_flush1),
    .fe_eop0           (sm_fe_eop0),            .fe_eop1           (sm_fe_eop1),
    .fe_clr_err0       (sm_fe_clr_err0),        .fe_clr_err1       (sm_fe_clr_err1),
    .crc_lo            (crc_hi_sel_q ? crc_result[31:16] : crc_result[15:0]),
    .crc_wr0           (sm_crc_wr0),            .crc_wr1           (sm_crc_wr1),
    .crc_wdata0        (sm_crc_wdata0),         .crc_wdata1        (sm_crc_wdata1),
    .crc_cnt_m10       (sm_crc_cnt_m10),        .crc_cnt_m11       (sm_crc_cnt_m11),
    .crc_rst0          (sm_crc_rst0),           .crc_rst1          (sm_crc_rst1),
    .crc_sel_we        (sm_crc_sel_we),         .crc_sel_hi        (sm_crc_sel_hi),
    .jmp_base_we0      (sm_jmp_base_we0),       .jmp_base_we1      (sm_jmp_base_we1),
    .jmp_base_wd0      (sm_jmp_base_wd0),       .jmp_base_wd1      (sm_jmp_base_wd1),
    .pc_out0           (sm_pc_out0),            .pc_out1           (sm_pc_out1),
    .running_out0      (sm_running0),           .running_out1      (sm_running1),
    .stalled_out0      (dbg_stalled0),          .stalled_out1      (dbg_stalled1),
    .active_sm_out     (dbg_active_sm)
  );

  // -------------------------------------------------------------------------
  // Sequential CSRs, CRC selector, IRQ Matrix, and Pin Latches (mirror top-level RTL)
  // -------------------------------------------------------------------------
  integer pi;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      glb_irq_q    <= 8'h00;
      out_bus_q    <= 16'h0000;
      uio_oe_q     <= 8'h00;
      crc_hi_sel_q <= 1'b0;
      for (pi = 0; pi < 2; pi = pi + 1) begin
        cfg_clkdiv_q[pi]       <= 16'd0;
        cfg_clkdiv_frac_q[pi]  <= 8'd0;
        cfg_in_base_q[pi]      <= 4'd0;
        cfg_out_base_q[pi]     <= 4'd0;
        cfg_set_base_q[pi]     <= 4'd0;
        cfg_sideset_base_q[pi] <= 4'd0;
        cfg_out_cnt_m1_q[pi]   <= 3'd0;
        cfg_set_cnt_m1_q[pi]   <= 3'd0;
        cfg_sideset_cnt_q[pi]  <= 2'd0;
        cfg_jmp_pin_q[pi]      <= 4'd0;
        cfg_od_en_q[pi]        <= 1'b0;
        cfg_wrap_top_q[pi]     <= 8'd31;
        cfg_wrap_bot_q[pi]     <= 8'd0;
        cfg_jmp_base_q[pi]     <= 8'd0;
        cfg_in_right_q[pi]     <= 1'b0;
        cfg_out_right_q[pi]    <= 1'b0;
        cfg_autopush_q[pi]     <= 1'b0;
        cfg_autopull_q[pi]     <= 1'b0;
        cfg_push_thresh_q[pi]  <= 4'd8;
        cfg_status_sel_q[pi]   <= 4'd0;
      end
    end else begin
      if (cfg_load) begin
        cfg_clkdiv_q[0]       <= in_cfg0_clkdiv;       cfg_clkdiv_q[1]       <= in_cfg1_clkdiv;
        cfg_clkdiv_frac_q[0]  <= in_cfg0_clkdiv_frac;  cfg_clkdiv_frac_q[1]  <= in_cfg1_clkdiv_frac;
        cfg_in_base_q[0]      <= in_cfg0_in_base;      cfg_in_base_q[1]      <= in_cfg1_in_base;
        cfg_out_base_q[0]     <= in_cfg0_out_base;     cfg_out_base_q[1]     <= in_cfg1_out_base;
        cfg_set_base_q[0]     <= in_cfg0_set_base;     cfg_set_base_q[1]     <= in_cfg1_set_base;
        cfg_sideset_base_q[0] <= in_cfg0_sideset_base; cfg_sideset_base_q[1] <= in_cfg1_sideset_base;
        cfg_out_cnt_m1_q[0]   <= in_cfg0_out_cnt_m1;   cfg_out_cnt_m1_q[1]   <= in_cfg1_out_cnt_m1;
        cfg_set_cnt_m1_q[0]   <= in_cfg0_set_cnt_m1;   cfg_set_cnt_m1_q[1]   <= in_cfg1_set_cnt_m1;
        cfg_sideset_cnt_q[0]  <= in_cfg0_sideset_cnt;  cfg_sideset_cnt_q[1]  <= in_cfg1_sideset_cnt;
        cfg_jmp_pin_q[0]      <= in_cfg0_jmp_pin;      cfg_jmp_pin_q[1]      <= in_cfg1_jmp_pin;
        cfg_od_en_q[0]        <= in_cfg0_od_en;        cfg_od_en_q[1]        <= in_cfg1_od_en;
        cfg_wrap_top_q[0]     <= in_cfg0_wrap_top;     cfg_wrap_top_q[1]     <= in_cfg1_wrap_top;
        cfg_wrap_bot_q[0]     <= in_cfg0_wrap_bot;     cfg_wrap_bot_q[1]     <= in_cfg1_wrap_bot;
        cfg_jmp_base_q[0]     <= in_cfg0_jmp_base;     cfg_jmp_base_q[1]     <= in_cfg1_jmp_base;
        cfg_in_right_q[0]     <= in_cfg0_in_right;     cfg_in_right_q[1]     <= in_cfg1_in_right;
        cfg_out_right_q[0]    <= in_cfg0_out_right;    cfg_out_right_q[1]    <= in_cfg1_out_right;
        cfg_autopush_q[0]     <= in_cfg0_autopush;     cfg_autopush_q[1]     <= in_cfg1_autopush;
        cfg_autopull_q[0]     <= in_cfg0_autopull;     cfg_autopull_q[1]     <= in_cfg1_autopull;
        cfg_push_thresh_q[0]  <= in_cfg0_push_thresh;  cfg_push_thresh_q[1]  <= in_cfg1_push_thresh;
        cfg_status_sel_q[0]   <= in_cfg0_status_sel;   cfg_status_sel_q[1]   <= in_cfg1_status_sel;
      end else begin
        if (sm_jmp_base_we0) cfg_jmp_base_q[0][4:0] <= sm_jmp_base_wd0;
        if (sm_jmp_base_we1) cfg_jmp_base_q[1][4:0] <= sm_jmp_base_wd1;
      end

      // CRC upper/lower 16-bit window selector (matches tt_um_wayne_protocol_emulator.sv)
      if (soft_rst || sm_crc_rst0 || sm_crc_rst1) begin
        crc_hi_sel_q <= 1'b0;
      end else if (sm_crc_sel_we) begin
        crc_hi_sel_q <= sm_crc_sel_hi;
      end

      if (soft_rst) begin
        glb_irq_q <= 8'h00;
        out_bus_q <= 16'h0000;
        uio_oe_q  <= 8'h00;
      end else begin
        glb_irq_q <= (glb_irq_q & ~(sm_irq_clr0 | sm_irq_clr1 | host_irq_w1c))
                     | sm_irq_set0 | sm_irq_set1;

        for (pi = 0; pi < 8; pi = pi + 1) begin
          if (sm_pin_dir_we0[pi])      uio_oe_q[pi] <= sm_pin_dir_val0[pi];
          else if (sm_pin_dir_we1[pi]) uio_oe_q[pi] <= sm_pin_dir_val1[pi];

          if (sm_pin_out_we0[pi]) begin
            if (sm_pin_od_en0) begin
              out_bus_q[pi] <= 1'b0;
              uio_oe_q[pi]  <= ~sm_pin_out_val0[pi];
            end else begin
              out_bus_q[pi] <= sm_pin_out_val0[pi];
            end
          end else if (sm_pin_out_we1[pi]) begin
            if (sm_pin_od_en1) begin
              out_bus_q[pi] <= 1'b0;
              uio_oe_q[pi]  <= ~sm_pin_out_val1[pi];
            end else begin
              out_bus_q[pi] <= sm_pin_out_val1[pi];
            end
          end
        end

        for (pi = 8; pi < 16; pi = pi + 1) begin
          if (sm_pin_out_we0[pi])      out_bus_q[pi] <= sm_pin_out_val0[pi];
          else if (sm_pin_out_we1[pi]) out_bus_q[pi] <= sm_pin_out_val1[pi];
        end
      end
    end
  end

  // -------------------------------------------------------------------------
  // Debug Readback Wiring
  // -------------------------------------------------------------------------
  assign dbg_ctx0      = u_sm_barrel.ctx0_q;
  assign dbg_ctx1      = u_sm_barrel.ctx1_q;
  assign dbg_out_bus   = out_bus_q;
  assign dbg_uio_oe    = uio_oe_q;
  assign dbg_uio_in    = uio_in_resolved;
  assign dbg_glb_irq   = glb_irq_q;
  assign dbg_jmp_base0 = cfg_jmp_base_q[0];
  assign dbg_jmp_base1 = cfg_jmp_base_q[1];

  assign dbg_tx0_mem   = {u_tx_fifo0.mem[15], u_tx_fifo0.mem[14], u_tx_fifo0.mem[13], u_tx_fifo0.mem[12],
                          u_tx_fifo0.mem[11], u_tx_fifo0.mem[10], u_tx_fifo0.mem[9],  u_tx_fifo0.mem[8],
                          u_tx_fifo0.mem[7],  u_tx_fifo0.mem[6],  u_tx_fifo0.mem[5],  u_tx_fifo0.mem[4],
                          u_tx_fifo0.mem[3],  u_tx_fifo0.mem[2],  u_tx_fifo0.mem[1],  u_tx_fifo0.mem[0]};
  assign dbg_tx0_rptr  = u_tx_fifo0.rd_ptr;
  assign dbg_tx0_cnt   = u_tx_fifo0.count;
  assign dbg_rx0_mem   = {u_rx_fifo0.mem[15], u_rx_fifo0.mem[14], u_rx_fifo0.mem[13], u_rx_fifo0.mem[12],
                          u_rx_fifo0.mem[11], u_rx_fifo0.mem[10], u_rx_fifo0.mem[9],  u_rx_fifo0.mem[8],
                          u_rx_fifo0.mem[7],  u_rx_fifo0.mem[6],  u_rx_fifo0.mem[5],  u_rx_fifo0.mem[4],
                          u_rx_fifo0.mem[3],  u_rx_fifo0.mem[2],  u_rx_fifo0.mem[1],  u_rx_fifo0.mem[0]};
  assign dbg_rx0_rptr  = u_rx_fifo0.rd_ptr;
  assign dbg_rx0_cnt   = u_rx_fifo0.count;

  assign dbg_tx1_mem   = {u_tx_fifo1.mem[15], u_tx_fifo1.mem[14], u_tx_fifo1.mem[13], u_tx_fifo1.mem[12],
                          u_tx_fifo1.mem[11], u_tx_fifo1.mem[10], u_tx_fifo1.mem[9],  u_tx_fifo1.mem[8],
                          u_tx_fifo1.mem[7],  u_tx_fifo1.mem[6],  u_tx_fifo1.mem[5],  u_tx_fifo1.mem[4],
                          u_tx_fifo1.mem[3],  u_tx_fifo1.mem[2],  u_tx_fifo1.mem[1],  u_tx_fifo1.mem[0]};
  assign dbg_tx1_rptr  = u_tx_fifo1.rd_ptr;
  assign dbg_tx1_cnt   = u_tx_fifo1.count;
  assign dbg_rx1_mem   = {u_rx_fifo1.mem[15], u_rx_fifo1.mem[14], u_rx_fifo1.mem[13], u_rx_fifo1.mem[12],
                          u_rx_fifo1.mem[11], u_rx_fifo1.mem[10], u_rx_fifo1.mem[9],  u_rx_fifo1.mem[8],
                          u_rx_fifo1.mem[7],  u_rx_fifo1.mem[6],  u_rx_fifo1.mem[5],  u_rx_fifo1.mem[4],
                          u_rx_fifo1.mem[3],  u_rx_fifo1.mem[2],  u_rx_fifo1.mem[1],  u_rx_fifo1.mem[0]};
  assign dbg_rx1_rptr  = u_rx_fifo1.rd_ptr;
  assign dbg_rx1_cnt   = u_rx_fifo1.count;

  assign dbg_crc_hi_sel = crc_hi_sel_q;
  assign dbg_crc_result = crc_result;
  assign dbg_crc_raw    = crc_raw;

  wire _unused = &{host_imem_gnt, host_imem_rvalid, sm_imem_gnt, sm_imem_rvalid,
                   unused_host_rdata, crc_reg_rdata, sm_pc_out0, sm_pc_out1,
                   sm_running0, sm_running1, sm_fe_tx_valid0, sm_fe_tx_valid1,
                   sm_fe_tx_data0, sm_fe_tx_data1, sm_fe_tx_cnt_m10, sm_fe_tx_cnt_m11,
                   sm_fe_tx_bit_we0, sm_fe_tx_bit_we1, sm_fe_tx_bit_val0, sm_fe_tx_bit_val1,
                   sm_fe_flush0, sm_fe_flush1, sm_fe_eop0, sm_fe_eop1,
                   sm_fe_clr_err0, sm_fe_clr_err1,
                   tx_full0, tx_full1, tx_count0, tx_count1,
                   rx_rdata0, rx_rdata1, rx_empty0, rx_empty1, rx_count0, rx_count1,
                   1'b0};

endmodule
`default_nettype wire
