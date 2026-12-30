// ChronoWire 2-Context Barrel-Threaded TDM Slot-Wheel Sequencer
// 2-stage Fetch/Execute pipeline sharing ONE cw_sm_exec combinational datapath:
//   - Stage 1 (Fetch):  arbitrates SM0/SM1 -> single IMEM port -> ir_q/act_sm_q
//   - Stage 2 (Exec):   runs cw_sm_exec from registered ir_q/act_sm_q -> writeback
//   - Breaks emul_en_s -> arb -> IMEM -> exec -> FIFO critical path cleanly
//   - Exposes ONE shared IMEM fetch port (ready for single-port IHP SRAM macro!)
//   - Alternating 2-SM execution has ZERO pipeline bubbles (100% slot utilization)
//   - clkdiv >= 1 has ZERO bubbles and exact (clkdiv+1)-cycle instruction spacing
//   - Same-SM back-to-back clkdiv == 0 inserts 1 hazard bubble (30 MIPS peak/SM)
//   - Pending single-step latches ensure CTRL[2] steps both halted SMs cleanly
//
// SPDX-License-Identifier: Apache-2.0
`default_nettype none

module cw_sm_barrel #(
  parameter int IMEM_ADDR_W = cw_pkg::IMEM_ADDR_W,
  parameter int INSTR_W     = cw_pkg::INSTR_W
) (
  input  logic                   clk,
  input  logic                   rst_n,
  input  logic                   soft_rst,
  input  logic [1:0]             en,
  input  logic                   step_pulse,
  input  logic [3:0]             wheel_cfg,      // slot owner bit for slots 0..3
  input  logic                   auto_skip,      // yield idle/unready slot to other SM

  // Single shared IMEM fetch port (1-cycle synchronous IHP SRAM macro;
  // A_DOUT feeds Stage 2 cw_sm_exec directly — zero extra ir_q FFs needed!)
  input  logic                   host_imem_busy,
  output logic                   imem_ren,
  output logic [IMEM_ADDR_W-1:0] imem_addr,
  input  logic [INSTR_W-1:0]     imem_rdata,

  // Per-SM CSR config (SM0 = suffix 0, SM1 = suffix 1)
  input  logic [15:0]            cfg0_clkdiv,      cfg1_clkdiv,
  input  logic [7:0]             cfg0_clkdiv_frac, cfg1_clkdiv_frac,
  input  logic [3:0]             cfg0_in_base,     cfg1_in_base,
  input  logic [3:0]             cfg0_out_base,    cfg1_out_base,
  input  logic [3:0]             cfg0_set_base,    cfg1_set_base,
  input  logic [3:0]             cfg0_sideset_base,cfg1_sideset_base,
  input  logic [2:0]             cfg0_out_cnt_m1,  cfg1_out_cnt_m1,
  input  logic [2:0]             cfg0_set_cnt_m1,  cfg1_set_cnt_m1,
  input  logic [1:0]             cfg0_sideset_cnt, cfg1_sideset_cnt,
  input  logic [3:0]             cfg0_jmp_pin,     cfg1_jmp_pin,
  input  logic                   cfg0_od_en,       cfg1_od_en,
  input  logic [IMEM_ADDR_W-1:0] cfg0_wrap_top,    cfg1_wrap_top,
  input  logic [IMEM_ADDR_W-1:0] cfg0_wrap_bot,    cfg1_wrap_bot,
  input  logic [IMEM_ADDR_W-1:0] cfg0_jmp_base,    cfg1_jmp_base,
  input  logic                   cfg0_in_right,    cfg1_in_right,
  input  logic                   cfg0_out_right,   cfg1_out_right,
  input  logic                   cfg0_autopush,    cfg1_autopush,
  input  logic                   cfg0_autopull,    cfg1_autopull,
  input  logic [3:0]             cfg0_push_thresh, cfg1_push_thresh,
  input  logic [3:0]             cfg0_status_sel,  cfg1_status_sel,

  // Pin buses & write strobes
  input  logic [15:0]            in_bus0,          in_bus1,
  output logic [15:0]            pin_out_val0,     pin_out_val1,
  output logic [15:0]            pin_out_we0,      pin_out_we1,
  output logic [15:0]            pin_dir_val0,     pin_dir_val1,
  output logic [15:0]            pin_dir_we0,      pin_dir_we1,
  output logic                   pin_od_en0,       pin_od_en1,

  // TX / RX FIFOs
  input  logic [7:0]             tx_rdata0,        tx_rdata1,
  input  logic                   tx_empty0,        tx_empty1,
  output logic                   tx_pop0,          tx_pop1,
  output logic                   rx_push0,         rx_push1,
  output logic [7:0]             rx_wdata0,        rx_wdata1,
  input  logic                   rx_full0,         rx_full1,

  // Global inter-SM IRQ matrix
  input  logic [7:0]             irq_in,
  output logic [7:0]             irq_set0,         irq_set1,
  output logic [7:0]             irq_clr0,         irq_clr1,

  // Front-end slice interfaces
  input  logic [7:0]             fe_events0,       fe_events1,
  input  logic [7:0]             fe_rx_data0,      fe_rx_data1,
  input  logic                   fe_rx_bit0,       fe_rx_bit1,
  input  logic                   fe_dpll_unlock0,  fe_dpll_unlock1,
  input  logic                   fe_arb_lost0,     fe_arb_lost1,
  output logic                   fe_tx_valid0,     fe_tx_valid1,
  output logic [7:0]             fe_tx_data0,      fe_tx_data1,
  output logic [2:0]             fe_tx_cnt_m10,    fe_tx_cnt_m11,
  output logic                   fe_tx_bit_we0,    fe_tx_bit_we1,
  output logic                   fe_tx_bit_val0,   fe_tx_bit_val1,
  output logic                   fe_flush0,        fe_flush1,
  output logic                   fe_eop0,          fe_eop1,
  output logic                   fe_clr_err0,      fe_clr_err1,

  // Shared GF(2) CRC / LFSR engine interface
  input  logic [15:0]            crc_lo,
  output logic                   crc_wr0,          crc_wr1,
  output logic [7:0]             crc_wdata0,       crc_wdata1,
  output logic [2:0]             crc_cnt_m10,      crc_cnt_m11,
  output logic                   crc_rst0,         crc_rst1,
  output logic                   crc_sel_we,
  output logic                   crc_sel_hi,

  // CSR writeback for SET JMP_BASE_LO
  output logic                   jmp_base_we0,     jmp_base_we1,
  output logic [4:0]             jmp_base_wd0,     jmp_base_wd1,

  // Status / debug readback
  output logic [IMEM_ADDR_W-1:0] pc_out0,          pc_out1,
  output logic                   running_out0,     running_out1,
  output logic                   stalled_out0,     stalled_out1,
  output logic                   active_sm_out
);

  localparam int CTX_W = 136;

  // -------------------------------------------------------------------------
  // Per-SM Context Registers + Slot Wheel State
  // -------------------------------------------------------------------------
  cw_pkg::sm_ctx_t ctx0_q, ctx1_q;
  logic [1:0]      slot_q;
  logic [1:0]      pend_step_q;
  // Hold 1-cycle front-end event pulses {rx_eop[7], edge_det[3], rx_byte_v[1], rx_bit_v[0]}
  // until the owning SM explicitly consumes them via WAIT 1 FE or IN FE_RX
  logic [1:0]      fe_rx_bit_pend_q;
  logic [1:0]      fe_rx_byte_pend_q;
  logic [1:0]      fe_edge_pend_q;
  logic [1:0]      fe_eop_pend_q;
  // Pre-decoded (ctx*_q.clkdiv_cnt == 0) flags to keep 16-bit compare off critical path
  logic [1:0]      clkdiv_zero_q;
  // Q16.8 fractional clkdiv phase accumulators (1/256 clk resolution, 0 = integer mode)
  logic [7:0]      frac_acc0_q, frac_acc1_q;

  wire [8:0]  frac_sum0 = {1'b0, frac_acc0_q} + {1'b0, cfg0_clkdiv_frac};
  wire [8:0]  frac_sum1 = {1'b0, frac_acc1_q} + {1'b0, cfg1_clkdiv_frac};
  wire [15:0] clkdiv_reload0 = (frac_sum0[8] && (cfg0_clkdiv != 16'hFFFF))
                               ? (cfg0_clkdiv + 16'd1) : cfg0_clkdiv;
  wire [15:0] clkdiv_reload1 = (frac_sum1[8] && (cfg1_clkdiv != 16'hFFFF))
                               ? (cfg1_clkdiv + 16'd1) : cfg1_clkdiv;

  // Stage 1 -> Stage 2 Fetch/Execute pipeline registers
  // (SRAM A_DOUT serves as the registered instruction register directly)
  logic            exec_valid_q;
  logic            exec_is_step_q;
  logic            act_sm_q;

  wire [7:0] fe_events0_eff = {
    fe_events0[7] | fe_eop_pend_q[0],
    fe_events0[6:4],
    fe_events0[3] | fe_edge_pend_q[0],
    fe_events0[2],
    fe_events0[1] | fe_rx_byte_pend_q[0],
    fe_events0[0] | fe_rx_bit_pend_q[0]
  };
  wire [7:0] fe_events1_eff = {
    fe_events1[7] | fe_eop_pend_q[1],
    fe_events1[6:4],
    fe_events1[3] | fe_edge_pend_q[1],
    fe_events1[2],
    fe_events1[1] | fe_rx_byte_pend_q[1],
    fe_events1[0] | fe_rx_bit_pend_q[1]
  };

  assign pc_out0      = ctx0_q.pc;
  assign pc_out1      = ctx1_q.pc;
  assign running_out0 = en[0];
  assign running_out1 = en[1];
  assign pin_od_en0   = cfg0_od_en;
  assign pin_od_en1   = cfg1_od_en;

  // -------------------------------------------------------------------------
  // Stage 1: Fetch Arbitration (single IMEM port, 1-cycle hazard guard)
  // -------------------------------------------------------------------------
  // Ready flags: free-running clkdiv hits 0 while enabled, OR latched single-step.
  // Inhibit fetching SM s while Stage 2 is actively executing SM s so PC and
  // context writeback always complete before the next fetch of the same SM.
  wire busy0     = exec_valid_q && (act_sm_q == 1'b0);
  wire busy1     = exec_valid_q && (act_sm_q == 1'b1);
  wire rdy0_run  = en[0] && clkdiv_zero_q[0];
  wire rdy1_run  = en[1] && clkdiv_zero_q[1];
  wire rdy0_step = !en[0] && (step_pulse || pend_step_q[0]);
  wire rdy1_step = !en[1] && (step_pulse || pend_step_q[1]);
  wire rdy0      = (rdy0_run || rdy0_step) && !busy0;
  wire rdy1      = (rdy1_run || rdy1_step) && !busy1;

  // 4-slot programmable TDM arbitration (Fetch stage)
  wire slot_pref = wheel_cfg[slot_q];
  logic fetch_valid;
  logic fetch_sm;

  always_comb begin
    fetch_valid = 1'b0;
    fetch_sm    = slot_pref;

    if (rdy0 || rdy1) begin
      if (slot_pref == 1'b0) begin
        if (rdy0) begin
          fetch_sm    = 1'b0;
          fetch_valid = 1'b1;
        end else if (auto_skip) begin
          fetch_sm    = 1'b1;
          fetch_valid = 1'b1;
        end
      end else begin
        if (rdy1) begin
          fetch_sm    = 1'b1;
          fetch_valid = 1'b1;
        end else if (auto_skip) begin
          fetch_sm    = 1'b0;
          fetch_valid = 1'b1;
        end
      end
    end
  end

  // Yield Stage 1 fetch whenever host SPI owns the 1P SRAM macro
  wire fetch_valid_raw;
  assign fetch_valid_raw = fetch_valid;
  wire fetch_sel0    = fetch_valid_raw && !host_imem_busy && !fetch_sm;
  wire fetch_sel1    = fetch_valid_raw && !host_imem_busy &&  fetch_sm;
  wire fetch_is_step = fetch_sm ? (!en[1] && rdy1_step) : (!en[0] && rdy0_step);

  // Single shared IMEM fetch port (latched into SRAM A_DOUT at end of Stage 1)
  assign imem_ren  = fetch_valid_raw && !host_imem_busy;
  assign imem_addr = fetch_sm ? ctx1_q.pc : ctx0_q.pc;

  // Stage 2 active signals driven from pipeline registers; squash in-flight
  // run instruction immediately if en[act_sm_q] drops (M4), while still
  // allowing single-step instructions (exec_is_step_q=1) to execute while halted.
  wire exec_valid = exec_valid_q && (exec_is_step_q || en[act_sm_q]);
  wire act_sm     = act_sm_q;
  assign active_sm_out = act_sm_q;

  // -------------------------------------------------------------------------
  // Stage 2: Mux Inputs to Single Shared Execution Engine (from registered IR)
  // -------------------------------------------------------------------------
  wire [CTX_W-1:0] ex_ctx_in  = act_sm ? ctx1_q : ctx0_q;
  logic [CTX_W-1:0] ex_ctx_out;

  wire [15:0] ex_pin_out_val, ex_pin_out_we, ex_pin_dir_val, ex_pin_dir_we;
  wire        ex_tx_pop, ex_rx_push;
  wire [7:0]  ex_rx_wdata, ex_irq_set, ex_irq_clr;
  wire [7:0]  ex_fe_ev_consume;
  wire        _unused_fe_ev_consume = &{ex_fe_ev_consume[6:4], ex_fe_ev_consume[2], 1'b0};
  wire        ex_fe_tx_valid, ex_fe_tx_bit_we, ex_fe_tx_bit_val;
  wire [7:0]  ex_fe_tx_data;
  wire [2:0]  ex_fe_tx_cnt_m1;
  wire        ex_fe_flush, ex_fe_eop, ex_fe_clr_err;
  wire        ex_crc_wr, ex_crc_rst, ex_crc_sel_we, ex_crc_sel_hi;
  wire [7:0]  ex_crc_wdata;
  wire [2:0]  ex_crc_cnt_m1;
  wire        ex_jmp_base_we;
  wire [4:0]  ex_jmp_base_wd;
  wire        ex_stalled;

  cw_sm_exec #(
    .IMEM_ADDR_W (IMEM_ADDR_W),
    .INSTR_W     (INSTR_W),
    .CTX_W       (CTX_W)
  ) u_exec (
    .exec_valid       (exec_valid),
    .ctx_in           (ex_ctx_in),
    .ctx_out          (ex_ctx_out),
    .imem_rdata       (imem_rdata),
    .cfg_in_base      (act_sm ? cfg1_in_base      : cfg0_in_base),
    .cfg_out_base     (act_sm ? cfg1_out_base     : cfg0_out_base),
    .cfg_set_base     (act_sm ? cfg1_set_base     : cfg0_set_base),
    .cfg_sideset_base (act_sm ? cfg1_sideset_base : cfg0_sideset_base),
    .cfg_out_cnt_m1   (act_sm ? cfg1_out_cnt_m1   : cfg0_out_cnt_m1),
    .cfg_set_cnt_m1   (act_sm ? cfg1_set_cnt_m1   : cfg0_set_cnt_m1),
    .cfg_sideset_cnt  (act_sm ? cfg1_sideset_cnt  : cfg0_sideset_cnt),
    .cfg_jmp_pin      (act_sm ? cfg1_jmp_pin      : cfg0_jmp_pin),
    .cfg_wrap_top     (act_sm ? cfg1_wrap_top     : cfg0_wrap_top),
    .cfg_wrap_bot     (act_sm ? cfg1_wrap_bot     : cfg0_wrap_bot),
    .cfg_jmp_base     (act_sm ? cfg1_jmp_base     : cfg0_jmp_base),
    .cfg_in_right     (act_sm ? cfg1_in_right     : cfg0_in_right),
    .cfg_out_right    (act_sm ? cfg1_out_right    : cfg0_out_right),
    .cfg_autopush     (act_sm ? cfg1_autopush     : cfg0_autopush),
    .cfg_autopull     (act_sm ? cfg1_autopull     : cfg0_autopull),
    .cfg_push_thresh  (act_sm ? cfg1_push_thresh  : cfg0_push_thresh),
    .cfg_status_sel   (act_sm ? cfg1_status_sel   : cfg0_status_sel),
    .in_bus           (act_sm ? in_bus1           : in_bus0),
    .pin_out_val      (ex_pin_out_val),
    .pin_out_we       (ex_pin_out_we),
    .pin_dir_val      (ex_pin_dir_val),
    .pin_dir_we       (ex_pin_dir_we),
    .tx_fifo_rdata    (act_sm ? tx_rdata1         : tx_rdata0),
    .tx_fifo_empty    (act_sm ? tx_empty1         : tx_empty0),
    .tx_fifo_pop      (ex_tx_pop),
    .rx_fifo_push     (ex_rx_push),
    .rx_fifo_wdata    (ex_rx_wdata),
    .rx_fifo_full     (act_sm ? rx_full1          : rx_full0),
    .irq_in           (irq_in),
    .irq_set          (ex_irq_set),
    .irq_clr          (ex_irq_clr),
    .fe_events        (act_sm ? fe_events1_eff    : fe_events0_eff),
    .fe_rx_data       (act_sm ? fe_rx_data1       : fe_rx_data0),
    .fe_rx_bit        (act_sm ? fe_rx_bit1        : fe_rx_bit0),
    .fe_dpll_unlock   (act_sm ? fe_dpll_unlock1   : fe_dpll_unlock0),
    .fe_arb_lost      (act_sm ? fe_arb_lost1      : fe_arb_lost0),
    .fe_ev_consume    (ex_fe_ev_consume),
    .fe_tx_valid      (ex_fe_tx_valid),
    .fe_tx_data       (ex_fe_tx_data),
    .fe_tx_cnt_m1     (ex_fe_tx_cnt_m1),
    .fe_tx_bit_we     (ex_fe_tx_bit_we),
    .fe_tx_bit_val    (ex_fe_tx_bit_val),
    .fe_flush         (ex_fe_flush),
    .fe_eop           (ex_fe_eop),
    .fe_clr_err       (ex_fe_clr_err),
    .crc_lo           (crc_lo),
    .crc_wr           (ex_crc_wr),
    .crc_wdata        (ex_crc_wdata),
    .crc_cnt_m1       (ex_crc_cnt_m1),
    .crc_rst          (ex_crc_rst),
    .crc_sel_we       (ex_crc_sel_we),
    .crc_sel_hi       (ex_crc_sel_hi),
    .jmp_base_we      (ex_jmp_base_we),
    .jmp_base_wdata   (ex_jmp_base_wd),
    .stalled_out      (ex_stalled)
  );

  // -------------------------------------------------------------------------
  // Demux Outputs Back to SM0 / SM1
  // -------------------------------------------------------------------------
  wire sel0 = exec_valid && !act_sm;
  wire sel1 = exec_valid &&  act_sm;

  assign pin_out_val0   = ex_pin_out_val;
  assign pin_out_val1   = ex_pin_out_val;
  assign pin_out_we0    = sel0 ? ex_pin_out_we : 16'd0;
  assign pin_out_we1    = sel1 ? ex_pin_out_we : 16'd0;
  assign pin_dir_val0   = ex_pin_dir_val;
  assign pin_dir_val1   = ex_pin_dir_val;
  assign pin_dir_we0    = sel0 ? ex_pin_dir_we : 16'd0;
  assign pin_dir_we1    = sel1 ? ex_pin_dir_we : 16'd0;

  assign tx_pop0        = sel0 && ex_tx_pop;
  assign tx_pop1        = sel1 && ex_tx_pop;
  assign rx_push0       = sel0 && ex_rx_push;
  assign rx_push1       = sel1 && ex_rx_push;
  assign rx_wdata0      = ex_rx_wdata;
  assign rx_wdata1      = ex_rx_wdata;

  assign irq_set0       = sel0 ? ex_irq_set : 8'd0;
  assign irq_set1       = sel1 ? ex_irq_set : 8'd0;
  assign irq_clr0       = sel0 ? ex_irq_clr : 8'd0;
  assign irq_clr1       = sel1 ? ex_irq_clr : 8'd0;

  assign fe_tx_valid0   = sel0 && ex_fe_tx_valid;
  assign fe_tx_valid1   = sel1 && ex_fe_tx_valid;
  assign fe_tx_data0    = ex_fe_tx_data;
  assign fe_tx_data1    = ex_fe_tx_data;
  assign fe_tx_cnt_m10  = ex_fe_tx_cnt_m1;
  assign fe_tx_cnt_m11  = ex_fe_tx_cnt_m1;
  assign fe_tx_bit_we0  = sel0 && ex_fe_tx_bit_we;
  assign fe_tx_bit_we1  = sel1 && ex_fe_tx_bit_we;
  assign fe_tx_bit_val0 = ex_fe_tx_bit_val;
  assign fe_tx_bit_val1 = ex_fe_tx_bit_val;
  assign fe_flush0      = sel0 && ex_fe_flush;
  assign fe_flush1      = sel1 && ex_fe_flush;
  assign fe_eop0        = sel0 && ex_fe_eop;
  assign fe_eop1        = sel1 && ex_fe_eop;
  assign fe_clr_err0    = sel0 && ex_fe_clr_err;
  assign fe_clr_err1    = sel1 && ex_fe_clr_err;

  assign crc_wr0        = sel0 && ex_crc_wr;
  assign crc_wr1        = sel1 && ex_crc_wr;
  assign crc_wdata0     = ex_crc_wdata;
  assign crc_wdata1     = ex_crc_wdata;
  assign crc_cnt_m10    = ex_crc_cnt_m1;
  assign crc_cnt_m11    = ex_crc_cnt_m1;
  assign crc_rst0       = sel0 && ex_crc_rst;
  assign crc_rst1       = sel1 && ex_crc_rst;
  assign crc_sel_we     = (sel0 || sel1) && ex_crc_sel_we;
  assign crc_sel_hi     = ex_crc_sel_hi;

  assign jmp_base_we0   = sel0 && ex_jmp_base_we;
  assign jmp_base_we1   = sel1 && ex_jmp_base_we;
  assign jmp_base_wd0   = ex_jmp_base_wd;
  assign jmp_base_wd1   = ex_jmp_base_wd;

  assign stalled_out0   = sel0 && ex_stalled;
  assign stalled_out1   = sel1 && ex_stalled;

  // -------------------------------------------------------------------------
  // Sequential Context & Real-Cycle clkdiv Update
  // -------------------------------------------------------------------------
  cw_pkg::sm_ctx_t ex_ctx_out_s;
  assign ex_ctx_out_s = ex_ctx_out;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      ctx0_q            <= '0;
      ctx1_q            <= '0;
      slot_q            <= 2'd0;
      pend_step_q       <= 2'b00;
      fe_rx_bit_pend_q  <= 2'b00;
      fe_rx_byte_pend_q <= 2'b00;
      fe_edge_pend_q    <= 2'b00;
      fe_eop_pend_q     <= 2'b00;
      clkdiv_zero_q     <= 2'b11;
      frac_acc0_q       <= 8'd0;
      frac_acc1_q       <= 8'd0;
      exec_valid_q      <= 1'b0;
      exec_is_step_q    <= 1'b0;
      act_sm_q          <= 1'b0;
    end else if (soft_rst) begin
      ctx0_q            <= '0;
      ctx0_q.pc         <= cfg0_jmp_base;
      ctx1_q            <= '0;
      ctx1_q.pc         <= cfg1_jmp_base;
      slot_q            <= 2'd0;
      pend_step_q       <= 2'b00;
      fe_rx_bit_pend_q  <= 2'b00;
      fe_rx_byte_pend_q <= 2'b00;
      fe_edge_pend_q    <= 2'b00;
      fe_eop_pend_q     <= 2'b00;
      clkdiv_zero_q     <= 2'b11;
      frac_acc0_q       <= 8'd0;
      frac_acc1_q       <= 8'd0;
      exec_valid_q      <= 1'b0;
      exec_is_step_q    <= 1'b0;
      act_sm_q          <= 1'b0;
    end else begin
      // Stage 1 -> Stage 2 pipeline register update (paired with SRAM A_DOUT)
      exec_valid_q <= imem_ren;
      if (imem_ren) begin
        exec_is_step_q <= fetch_is_step;
        act_sm_q       <= fetch_sm;
      end

      // Park 4-slot wheel at slot 0 while both SMs are idle for deterministic start
      slot_q <= (en == 2'b00) ? 2'd0 : (slot_q + 2'd1);

      // Latch 1-cycle FE event pulses per owning SM until explicitly consumed
      // by WAIT 1 FE or IN FE_RX (or discarded by CTRL CLR_ERR, matching RX
      // state reset in cw_front_end); consuming a live pulse leaves pend=0,
      // while consuming a pending pulse during a simultaneous new pulse preserves it.
      fe_rx_bit_pend_q[0]  <= (sel0 && ex_fe_clr_err) ? 1'b0
                              : (sel0 && ex_fe_ev_consume[0])
                              ? (fe_rx_bit_pend_q[0]  ? fe_events0[0] : 1'b0)
                              : (fe_events0[0] | fe_rx_bit_pend_q[0]);
      fe_rx_bit_pend_q[1]  <= (sel1 && ex_fe_clr_err) ? 1'b0
                              : (sel1 && ex_fe_ev_consume[0])
                              ? (fe_rx_bit_pend_q[1]  ? fe_events1[0] : 1'b0)
                              : (fe_events1[0] | fe_rx_bit_pend_q[1]);
      fe_rx_byte_pend_q[0] <= (sel0 && ex_fe_clr_err) ? 1'b0
                              : (sel0 && ex_fe_ev_consume[1])
                              ? (fe_rx_byte_pend_q[0] ? fe_events0[1] : 1'b0)
                              : (fe_events0[1] | fe_rx_byte_pend_q[0]);
      fe_rx_byte_pend_q[1] <= (sel1 && ex_fe_clr_err) ? 1'b0
                              : (sel1 && ex_fe_ev_consume[1])
                              ? (fe_rx_byte_pend_q[1] ? fe_events1[1] : 1'b0)
                              : (fe_events1[1] | fe_rx_byte_pend_q[1]);
      fe_edge_pend_q[0]    <= (sel0 && ex_fe_clr_err) ? 1'b0
                              : (sel0 && ex_fe_ev_consume[3])
                              ? (fe_edge_pend_q[0]    ? fe_events0[3] : 1'b0)
                              : (fe_events0[3] | fe_edge_pend_q[0]);
      fe_edge_pend_q[1]    <= (sel1 && ex_fe_clr_err) ? 1'b0
                              : (sel1 && ex_fe_ev_consume[3])
                              ? (fe_edge_pend_q[1]    ? fe_events1[3] : 1'b0)
                              : (fe_events1[3] | fe_edge_pend_q[1]);
      fe_eop_pend_q[0]     <= (sel0 && ex_fe_clr_err) ? 1'b0
                              : (sel0 && ex_fe_ev_consume[7])
                              ? (fe_eop_pend_q[0]     ? fe_events0[7] : 1'b0)
                              : (fe_events0[7] | fe_eop_pend_q[0]);
      fe_eop_pend_q[1]     <= (sel1 && ex_fe_clr_err) ? 1'b0
                              : (sel1 && ex_fe_ev_consume[7])
                              ? (fe_eop_pend_q[1]     ? fe_events1[7] : 1'b0)
                              : (fe_events1[7] | fe_eop_pend_q[1]);

      // Track pending single-step pulses for halted SMs (consumed at Fetch;
      // discard any stale latched step once the SM enters run mode).
      pend_step_q[0] <= en[0] ? 1'b0
                        : (step_pulse ? !fetch_sel0 : (fetch_sel0 ? 1'b0 : pend_step_q[0]));
      pend_step_q[1] <= en[1] ? 1'b0
                        : (step_pulse ? !fetch_sel1 : (fetch_sel1 ? 1'b0 : pend_step_q[1]));

      // Context 0 update (clkdiv owned by Fetch/countdown; datapath by Execute).
      // ts_cnt ticks every cycle en[0] is high, including Fetch and TDM waits (H1/M3).
      if (sel0) begin
        ctx0_q            <= ex_ctx_out_s;
        ctx0_q.clkdiv_cnt <= ctx0_q.clkdiv_cnt;
      end else if (en[0]) begin
        ctx0_q.ts_cnt <= ctx0_q.ts_cnt + 16'd1;
      end

      if (fetch_sel0) begin
        ctx0_q.clkdiv_cnt <= clkdiv_reload0;
        clkdiv_zero_q[0]  <= (clkdiv_reload0 == 16'd0);
        frac_acc0_q       <= frac_sum0[7:0];
      end else if (en[0] && !clkdiv_zero_q[0]) begin
        ctx0_q.clkdiv_cnt <= ctx0_q.clkdiv_cnt - 16'd1;
        clkdiv_zero_q[0]  <= (ctx0_q.clkdiv_cnt == 16'd1);
      end

      // Context 1 update (clkdiv owned by Fetch/countdown; datapath by Execute).
      // ts_cnt ticks every cycle en[1] is high, including Fetch and TDM waits (H1/M3).
      if (sel1) begin
        ctx1_q            <= ex_ctx_out_s;
        ctx1_q.clkdiv_cnt <= ctx1_q.clkdiv_cnt;
      end else if (en[1]) begin
        ctx1_q.ts_cnt <= ctx1_q.ts_cnt + 16'd1;
      end

      if (fetch_sel1) begin
        ctx1_q.clkdiv_cnt <= clkdiv_reload1;
        clkdiv_zero_q[1]  <= (clkdiv_reload1 == 16'd0);
        frac_acc1_q       <= frac_sum1[7:0];
      end else if (en[1] && !clkdiv_zero_q[1]) begin
        ctx1_q.clkdiv_cnt <= ctx1_q.clkdiv_cnt - 16'd1;
        clkdiv_zero_q[1]  <= (ctx1_q.clkdiv_cnt == 16'd1);
      end
    end
  end

endmodule
`default_nettype wire
