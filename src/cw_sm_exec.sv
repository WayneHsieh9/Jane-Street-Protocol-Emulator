// ChronoWire Pure Combinational Step Execution Unit (v1.0 Frozen ISA)
// Shared by cw_sm_barrel (multi-context TDM slot wheel) and cw_sm_core.
// Zero flip-flops inside: pure function (ctx_in, instr, inputs) -> (ctx_out, outputs).
// Packed-vector boundary for full Icarus / Verilator / Yosys 0.55+ compatibility.
//
// SPDX-License-Identifier: Apache-2.0
`default_nettype none

module cw_sm_exec #(
  parameter int IMEM_ADDR_W = cw_pkg::IMEM_ADDR_W,
  parameter int INSTR_W     = cw_pkg::INSTR_W,
  parameter int CTX_W       = 136
) (
  input  logic                   exec_valid,
  input  logic [CTX_W-1:0]       ctx_in,
  output logic [CTX_W-1:0]       ctx_out,

  input  logic [INSTR_W-1:0]     imem_rdata,

  // Active SM CSR config (packed flat vectors)
  input  logic [3:0]             cfg_in_base,
  input  logic [3:0]             cfg_out_base,
  input  logic [3:0]             cfg_set_base,
  input  logic [3:0]             cfg_sideset_base,
  input  logic [2:0]             cfg_out_cnt_m1,
  input  logic [2:0]             cfg_set_cnt_m1,
  input  logic [1:0]             cfg_sideset_cnt,
  input  logic [3:0]             cfg_jmp_pin,
  input  logic [IMEM_ADDR_W-1:0] cfg_wrap_top,
  input  logic [IMEM_ADDR_W-1:0] cfg_wrap_bot,
  input  logic [IMEM_ADDR_W-1:0] cfg_jmp_base,
  input  logic                   cfg_in_right,
  input  logic                   cfg_out_right,
  input  logic                   cfg_autopush,
  input  logic                   cfg_autopull,
  input  logic [3:0]             cfg_push_thresh,
  input  logic [3:0]             cfg_status_sel,

  // Unified pin bus
  input  logic [15:0]            in_bus,
  output logic [15:0]            pin_out_val,
  output logic [15:0]            pin_out_we,
  output logic [15:0]            pin_dir_val,
  output logic [15:0]            pin_dir_we,

  // TX FIFO
  input  logic [7:0]             tx_fifo_rdata,
  input  logic                   tx_fifo_empty,
  output logic                   tx_fifo_pop,

  // RX FIFO
  output logic                   rx_fifo_push,
  output logic [7:0]             rx_fifo_wdata,
  input  logic                   rx_fifo_full,

  // Global inter-SM IRQ matrix
  input  logic [7:0]             irq_in,
  output logic [7:0]             irq_set,
  output logic [7:0]             irq_clr,

  // Front-end slice interface
  input  logic [7:0]             fe_events,
  input  logic [7:0]             fe_rx_data,
  input  logic                   fe_rx_bit,
  input  logic                   fe_dpll_unlock,
  input  logic                   fe_arb_lost,
  output logic [7:0]             fe_ev_consume,
  output logic                   fe_tx_valid,
  output logic [7:0]             fe_tx_data,
  output logic [2:0]             fe_tx_cnt_m1,
  output logic                   fe_tx_bit_we,
  output logic                   fe_tx_bit_val,
  output logic                   fe_flush,
  output logic                   fe_eop,
  output logic                   fe_clr_err,

  // Shared GF(2) CRC / LFSR engine interface
  input  logic [15:0]            crc_lo,
  output logic                   crc_wr,
  output logic [7:0]             crc_wdata,
  output logic [2:0]             crc_cnt_m1,
  output logic                   crc_rst,
  output logic                   crc_sel_we,
  output logic                   crc_sel_hi,

  // CSR writeback for SET JMP_BASE_LO instruction
  output logic                   jmp_base_we,
  output logic [4:0]             jmp_base_wdata,

  output logic                   stalled_out
);

  // -------------------------------------------------------------------------
  // Helper Functions
  // -------------------------------------------------------------------------
  function automatic logic [15:0] bitrev16(input logic [15:0] v);
    for (int i = 0; i < 16; i++) begin
      bitrev16[i] = v[15 - i];
    end
  endfunction

  function automatic logic [7:0] bitrev8(input logic [7:0] v);
    for (int i = 0; i < 8; i++) begin
      bitrev8[i] = v[7 - i];
    end
  endfunction

  function automatic logic [15:0] read_pins_shifted(
    input logic [15:0] bus,
    input logic [3:0]  base
  );
    read_pins_shifted = 16'({bus, bus} >> base);
  endfunction

  function automatic logic [15:0] mask16_lut(input logic [4:0] n);
    unique case (n)
      5'd0:    mask16_lut = 16'h0000;
      5'd1:    mask16_lut = 16'h0001;
      5'd2:    mask16_lut = 16'h0003;
      5'd3:    mask16_lut = 16'h0007;
      5'd4:    mask16_lut = 16'h000F;
      5'd5:    mask16_lut = 16'h001F;
      5'd6:    mask16_lut = 16'h003F;
      5'd7:    mask16_lut = 16'h007F;
      5'd8:    mask16_lut = 16'h00FF;
      5'd9:    mask16_lut = 16'h01FF;
      5'd10:   mask16_lut = 16'h03FF;
      5'd11:   mask16_lut = 16'h07FF;
      5'd12:   mask16_lut = 16'h0FFF;
      5'd13:   mask16_lut = 16'h1FFF;
      5'd14:   mask16_lut = 16'h3FFF;
      5'd15:   mask16_lut = 16'h7FFF;
      default: mask16_lut = 16'hFFFF;
    endcase
  endfunction

  function automatic logic [7:0] pin_mask8_lut(input logic [2:0] cnt_m1);
    unique case (cnt_m1)
      3'd0: pin_mask8_lut = 8'h01;
      3'd1: pin_mask8_lut = 8'h03;
      3'd2: pin_mask8_lut = 8'h07;
      3'd3: pin_mask8_lut = 8'h0F;
      3'd4: pin_mask8_lut = 8'h1F;
      3'd5: pin_mask8_lut = 8'h3F;
      3'd6: pin_mask8_lut = 8'h7F;
      3'd7: pin_mask8_lut = 8'hFF;
    endcase
  endfunction

  function automatic logic [15:0] rotl16(
    input logic [15:0] v,
    input logic [3:0]  sh
  );
    /* verilator lint_off UNUSEDSIGNAL */
    logic [31:0] tmp;
    /* verilator lint_on UNUSEDSIGNAL */
    tmp    = {v, v} << sh;
    rotl16 = tmp[31:16];
  endfunction

  // -------------------------------------------------------------------------
  // Runtime Context State (swap point for future barrel-threaded slot wheel)

  cw_pkg::sm_ctx_t ctx_q;
  cw_pkg::sm_ctx_t ctx_d;
  assign ctx_q   = ctx_in;
  assign ctx_out = ctx_d;

  // -------------------------------------------------------------------------
  // Combinational Step Execution Engine (pure function of ctx_q + inputs)
  // -------------------------------------------------------------------------
  logic        tick;
  logic        stall;
  logic [2:0]  opcode;
  logic [4:0]  ds_field;
  logic [7:0]  operands;

  logic [2:0]  ss_val;
  logic [2:0]  ss_mask;
  logic [4:0]  delay_val;

  logic [IMEM_ADDR_W-1:0] next_pc_seq;
  logic [IMEM_ADDR_W-1:0] next_pc_override;
  logic                   pc_override;

  logic        status_bit;
  logic [15:0] status_word;
  logic [4:0]  push_thresh_eff;

  // Scratch locals for instruction execution
  logic [4:0]  cnt;
  logic [15:0] mask16;
  logic [15:0] in_src_val;
  logic [15:0] in_bits;
  logic [15:0] new_isr;
  logic [5:0]  new_isr_sum;
  logic [4:0]  new_isr_cnt;

  logic [15:0] cur_osr;
  logic [4:0]  cur_osr_cnt;
  logic        did_pre_autopull;
  logic [4:0]  out_shift;
  logic [15:0] out_val;
  logic [15:0] new_osr;
  logic [4:0]  new_osr_cnt;

  logic [15:0] mov_src_val;
  logic [15:0] mov_val;

  logic        jmp_take;
  logic        wait_val;

  // Shared single-shift pin-write descriptor (collapses 5 indexed loops)
  logic        pw_val_en;
  logic        pw_dir_en;
  logic [3:0]  pw_base;
  logic [7:0]  pw_mask8;
  logic [7:0]  pw_data8;
  logic [15:0] pw_val_rot;
  logic [15:0] pw_we_rot;
  logic [15:0] ss_val_rot;
  logic [15:0] ss_we_rot;

  always_comb begin
    // Defaults: hold runtime context, deassert all single-cycle side effects
    ctx_d            = ctx_q;
    tick             = 1'b0;
    stall            = 1'b0;
    pc_override      = 1'b0;
    next_pc_override = ctx_q.pc;

    pin_out_val      = 16'd0;
    pin_out_we       = 16'd0;
    pin_dir_val      = 16'd0;
    pin_dir_we       = 16'd0;

    tx_fifo_pop      = 1'b0;
    rx_fifo_push     = 1'b0;
    rx_fifo_wdata    = 8'd0;

    irq_set          = 8'd0;
    irq_clr          = 8'd0;

    fe_ev_consume    = 8'd0;
    fe_tx_valid      = 1'b0;
    fe_tx_data       = 8'd0;
    fe_tx_cnt_m1     = 3'd0;
    fe_tx_bit_we     = 1'b0;
    fe_tx_bit_val    = 1'b0;
    fe_flush         = 1'b0;
    fe_eop           = 1'b0;
    fe_clr_err       = 1'b0;

    crc_wr           = 1'b0;
    crc_wdata        = 8'd0;
    crc_cnt_m1       = 3'd0;
    crc_rst          = 1'b0;
    crc_sel_we       = 1'b0;
    crc_sel_hi       = 1'b0;

    jmp_base_we      = 1'b0;
    jmp_base_wdata   = 5'd0;

    stalled_out      = 1'b0;

    // Decode instruction fields
    opcode   = imem_rdata[15:13];
    ds_field = imem_rdata[12:8];
    operands = imem_rdata[7:0];

    // Split sideset / delay according to cfg_sideset_cnt (0..3)
    unique case (cfg_sideset_cnt)
      2'd0: begin
        ss_val    = 3'b000;
        ss_mask   = 3'b000;
        delay_val = ds_field;
      end
      2'd1: begin
        ss_val    = {2'b00, ds_field[4]};
        ss_mask   = 3'b001;
        delay_val = {1'b0, ds_field[3:0]};
      end
      2'd2: begin
        ss_val    = {1'b0, ds_field[4:3]};
        ss_mask   = 3'b011;
        delay_val = {2'b00, ds_field[2:0]};
      end
      2'd3: begin
        ss_val    = ds_field[4:2];
        ss_mask   = 3'b111;
        delay_val = {3'b000, ds_field[1:0]};
      end
    endcase

    // Sequential next PC with wrap_top -> wrap_bot
    if (ctx_q.pc == cfg_wrap_top) begin
      next_pc_seq = cfg_wrap_bot;
    end else begin
      next_pc_seq = ctx_q.pc + {{(IMEM_ADDR_W-1){1'b0}}, 1'b1};
    end

    // STATUS selector (all-1s when asserted, all-0s otherwise)
    unique case (cfg_status_sel)
      4'd0:    status_bit = tx_fifo_empty;
      4'd1:    status_bit = rx_fifo_full;
      4'd2:    status_bit = fe_events[cw_pkg::FE_EV_RX_BYTE];
      4'd3:    status_bit = fe_events[cw_pkg::FE_EV_TX_RDY];
      4'd4:    status_bit = fe_events[cw_pkg::FE_EV_SE0];
      4'd5:    status_bit = fe_events[cw_pkg::FE_EV_STUFFERR];
      4'd6:    status_bit = fe_events[cw_pkg::FE_EV_LOCK];
      4'd7:    status_bit = fe_rx_bit;
      4'd8:    status_bit = fe_dpll_unlock;
      4'd9:    status_bit = fe_events[cw_pkg::FE_EV_RX_BIT];
      4'd10:   status_bit = fe_arb_lost;
      default: status_bit = 1'b0;
    endcase
    status_word = status_bit ? 16'hFFFF : 16'h0000;

    push_thresh_eff = (cfg_push_thresh == 4'd0) ? 5'd16 : {1'b0, cfg_push_thresh};

    // Scratch defaults (avoid latches)
    cnt              = 5'd1;
    mask16           = 16'd0;
    in_src_val       = 16'd0;
    in_bits          = 16'd0;
    new_isr          = 16'd0;
    new_isr_sum      = 6'd0;
    new_isr_cnt      = 5'd0;
    cur_osr          = ctx_q.osr;
    cur_osr_cnt      = ctx_q.osr_cnt;
    did_pre_autopull = 1'b0;
    out_shift        = 5'd0;
    out_val          = 16'd0;
    new_osr          = ctx_q.osr;
    new_osr_cnt      = ctx_q.osr_cnt;
    mov_src_val      = 16'd0;
    mov_val          = 16'd0;
    jmp_take         = 1'b0;
    wait_val         = 1'b0;
    pw_val_en        = 1'b0;
    pw_dir_en        = 1'b0;
    pw_base          = cfg_out_base;
    pw_mask8         = 8'd0;
    pw_data8         = 8'd0;
    pw_val_rot       = 16'd0;
    pw_we_rot        = 16'd0;
    ss_val_rot       = 16'd0;
    ss_we_rot        = 16'd0;

    // Free-running timestamp counter when active (overridden by CTRL_TS_RST below)
    if (exec_valid) begin
      ctx_d.ts_cnt = ctx_q.ts_cnt + 16'd1;
    end

    // Scheduler owns clkdiv timing; exec_valid triggers exactly one step
    tick = exec_valid;

    // Instruction step
    if (tick) begin
      if (ctx_q.delay_cnt != 5'd0) begin
        // Inline post-instruction delay cycle (sideset already applied on exec)
        ctx_d.delay_cnt = ctx_q.delay_cnt - 5'd1;
      end else begin
        // Execute instruction at ctx_q.pc
        unique case (opcode)
          // -----------------------------------------------------------------
          // 000: JMP cond[7:5], target[4:0]
          // -----------------------------------------------------------------
          cw_pkg::OP_JMP: begin
            unique case (operands[7:5])
              cw_pkg::JMP_ALWAYS: jmp_take = 1'b1;
              cw_pkg::JMP_NOT_X:  jmp_take = (ctx_q.x == 16'd0);
              cw_pkg::JMP_X_DEC: begin
                jmp_take = (ctx_q.x != 16'd0);
                ctx_d.x  = ctx_q.x - 16'd1;
              end
              cw_pkg::JMP_NOT_Y:  jmp_take = (ctx_q.y == 16'd0);
              cw_pkg::JMP_Y_DEC: begin
                jmp_take = (ctx_q.y != 16'd0);
                ctx_d.y  = ctx_q.y - 16'd1;
              end
              cw_pkg::JMP_X_NE_Y:   jmp_take = (ctx_q.x != ctx_q.y);
              cw_pkg::JMP_PIN:      jmp_take = in_bus[cfg_jmp_pin];
              cw_pkg::JMP_NOT_OSRE: jmp_take = (ctx_q.osr_cnt != 5'd0);
              default:              jmp_take = 1'b0;
            endcase

            if (jmp_take) begin
              pc_override      = 1'b1;
              next_pc_override = cfg_jmp_base + {{(IMEM_ADDR_W-5){1'b0}}, operands[4:0]};
            end
          end

          // -----------------------------------------------------------------
          // 001: WAIT pol[7], src[6:5], idx[4:0]
          // -----------------------------------------------------------------
          cw_pkg::OP_WAIT: begin
            unique case (operands[6:5])
              cw_pkg::WAIT_GPIO: wait_val = in_bus[operands[3:0]];
              cw_pkg::WAIT_PIN:  wait_val = in_bus[cfg_in_base + operands[3:0]];
              cw_pkg::WAIT_IRQ:  wait_val = irq_in[operands[2:0]];
              cw_pkg::WAIT_FE:   wait_val = fe_events[operands[2:0]];
              default:           wait_val = 1'b0;
            endcase

            if (wait_val == operands[7]) begin
              if (operands[6:5] == cw_pkg::WAIT_IRQ && operands[4]) begin
                irq_clr[operands[2:0]] = 1'b1;
              end
            end else begin
              stall = 1'b1;
            end
          end

          // -----------------------------------------------------------------
          // 010: IN src[7:5], cnt[4:0] (0=16)
          // -----------------------------------------------------------------
          cw_pkg::OP_IN: begin
            cnt    = (operands[4] || (operands[3:0] == 4'd0)) ? 5'd16 : {1'b0, operands[3:0]};
            mask16 = mask16_lut(cnt);

            unique case (operands[7:5])
              cw_pkg::IN_PINS:   in_src_val = read_pins_shifted(in_bus, cfg_in_base);
              cw_pkg::IN_X:      in_src_val = ctx_q.x;
              cw_pkg::IN_Y:      in_src_val = ctx_q.y;
              cw_pkg::IN_NULL:   in_src_val = 16'd0;
              cw_pkg::IN_STATUS: in_src_val = status_word;
              cw_pkg::IN_FE_RX:  in_src_val = {8'h00, fe_rx_data};
              cw_pkg::IN_TS:     in_src_val = ctx_q.ts_latch;
              cw_pkg::IN_CRC_LO: in_src_val = crc_lo;
              default:           in_src_val = 16'd0;
            endcase

            in_bits = in_src_val & mask16;
            if (cfg_in_right) begin
              new_isr = (cnt == 5'd16) ? in_bits
                                       : ((ctx_q.isr >> cnt) | (in_bits << (5'd16 - cnt)));
            end else begin
              new_isr = (cnt == 5'd16) ? in_bits
                                       : ((ctx_q.isr << cnt) | in_bits);
            end

            new_isr_sum = {1'b0, ctx_q.isr_cnt} + {1'b0, cnt};
            new_isr_cnt = (new_isr_sum >= 6'd16) ? 5'd16 : new_isr_sum[4:0];

            if (cfg_autopush && (new_isr_cnt >= push_thresh_eff)) begin
              if (rx_fifo_full) begin
                stall = 1'b1;
              end else begin
                rx_fifo_push  = 1'b1;
                rx_fifo_wdata = (cfg_in_right && (push_thresh_eff <= 5'd8))
                                ? new_isr[15:8] : new_isr[7:0];
                ctx_d.isr     = 16'd0;
                ctx_d.isr_cnt = 5'd0;
              end
            end else begin
              ctx_d.isr     = new_isr;
              ctx_d.isr_cnt = new_isr_cnt;
            end
          end

          // -----------------------------------------------------------------
          // 011: OUT dst[7:5], cnt[4:0] (0=16)
          // -----------------------------------------------------------------
          cw_pkg::OP_OUT: begin
            cnt    = (operands[4] || (operands[3:0] == 4'd0)) ? 5'd16 : {1'b0, operands[3:0]};
            mask16 = mask16_lut(cnt);

            if (operands[7:5] == cw_pkg::OUT_FE_TX && !fe_events[cw_pkg::FE_EV_TX_RDY]) begin
              stall = 1'b1;
            end else if (cfg_autopull && (ctx_q.osr_cnt == 5'd0) && tx_fifo_empty) begin
              stall = 1'b1;
            end else begin
              // Pre-shift autopull when OSR is already empty
              if (cfg_autopull && (ctx_q.osr_cnt == 5'd0)) begin
                cur_osr          = {8'h00, tx_fifo_rdata};
                cur_osr_cnt      = 5'd8;
                tx_fifo_pop      = 1'b1;
                did_pre_autopull = 1'b1;
              end else begin
                cur_osr     = ctx_q.osr;
                cur_osr_cnt = ctx_q.osr_cnt;
              end

              if (cfg_out_right) begin
                out_val = cur_osr & mask16;
                new_osr = (cnt == 5'd16) ? 16'd0 : (cur_osr >> cnt);
              end else begin
                // MSB-first relative to valid bits in OSR[cur_osr_cnt-1:0]
                out_shift = (cur_osr_cnt > cnt) ? (cur_osr_cnt - cnt) : 5'd0;
                out_val   = (cur_osr >> out_shift) & mask16;
                new_osr   = cur_osr & mask16_lut(out_shift);
              end

              new_osr_cnt = (cur_osr_cnt > cnt) ? (cur_osr_cnt - cnt) : 5'd0;

              // Eager post-shift autopull (keeps JMP !OSRE continuous across bytes)
              if (!did_pre_autopull && cfg_autopull && (new_osr_cnt == 5'd0) && !tx_fifo_empty) begin
                ctx_d.osr     = {8'h00, tx_fifo_rdata};
                ctx_d.osr_cnt = 5'd8;
                tx_fifo_pop   = 1'b1;
              end else begin
                ctx_d.osr     = new_osr;
                ctx_d.osr_cnt = new_osr_cnt;
              end

              unique case (operands[7:5])
                cw_pkg::OUT_PINS: begin
                  pw_val_en = 1'b1;
                  pw_base   = cfg_out_base;
                  pw_mask8  = pin_mask8_lut(cfg_out_cnt_m1);
                  pw_data8  = out_val[7:0];
                end
                cw_pkg::OUT_X:    ctx_d.x = out_val;
                cw_pkg::OUT_Y:    ctx_d.y = out_val;
                cw_pkg::OUT_NULL: ;
                cw_pkg::OUT_PINDIRS: begin
                  pw_dir_en = 1'b1;
                  pw_base   = cfg_out_base;
                  pw_mask8  = pin_mask8_lut(cfg_out_cnt_m1);
                  pw_data8  = out_val[7:0];
                end
                cw_pkg::OUT_PC: begin
                  pc_override      = 1'b1;
                  next_pc_override = cfg_jmp_base + {{(IMEM_ADDR_W-5){1'b0}}, out_val[4:0]};
                end
                cw_pkg::OUT_FE_TX: begin
                  fe_tx_valid  = 1'b1;
                  fe_tx_cnt_m1 = (cnt >= 5'd8) ? 3'd7 : (cnt[2:0] - 3'd1);
                  fe_tx_data   = cfg_out_right
                                 ? out_val[7:0]
                                 : (bitrev8(out_val[7:0]) >> (3'd7 - fe_tx_cnt_m1));
                end
                cw_pkg::OUT_CRC: begin
                  crc_wr     = 1'b1;
                  crc_cnt_m1 = (cnt >= 5'd8) ? 3'd7 : (cnt[2:0] - 3'd1);
                  crc_wdata  = cfg_out_right
                               ? out_val[7:0]
                               : (bitrev8(out_val[7:0]) >> (3'd7 - crc_cnt_m1));
                end
                default: ;
              endcase
            end
          end

          // -----------------------------------------------------------------
          // 100: PUSH / PULL dir[7], iff[6], blk[5], sub[4:0]
          // -----------------------------------------------------------------
          cw_pkg::OP_PUSH_PULL: begin
            if (operands[7] == 1'b0) begin
              // PUSH ISR[7:0] -> RX FIFO, clear ISR
              if (operands[6] && (ctx_q.isr_cnt < push_thresh_eff)) begin
                // iff condition unmet: NOP
              end else if (rx_fifo_full) begin
                if (operands[5]) begin
                  stall = 1'b1;
                end else begin
                  ctx_d.isr     = 16'd0;
                  ctx_d.isr_cnt = 5'd0;
                end
              end else begin
                rx_fifo_push  = 1'b1;
                rx_fifo_wdata = ctx_q.isr[7:0];
                ctx_d.isr     = 16'd0;
                ctx_d.isr_cnt = 5'd0;
              end
            end else begin
              // PULL TX FIFO -> OSR[7:0], osr_cnt=8 (empty & !blk loads X[7:0])
              if (operands[6] && (ctx_q.osr_cnt != 5'd0)) begin
                // ifempty condition unmet: NOP
              end else if (tx_fifo_empty) begin
                if (operands[5]) begin
                  stall = 1'b1;
                end else begin
                  ctx_d.osr     = {8'h00, ctx_q.x[7:0]};
                  ctx_d.osr_cnt = 5'd8;
                end
              end else begin
                tx_fifo_pop   = 1'b1;
                ctx_d.osr     = {8'h00, tx_fifo_rdata};
                ctx_d.osr_cnt = 5'd8;
              end
            end
          end

          // -----------------------------------------------------------------
          // 101: MOV dst[7:5], op[4:3], src[2:0]
          // -----------------------------------------------------------------
          cw_pkg::OP_MOV: begin
            unique case (operands[2:0])
              cw_pkg::MOV_PINS:   mov_src_val = read_pins_shifted(in_bus, cfg_in_base);
              cw_pkg::MOV_X:      mov_src_val = ctx_q.x;
              cw_pkg::MOV_Y:      mov_src_val = ctx_q.y;
              cw_pkg::MOV_ISR:    mov_src_val = ctx_q.isr;
              cw_pkg::MOV_OSR:    mov_src_val = ctx_q.osr;
              cw_pkg::MOV_STATUS: mov_src_val = status_word;
              cw_pkg::MOV_CRC_LO: mov_src_val = crc_lo;
              cw_pkg::MOV_TS_LO:  mov_src_val = ctx_q.ts_latch;
              default:            mov_src_val = 16'd0;
            endcase

            unique case (operands[4:3])
              cw_pkg::MOV_NONE:   mov_val = mov_src_val;
              cw_pkg::MOV_INV:    mov_val = ~mov_src_val;
              cw_pkg::MOV_BITREV: mov_val = bitrev16(mov_src_val);
              default:            mov_val = mov_src_val;
            endcase

            unique case (operands[7:5])
              cw_pkg::MOV_PINS: begin
                pw_val_en = 1'b1;
                pw_base   = cfg_out_base;
                pw_mask8  = pin_mask8_lut(cfg_out_cnt_m1);
                pw_data8  = mov_val[7:0];
              end
              cw_pkg::MOV_X: ctx_d.x = mov_val;
              cw_pkg::MOV_Y: ctx_d.y = mov_val;
              cw_pkg::MOV_ISR: begin
                ctx_d.isr     = mov_val;
                ctx_d.isr_cnt = 5'd0;
              end
              cw_pkg::MOV_OSR: begin
                ctx_d.osr     = mov_val;
                ctx_d.osr_cnt = 5'd16;
              end
              default: ; // STATUS, CRC_LO, TS_LO are read-only sources
            endcase
          end

          // -----------------------------------------------------------------
          // 110: IRQ / CTRL is_ctrl[7], payload[6:0]
          // -----------------------------------------------------------------
          cw_pkg::OP_IRQ_CTRL: begin
            if (operands[7] == 1'b0) begin
              // IRQ: clr[6], wait[5], idx[2:0]
              if (operands[6]) begin
                irq_clr[operands[2:0]] = 1'b1;
                ctx_d.irq_waiting      = 1'b0;
              end else if (!operands[5]) begin
                irq_set[operands[2:0]] = 1'b1;
              end else begin
                // IRQ SET + WAIT: set once, then stall until flag is cleared
                if (!ctx_q.irq_waiting) begin
                  irq_set[operands[2:0]] = 1'b1;
                  ctx_d.irq_waiting      = 1'b1;
                  stall                  = 1'b1;
                end else if (irq_in[operands[2:0]]) begin
                  stall = 1'b1;
                end else begin
                  ctx_d.irq_waiting = 1'b0;
                end
              end
            end else begin
              // CTRL sub-commands: cmd[4:0]
              unique case (operands[4:0])
                cw_pkg::CTRL_FE_FLUSH: fe_flush = 1'b1;
                cw_pkg::CTRL_FE_EOP:   fe_eop   = 1'b1;
                cw_pkg::CTRL_CRC_RST:  crc_rst  = 1'b1;
                cw_pkg::CTRL_TS_RST: begin
                  ctx_d.ts_cnt   = 16'd0;
                  ctx_d.ts_latch = 16'd0;
                end
                cw_pkg::CTRL_TS_SNAP:  ctx_d.ts_latch = ctx_q.ts_cnt;
                cw_pkg::CTRL_CLR_ERR:    fe_clr_err = 1'b1;
                cw_pkg::CTRL_CRC_SEL_LO: begin
                  crc_sel_we = 1'b1;
                  crc_sel_hi = 1'b0;
                end
                cw_pkg::CTRL_CRC_SEL_HI: begin
                  crc_sel_we = 1'b1;
                  crc_sel_hi = 1'b1;
                end
                default:               ;
              endcase
            end
          end

          // -----------------------------------------------------------------
          // 111: SET dst[7:5], imm[4:0]
          // -----------------------------------------------------------------
          cw_pkg::OP_SET: begin
            unique case (operands[7:5])
              cw_pkg::SET_PINS: begin
                pw_val_en = 1'b1;
                pw_base   = cfg_set_base;
                pw_mask8  = pin_mask8_lut(cfg_set_cnt_m1);
                pw_data8  = {3'b000, operands[4:0]};
              end
              cw_pkg::SET_X: ctx_d.x = {11'd0, operands[4:0]};
              cw_pkg::SET_Y: ctx_d.y = {11'd0, operands[4:0]};
              cw_pkg::SET_PINDIRS: begin
                pw_dir_en = 1'b1;
                pw_base   = cfg_set_base;
                pw_mask8  = pin_mask8_lut(cfg_set_cnt_m1);
                pw_data8  = {3'b000, operands[4:0]};
              end
              cw_pkg::SET_JMP_BASE: begin
                jmp_base_we    = 1'b1;
                jmp_base_wdata = operands[4:0];
              end
              cw_pkg::SET_FE_TX_BIT: begin
                fe_tx_bit_we  = 1'b1;
                fe_tx_bit_val = operands[0];
              end
              default: ; // Reserved
            endcase
          end

          default: ;
        endcase

        // Apply single shared pin-write shift, then side-set overlay
        // (side-set applies immediately on stalls and overrides overlapping pins).
        pw_val_rot  = rotl16({8'd0, pw_data8 & pw_mask8}, pw_base);
        pw_we_rot   = rotl16({8'd0, pw_mask8},            pw_base);
        ss_val_rot  = rotl16({13'd0, ss_val & ss_mask},   cfg_sideset_base);
        ss_we_rot   = rotl16({13'd0, ss_mask},            cfg_sideset_base);

        pin_out_val = (ss_we_rot & ss_val_rot) | (~ss_we_rot & (pw_val_en ? pw_val_rot : 16'd0));
        pin_out_we  = ss_we_rot | (pw_val_en ? pw_we_rot : 16'd0);
        pin_dir_val = pw_dir_en ? pw_val_rot : 16'd0;
        pin_dir_we  = pw_dir_en ? pw_we_rot  : 16'd0;

        // Advance PC and load delay_cnt if not stalled
        if (stall) begin
          stalled_out = 1'b1;
        end else begin
          // Consume latched FE event pulses only when actually observed/read
          if ((opcode == cw_pkg::OP_WAIT) && (operands[6:5] == cw_pkg::WAIT_FE) && operands[7]) begin
            fe_ev_consume[operands[2:0]] = 1'b1;
          end else if ((opcode == cw_pkg::OP_IN) && (operands[7:5] == cw_pkg::IN_FE_RX)) begin
            fe_ev_consume[cw_pkg::FE_EV_RX_BYTE] = 1'b1;
          end
          ctx_d.delay_cnt = delay_val;
          ctx_d.pc        = pc_override ? next_pc_override : next_pc_seq;
        end
      end
    end
  end

endmodule
`default_nettype wire
