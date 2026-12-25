// ChronoWire Programmable State Machine Core (v1.0 Frozen ISA)
// Cleanly separated into:
//   1. Runtime context state (sm_ctx_t ctx_q) — single register bundle
//   2. Pure combinational step execution logic (ctx_q -> ctx_d + outputs)
// This separation allows swapping the top-level 2-core instantiation for a
// barrel-threaded TDM slot wheel (multi-context array sharing one step engine)
// without modifying the ISA datapath.
//
// Packed-vector ports are used on the module boundary for maximum compatibility
// with Icarus Verilog, Verilator, and Yosys.
//
// Open-drain handling:
//   pin_out_val/pin_out_we/pin_dir_val/pin_dir_we carry logical values and
//   per-pin write-enable strobes. cfg_od_en is exported as pin_od_en so the
//   top-level pin mux applies open-drain uniformly across SM and FE drivers:
//     - pin_od_en == 0: out = val,  oe = dir
//     - pin_od_en == 1: out = 1'b0, oe = ~val  (val=0 pulls LOW, val=1 Hi-Z)
//
// SPDX-License-Identifier: Apache-2.0
`default_nettype none

module cw_sm_core #(
  parameter int IMEM_ADDR_W = cw_pkg::IMEM_ADDR_W,
  parameter int INSTR_W     = cw_pkg::INSTR_W
) (
  input  logic                   clk,
  input  logic                   rst_n,
  input  logic                   soft_rst,
  input  logic                   en,
  input  logic                   step_pulse,

  // IMEM fetch port (combinational rdata)
  output logic [IMEM_ADDR_W-1:0] imem_addr,
  input  logic [INSTR_W-1:0]     imem_rdata,

  // Per-SM CSR config (packed flat vectors; subset used by SM core)
  input  logic [15:0]            cfg_clkdiv,
  input  logic [3:0]             cfg_in_base,
  input  logic [3:0]             cfg_out_base,
  input  logic [3:0]             cfg_set_base,
  input  logic [3:0]             cfg_sideset_base,
  input  logic [2:0]             cfg_out_cnt_m1,
  input  logic [2:0]             cfg_set_cnt_m1,
  input  logic [1:0]             cfg_sideset_cnt,
  input  logic [3:0]             cfg_jmp_pin,
  input  logic                   cfg_od_en,
  input  logic [6:0]             cfg_wrap_top,
  input  logic [6:0]             cfg_wrap_bot,
  input  logic [6:0]             cfg_jmp_base,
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
  output logic                   pin_od_en,

  // TX FIFO (read / pop)
  input  logic [7:0]             tx_fifo_rdata,
  input  logic                   tx_fifo_empty,
  output logic                   tx_fifo_pop,

  // RX FIFO (write / push)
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
  output logic                   fe_tx_valid,
  output logic [7:0]             fe_tx_data,
  output logic                   fe_tx_bit_we,
  output logic                   fe_tx_bit_val,
  output logic                   fe_flush,
  output logic                   fe_eop,
  output logic                   fe_clr_err,

  // Shared GF(2) CRC / LFSR engine interface
  input  logic [15:0]            crc_lo,
  output logic                   crc_wr,
  output logic [7:0]             crc_wdata,
  output logic                   crc_rst,

  // CSR writeback for SET JMP_BASE_LO instruction
  output logic                   jmp_base_we,
  output logic [4:0]             jmp_base_wdata,

  // Status / debug readback
  output logic [IMEM_ADDR_W-1:0] pc_out,
  output logic                   running_out,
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

  function automatic logic [15:0] read_pins_shifted(
    input logic [15:0] bus,
    input logic [3:0]  base
  );
    read_pins_shifted = 16'({bus, bus} >> base);
  endfunction

  // -------------------------------------------------------------------------
  // Runtime Context State (swap point for future barrel-threaded slot wheel)
  // -------------------------------------------------------------------------
  cw_pkg::sm_ctx_t ctx_q;
  cw_pkg::sm_ctx_t ctx_d;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      ctx_q <= '0;
    end else if (soft_rst) begin
      ctx_q    <= '0;
      ctx_q.pc <= cfg_jmp_base;
    end else begin
      ctx_q <= ctx_d;
    end
  end

  assign imem_addr   = ctx_q.pc;
  assign pc_out      = ctx_q.pc;
  assign running_out = en;
  assign pin_od_en   = cfg_od_en;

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
  logic [3:0]  pin_cnt;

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

    fe_tx_valid      = 1'b0;
    fe_tx_data       = 8'd0;
    fe_tx_bit_we     = 1'b0;
    fe_tx_bit_val    = 1'b0;
    fe_flush         = 1'b0;
    fe_eop           = 1'b0;
    fe_clr_err       = 1'b0;

    crc_wr           = 1'b0;
    crc_wdata        = 8'd0;
    crc_rst          = 1'b0;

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
    pin_cnt          = 4'd0;

    // Free-running timestamp counter when active (overridden by CTRL_TS_RST below)
    if (en || step_pulse) begin
      ctx_d.ts_cnt = ctx_q.ts_cnt + 16'd1;
    end

    // Clock divider tick generation (step_pulse bypasses clkdiv when halted)
    if (en) begin
      if (ctx_q.clkdiv_cnt == 16'd0) begin
        tick             = 1'b1;
        ctx_d.clkdiv_cnt = cfg_clkdiv;
      end else begin
        tick             = 1'b0;
        ctx_d.clkdiv_cnt = ctx_q.clkdiv_cnt - 16'd1;
      end
    end else if (step_pulse) begin
      tick             = 1'b1;
      ctx_d.clkdiv_cnt = cfg_clkdiv;
    end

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
              next_pc_override = cfg_jmp_base + {2'b00, operands[4:0]};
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
            cnt    = (operands[4:0] == 5'd0 || operands[4:0] > 5'd16) ? 5'd16 : operands[4:0];
            mask16 = (cnt == 5'd16) ? 16'hFFFF : ((16'h0001 << cnt) - 16'h0001);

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
            cnt    = (operands[4:0] == 5'd0 || operands[4:0] > 5'd16) ? 5'd16 : operands[4:0];
            mask16 = (cnt == 5'd16) ? 16'hFFFF : ((16'h0001 << cnt) - 16'h0001);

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
                new_osr   = (out_shift == 5'd0) ? 16'd0
                                                : (cur_osr & ((16'h0001 << out_shift) - 16'h0001));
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

              pin_cnt = {1'b0, cfg_out_cnt_m1} + 4'd1;
              unique case (operands[7:5])
                cw_pkg::OUT_PINS: begin
                  for (int k = 0; k < 8; k++) begin
                    if (4'(k) < pin_cnt) begin
                      pin_out_val[cfg_out_base + 4'(k)] = out_val[k];
                      pin_out_we[cfg_out_base  + 4'(k)] = 1'b1;
                    end
                  end
                end
                cw_pkg::OUT_X:    ctx_d.x = out_val;
                cw_pkg::OUT_Y:    ctx_d.y = out_val;
                cw_pkg::OUT_NULL: ;
                cw_pkg::OUT_PINDIRS: begin
                  for (int k = 0; k < 8; k++) begin
                    if (4'(k) < pin_cnt) begin
                      pin_dir_val[cfg_out_base + 4'(k)] = out_val[k];
                      pin_dir_we[cfg_out_base  + 4'(k)] = 1'b1;
                    end
                  end
                end
                cw_pkg::OUT_PC: begin
                  pc_override      = 1'b1;
                  next_pc_override = cfg_jmp_base + {2'b00, out_val[4:0]};
                end
                cw_pkg::OUT_FE_TX: begin
                  fe_tx_valid = 1'b1;
                  fe_tx_data  = out_val[7:0];
                end
                cw_pkg::OUT_CRC: begin
                  crc_wr    = 1'b1;
                  crc_wdata = out_val[7:0];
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

            pin_cnt = {1'b0, cfg_out_cnt_m1} + 4'd1;
            unique case (operands[7:5])
              cw_pkg::MOV_PINS: begin
                for (int k = 0; k < 8; k++) begin
                  if (4'(k) < pin_cnt) begin
                    pin_out_val[cfg_out_base + 4'(k)] = mov_val[k];
                    pin_out_we[cfg_out_base  + 4'(k)] = 1'b1;
                  end
                end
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
                cw_pkg::CTRL_CLR_ERR:  fe_clr_err     = 1'b1;
                default:               ;
              endcase
            end
          end

          // -----------------------------------------------------------------
          // 111: SET dst[7:5], imm[4:0]
          // -----------------------------------------------------------------
          cw_pkg::OP_SET: begin
            pin_cnt = {1'b0, cfg_set_cnt_m1} + 4'd1;
            unique case (operands[7:5])
              cw_pkg::SET_PINS: begin
                for (int k = 0; k < 8; k++) begin
                  if (4'(k) < pin_cnt) begin
                    pin_out_val[cfg_set_base + 4'(k)] = (k < 5) ? operands[k] : 1'b0;
                    pin_out_we[cfg_set_base  + 4'(k)] = 1'b1;
                  end
                end
              end
              cw_pkg::SET_X: ctx_d.x = {11'd0, operands[4:0]};
              cw_pkg::SET_Y: ctx_d.y = {11'd0, operands[4:0]};
              cw_pkg::SET_PINDIRS: begin
                for (int k = 0; k < 8; k++) begin
                  if (4'(k) < pin_cnt) begin
                    pin_dir_val[cfg_set_base + 4'(k)] = (k < 5) ? operands[k] : 1'b0;
                    pin_dir_we[cfg_set_base  + 4'(k)] = 1'b1;
                  end
                end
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

        // Side-set applies immediately on execution (including during stalls!)
        // and takes priority over OUT/SET/MOV on overlapping pins.
        for (int k = 0; k < 3; k++) begin
          if (ss_mask[k]) begin
            pin_out_val[cfg_sideset_base + 4'(k)] = ss_val[k];
            pin_out_we[cfg_sideset_base  + 4'(k)] = 1'b1;
          end
        end

        // Advance PC and load delay_cnt if not stalled
        if (stall) begin
          stalled_out = 1'b1;
        end else begin
          ctx_d.delay_cnt = delay_val;
          ctx_d.pc        = pc_override ? next_pc_override : next_pc_seq;
        end
      end
    end
  end

endmodule
`default_nettype wire
