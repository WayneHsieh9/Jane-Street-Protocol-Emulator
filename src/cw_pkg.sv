// Shared package for ChronoWire (Jane Street Protocol Emulator ASIC)
// SPDX-License-Identifier: Apache-2.0
`default_nettype none

package cw_pkg;

  // Sizing parameters (backed by IHP CMOS5L RM_IHPSG13_1P_256x16_c2_bm_bist SRAM macro)
  localparam int IMEM_DEPTH   = 256;
  localparam int IMEM_ADDR_W  = 8;
  localparam int INSTR_W      = 16;
  localparam int NUM_SM       = 2;
  localparam int FIFO_DEPTH   = 16;
  localparam int FIFO_DATA_W  = 8;
  localparam int FIFO_CNT_W   = 5; // 0..16

  // 16-bit Instruction opcodes [15:13]
  localparam logic [2:0] OP_JMP       = 3'b000;
  localparam logic [2:0] OP_WAIT      = 3'b001;
  localparam logic [2:0] OP_IN        = 3'b010;
  localparam logic [2:0] OP_OUT       = 3'b011;
  localparam logic [2:0] OP_PUSH_PULL = 3'b100;
  localparam logic [2:0] OP_MOV       = 3'b101;
  localparam logic [2:0] OP_IRQ_CTRL  = 3'b110;
  localparam logic [2:0] OP_SET       = 3'b111;

  // JMP conditions [7:5]
  localparam logic [2:0] JMP_ALWAYS   = 3'd0;
  localparam logic [2:0] JMP_NOT_X    = 3'd1;
  localparam logic [2:0] JMP_X_DEC    = 3'd2;
  localparam logic [2:0] JMP_NOT_Y    = 3'd3;
  localparam logic [2:0] JMP_Y_DEC    = 3'd4;
  localparam logic [2:0] JMP_X_NE_Y   = 3'd5;
  localparam logic [2:0] JMP_PIN      = 3'd6;
  localparam logic [2:0] JMP_NOT_OSRE = 3'd7;

  // WAIT sources [6:5]
  localparam logic [1:0] WAIT_GPIO    = 2'd0;
  localparam logic [1:0] WAIT_PIN     = 2'd1;
  localparam logic [1:0] WAIT_IRQ     = 2'd2;
  localparam logic [1:0] WAIT_FE      = 2'd3;

  // FE_EVENT indices (all 8 exposed to firmware via WAIT FE_EVENT)
  /* verilator lint_off UNUSEDPARAM */
  localparam logic [2:0] FE_EV_RX_BIT   = 3'd0;
  localparam logic [2:0] FE_EV_RX_BYTE  = 3'd1;
  localparam logic [2:0] FE_EV_SE0      = 3'd2;
  localparam logic [2:0] FE_EV_EDGE     = 3'd3;
  localparam logic [2:0] FE_EV_STUFFERR = 3'd4;
  localparam logic [2:0] FE_EV_LOCK     = 3'd5;
  localparam logic [2:0] FE_EV_TX_RDY   = 3'd6;
  localparam logic [2:0] FE_EV_RX_EOP   = 3'd7;
  /* verilator lint_on UNUSEDPARAM */

  // IN sources [7:5]
  localparam logic [2:0] IN_PINS      = 3'd0;
  localparam logic [2:0] IN_X         = 3'd1;
  localparam logic [2:0] IN_Y         = 3'd2;
  localparam logic [2:0] IN_NULL      = 3'd3;
  localparam logic [2:0] IN_STATUS    = 3'd4;
  localparam logic [2:0] IN_FE_RX     = 3'd5;
  localparam logic [2:0] IN_TS        = 3'd6;
  localparam logic [2:0] IN_CRC_LO    = 3'd7;

  // OUT destinations [7:5]
  localparam logic [2:0] OUT_PINS     = 3'd0;
  localparam logic [2:0] OUT_X        = 3'd1;
  localparam logic [2:0] OUT_Y        = 3'd2;
  localparam logic [2:0] OUT_NULL     = 3'd3;
  localparam logic [2:0] OUT_PINDIRS  = 3'd4;
  localparam logic [2:0] OUT_PC       = 3'd5;
  localparam logic [2:0] OUT_FE_TX    = 3'd6;
  localparam logic [2:0] OUT_CRC      = 3'd7;

  // MOV ops [4:3]
  localparam logic [1:0] MOV_NONE     = 2'd0;
  localparam logic [1:0] MOV_INV      = 2'd1;
  localparam logic [1:0] MOV_BITREV   = 2'd2;

  // MOV dst/src [2:0] / [7:5]
  localparam logic [2:0] MOV_PINS     = 3'd0;
  localparam logic [2:0] MOV_X        = 3'd1;
  localparam logic [2:0] MOV_Y        = 3'd2;
  localparam logic [2:0] MOV_ISR      = 3'd3;
  localparam logic [2:0] MOV_OSR      = 3'd4;
  localparam logic [2:0] MOV_STATUS   = 3'd5;
  localparam logic [2:0] MOV_CRC_LO   = 3'd6;
  localparam logic [2:0] MOV_TS_LO    = 3'd7;

  // CTRL sub-commands when OP_IRQ_CTRL & instr[7]==1
  localparam logic [4:0] CTRL_FE_FLUSH = 5'd0;
  localparam logic [4:0] CTRL_FE_EOP   = 5'd1;
  localparam logic [4:0] CTRL_CRC_RST  = 5'd2;
  localparam logic [4:0] CTRL_TS_RST   = 5'd3;
  localparam logic [4:0] CTRL_TS_SNAP  = 5'd4;
  localparam logic [4:0] CTRL_CLR_ERR    = 5'd5;
  localparam logic [4:0] CTRL_CRC_SEL_LO = 5'd6;
  localparam logic [4:0] CTRL_CRC_SEL_HI = 5'd7;

  // SET destinations [7:5]
  localparam logic [2:0] SET_PINS      = 3'd0;
  localparam logic [2:0] SET_X         = 3'd1;
  localparam logic [2:0] SET_Y         = 3'd2;
  localparam logic [2:0] SET_PINDIRS   = 3'd3;
  localparam logic [2:0] SET_JMP_BASE  = 3'd4;
  localparam logic [2:0] SET_FE_TX_BIT = 3'd5;

  // Line Codec modes
  localparam logic [1:0] CODEC_RAW     = 2'd0;
  localparam logic [1:0] CODEC_NRZI    = 2'd1;
  localparam logic [1:0] CODEC_MANCH   = 2'd2;

  // Host SPI commands
  localparam logic [7:0] CMD_WRITE_IMEM = 8'h01;
  localparam logic [7:0] CMD_READ_IMEM  = 8'h02;
  localparam logic [7:0] CMD_WRITE_CSR  = 8'h03;
  localparam logic [7:0] CMD_READ_CSR   = 8'h04;
  localparam logic [7:0] CMD_PUSH_TX    = 8'h05;
  localparam logic [7:0] CMD_PULL_RX    = 8'h06;
  localparam logic [7:0] CMD_CRC_WRITE  = 8'h07;
  localparam logic [7:0] CMD_CRC_READ   = 8'h08;
  localparam logic [7:0] CMD_CTRL       = 8'h0F;

  // Per-SM CSR config bundle (driven by top-level CSR file into cw_sm_core & cw_front_end)
  typedef struct packed {
    logic [15:0] clkdiv;
    logic [3:0]  in_base;
    logic [3:0]  out_base;
    logic [3:0]  set_base;
    logic [3:0]  sideset_base;
    logic [2:0]  out_cnt_m1;
    logic [2:0]  set_cnt_m1;
    logic [1:0]  sideset_cnt;
    logic [3:0]  jmp_pin;
    logic        od_en;
    logic [6:0]  wrap_top;
    logic [6:0]  wrap_bot;
    logic [6:0]  jmp_base;
    logic        in_right;
    logic        out_right;
    logic        autopush;
    logic        autopull;
    logic [3:0]  push_thresh;
    logic [1:0]  codec_mode;
    logic        diff_en;
    logic        inv_tx;
    logic        inv_rx;
    logic        fe_tx_en;
    logic        fe_rx_en;
    logic        dpll_en;
    logic [2:0]  stuff_n;
    logic        stuff_pol;
    logic [2:0]  dpll_gain;
    logic [15:0] fe_period_q8_4;
    logic [3:0]  fe_out_pin;
    logic [3:0]  fe_in_pin;
    logic [3:0]  status_sel;
  } sm_cfg_t;

  // Per-SM runtime context (cleanly separated from step engine for future barrel-threaded wheel!)
  typedef struct packed {
    logic [IMEM_ADDR_W-1:0] pc;
    logic [15:0] x;
    logic [15:0] y;
    logic [15:0] osr;
    logic [15:0] isr;
    logic [4:0]  osr_cnt;
    logic [4:0]  isr_cnt;
    logic [4:0]  delay_cnt;
    logic [15:0] clkdiv_cnt;
    logic [15:0] ts_cnt;
    logic [15:0] ts_latch;
    logic        irq_waiting;
  } sm_ctx_t;

endpackage
`default_nettype wire
