// ChronoWire Shared Programmable 1-32 bit GF(2) CRC / LFSR / PRBS Engine
// Follows docs/architecture.md (v1.0) and src/cw_pkg.sv
// SPDX-License-Identifier: Apache-2.0
`default_nettype none

module cw_crc_lfsr (
  input  wire         clk,
  input  wire         rst_n,

  // Host register interface (regs 0x00..0x07)
  input  wire         reg_wr,
  input  wire [2:0]   reg_addr,
  input  wire [31:0]  reg_wdata,
  output logic [31:0] reg_rdata,

  // Direct SM wire-speed single-bit and registered multi-bit feed (OUT CRC, 1..8 / CTRL CRC_RST)
  input  wire         sm_bit_valid,
  input  wire         sm_bit,
  input  wire         sm_word_valid,
  input  wire [7:0]   sm_word_data,    // Transmission order: bit 0 fed first
  input  wire [2:0]   sm_word_cnt_m1,  // Bits to feed minus 1 (0=1 bit, 7=8 bits)
  input  wire         sm_rst,

  // Continuous readback outputs
  output logic [31:0] crc_result,
  output logic [31:0] crc_raw
);
  // Register addresses (matches docs/architecture.md)
  localparam logic [2:0] REG_POLY       = 3'h0;
  localparam logic [2:0] REG_INIT       = 3'h1;
  localparam logic [2:0] REG_XOROUT     = 3'h2;
  localparam logic [2:0] REG_CFG        = 3'h3;
  localparam logic [2:0] REG_DATA_IN    = 3'h4;
  localparam logic [2:0] REG_FAULT_MASK = 3'h5;
  localparam logic [2:0] REG_RESULT     = 3'h6;
  localparam logic [2:0] REG_RAW_STATE  = 3'h7;

  // Configuration and state registers
  logic [31:0] poly_reg;
  logic [31:0] init_reg;
  logic [31:0] xorout_reg;
  logic [5:0]  cfg_width;     // 1..32 (0 treated as 32)
  logic        cfg_ref_in;
  logic        cfg_ref_out;
  logic        cfg_lfsr_mode;
  logic [31:0] fault_mask_reg;

  // Internal shift register is MSB-aligned to bit 31 so the feedback tap is
  // always bit 31 (eliminating a 32:1 mux on the critical path).
  // Unused lower (32 - width) bits are always kept at 0.
  logic [31:0] state_msb;

  // Effective width clamped to 1..32 and pre-aligned static CSR derivatives
  // (registered on config writes to keep the 8-bit CRC path short).
  logic [5:0]  wr_width_eff;
  logic [4:0]  wr_shift_amt;
  logic [31:0] wr_width_mask;
  logic [31:0] wr_init_msb;
  logic [5:0]  width_eff_q;
  logic [4:0]  shift_amt_q;
  logic [31:0] width_mask_q;
  logic [31:0] poly_msb_q;
  logic [31:0] init_msb_q;

  always_comb begin
    if ((reg_wdata[5:0] == 6'd0) || (reg_wdata[5:0] > 6'd32)) begin
      wr_width_eff = 6'd32;
    end else begin
      wr_width_eff = reg_wdata[5:0];
    end
    wr_shift_amt  = 5'(6'd32 - wr_width_eff);
    wr_width_mask = (wr_width_eff == 6'd32) ? 32'hFFFF_FFFF
                                            : ((32'h0000_0001 << wr_width_eff[4:0]) - 32'd1);
    wr_init_msb   = init_reg << wr_shift_amt;
  end

  // Full 32-bit reversal: for an MSB-aligned width-bit value, bitrev32
  // directly yields the LSB-aligned width-bit reflection with upper bits 0.
  function automatic logic [31:0] bitrev32(input logic [31:0] v);
    integer i;
    begin
      bitrev32 = 32'd0;
      for (i = 0; i < 32; i = i + 1) begin
        bitrev32[31 - i] = v[i];
      end
    end
  endfunction

  // Single-bit GF(2) CRC / autonomous Galois LFSR step
  function automatic logic [31:0] crc_step1(
    input logic [31:0] s,
    input logic [31:0] p_msb,
    input logic        b_in,
    input logic        lfsr_m
  );
    logic fb;
    begin
      fb        = lfsr_m ? s[31] : (s[31] ^ b_in);
      crc_step1 = {s[30:0], 1'b0} ^ (fb ? p_msb : 32'd0);
    end
  endfunction

  // Registered multi-bit SM CRC input (keeps 8-step XOR chain off cw_sm_exec path)
  logic        sm_word_pend_q;
  logic [7:0]  sm_word_data_q;
  logic [2:0]  sm_word_cnt_q;

  // Combinational next-state computation shared between host REG_DATA_IN and
  // registered SM multi-bit feed (zero duplicated CRC XOR trees!)
  wire         host_data_in_wr = reg_wr && (reg_addr == REG_DATA_IN);
  logic [31:0] byte_step_state;
  logic [31:0] sm_word_state;
  logic [31:0] bit_step_state;
  logic [7:0]  din_byte;
  logic        din_ref;
  integer      k;

  always_comb begin
    if (!host_data_in_wr && sm_word_pend_q) begin
      din_byte = sm_word_data_q;
      din_ref  = 1'b1; // SM word is pre-ordered LSB-first (bit 0 transmitted first)
    end else begin
      din_byte = reg_wdata[7:0];
      din_ref  = cfg_ref_in;
    end
    byte_step_state = state_msb;
    sm_word_state   = state_msb;
    for (k = 0; k < 8; k = k + 1) begin
      byte_step_state = crc_step1(
        byte_step_state,
        poly_msb_q,
        din_ref ? din_byte[k] : din_byte[7 - k],
        cfg_lfsr_mode
      );
      if (k == {29'd0, sm_word_cnt_q}) begin
        sm_word_state = byte_step_state;
      end
    end

    bit_step_state = crc_step1(state_msb, poly_msb_q, sm_bit, cfg_lfsr_mode);
  end

  // Combinational finalized CRC and raw LSB-aligned state readback
  logic [31:0] state_aligned;
  logic [31:0] state_out_pre;

  always_comb begin
    state_aligned = state_msb >> shift_amt_q;
    state_out_pre = cfg_ref_out ? bitrev32(state_msb) : state_aligned;
    crc_raw       = state_aligned;
    crc_result    = (state_out_pre ^ xorout_reg ^ fault_mask_reg) & width_mask_q;
  end

  // Host register readback mux
  always_comb begin
    case (reg_addr)
      REG_POLY:       reg_rdata = poly_reg;
      REG_INIT:       reg_rdata = init_reg;
      REG_XOROUT:     reg_rdata = xorout_reg;
      REG_CFG:        reg_rdata = {23'd0, cfg_lfsr_mode, cfg_ref_out, cfg_ref_in, cfg_width};
      REG_DATA_IN:    reg_rdata = 32'd0;
      REG_FAULT_MASK: reg_rdata = fault_mask_reg;
      REG_RESULT:     reg_rdata = crc_result;
      REG_RAW_STATE:  reg_rdata = crc_raw;
      default:        reg_rdata = 32'd0;
    endcase
  end

  // Sequential registers and state updates
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      poly_reg       <= 32'd0;
      init_reg       <= 32'd0;
      xorout_reg     <= 32'd0;
      cfg_width      <= 6'd32;
      cfg_ref_in     <= 1'b0;
      cfg_ref_out    <= 1'b0;
      cfg_lfsr_mode  <= 1'b0;
      fault_mask_reg <= 32'd0;
      state_msb      <= 32'd0;
      width_eff_q    <= 6'd32;
      shift_amt_q    <= 5'd0;
      width_mask_q   <= 32'hFFFF_FFFF;
      poly_msb_q     <= 32'd0;
      init_msb_q     <= 32'd0;
      sm_word_pend_q <= 1'b0;
      sm_word_data_q <= 8'd0;
      sm_word_cnt_q  <= 3'd0;
    end else begin
      // Register writes (keep pre-aligned derivatives synchronized)
      if (reg_wr) begin
        case (reg_addr)
          REG_POLY: begin
            poly_reg   <= reg_wdata;
            poly_msb_q <= reg_wdata << shift_amt_q;
          end
          REG_INIT: begin
            init_reg   <= reg_wdata;
            init_msb_q <= reg_wdata << shift_amt_q;
          end
          REG_XOROUT:     xorout_reg     <= reg_wdata;
          REG_CFG: begin
            cfg_width     <= reg_wdata[5:0];
            cfg_ref_in    <= reg_wdata[6];
            cfg_ref_out   <= reg_wdata[7];
            cfg_lfsr_mode <= reg_wdata[8];
            width_eff_q   <= wr_width_eff;
            shift_amt_q   <= wr_shift_amt;
            width_mask_q  <= wr_width_mask;
            poly_msb_q    <= poly_reg << wr_shift_amt;
            init_msb_q    <= init_reg << wr_shift_amt;
          end
          REG_FAULT_MASK: fault_mask_reg <= reg_wdata;
          default: ;
        endcase
      end

      // State register update priority:
      // 1. Direct SM reset (co-scheduled with host REG_CFG / REG_INIT writes)
      // 2. Host INIT write (re-aligns to current or newly written width)
      // 3. Host CFG write that changes width (re-aligns seed to new width)
      // 4. Host DATA_IN write (feeds 8 bits in 1 cycle; preserves any buffered SM word)
      // 5. Buffered SM multi-bit feed (OUT CRC, 2..8; buffers any colliding SM feed)
      // 6. Direct SM single-bit feed (OUT CRC, 1)
      if (sm_rst) begin
        sm_word_pend_q <= 1'b0;
        if (reg_wr && (reg_addr == REG_INIT)) begin
          state_msb <= reg_wdata << shift_amt_q;
        end else if (reg_wr && (reg_addr == REG_CFG)) begin
          state_msb <= wr_init_msb;
        end else begin
          state_msb <= init_msb_q;
        end
      end else if (reg_wr && (reg_addr == REG_INIT)) begin
        sm_word_pend_q <= 1'b0;
        state_msb      <= reg_wdata << shift_amt_q;
      end else if (reg_wr && (reg_addr == REG_CFG) && (wr_width_eff != width_eff_q)) begin
        sm_word_pend_q <= 1'b0;
        state_msb      <= wr_init_msb;
      end else if (host_data_in_wr) begin
        state_msb <= byte_step_state;
        if (sm_word_valid) begin
          sm_word_pend_q <= 1'b1;
          sm_word_data_q <= sm_word_data;
          sm_word_cnt_q  <= sm_word_cnt_m1;
        end
      end else if (sm_word_pend_q) begin
        state_msb <= sm_word_state;
        if (sm_word_valid) begin
          sm_word_pend_q <= 1'b1;
          sm_word_data_q <= sm_word_data;
          sm_word_cnt_q  <= sm_word_cnt_m1;
        end else if (sm_bit_valid) begin
          sm_word_pend_q <= 1'b1;
          sm_word_data_q <= {7'd0, sm_bit};
          sm_word_cnt_q  <= 3'd0;
        end else begin
          sm_word_pend_q <= 1'b0;
        end
      end else if (sm_bit_valid) begin
        state_msb <= bit_step_state;
        if (sm_word_valid) begin
          sm_word_pend_q <= 1'b1;
          sm_word_data_q <= sm_word_data;
          sm_word_cnt_q  <= sm_word_cnt_m1;
        end
      end else if (sm_word_valid) begin
        sm_word_pend_q <= 1'b1;
        sm_word_data_q <= sm_word_data;
        sm_word_cnt_q  <= sm_word_cnt_m1;
      end
    end
  end

  // Silence unused warning placeholder (keep module clean under -Wall)
  wire _unused_crc = &{1'b0, cw_pkg::IMEM_ADDR_W[0]};

`ifdef CW_FORMAL_NO_SM_WORD
  // Inductive strengthening lemma when wrapper ties sm_word_valid=0:
  // checked in both basecase and induction step (zero assumptions added).
  always @(posedge clk) begin
    if (rst_n) assert (!sm_word_pend_q);
  end
`endif

endmodule
`default_nettype wire
