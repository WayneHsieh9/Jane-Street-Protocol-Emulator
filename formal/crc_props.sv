// SymbiYosys formal verification wrapper for cw_crc_lfsr (src/cw_crc_lfsr.sv)
// SPDX-License-Identifier: Apache-2.0
//
// Properties verified (bounded smoke/regression; see split specs for deep proofs):
//   1. Reset state: crc_raw == 0, crc_result == 0, default width == 32
//   2. Golden GF(2) state/result equivalence across CSR writes, sm_rst, DATA_IN, sm_bit
//   3. FAULT_MASK XOR linearity: flipping fault_mask XORs result without mutating raw state
//   4. Read-only register writes (RESULT 0x06, RAW_STATE 0x07) ignored
// (Universal 8x bit vs byte-feed equivalence is in crc_byte_equiv.sby;
//  RTL-driven USB 2.0 CRC-5 vectors are in crc_usb5.sby.)
`default_nettype none

module cw_crc_formal (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        reg_wr,
    input  wire [2:0]  reg_addr,
    input  wire [31:0] reg_wdata,
    output wire [31:0] reg_rdata,
    input  wire        sm_bit_valid,
    input  wire        sm_bit,
    input  wire        sm_rst,
    output wire [31:0] crc_result,
    output wire [31:0] crc_raw
);

  // Unit Under Verification (src/cw_crc_lfsr.sv)
  cw_crc_lfsr dut (
      .clk         (clk),
      .rst_n       (rst_n),
      .reg_wr      (reg_wr),
      .reg_addr    (reg_addr),
      .reg_wdata   (reg_wdata),
      .reg_rdata   (reg_rdata),
      .sm_bit_valid  (sm_bit_valid),
      .sm_bit        (sm_bit),
      .sm_word_valid (1'b0),
      .sm_word_data  (8'd0),
      .sm_word_cnt_m1(3'd0),
      .sm_rst        (sm_rst),
      .crc_result  (crc_result),
      .crc_raw     (crc_raw)
  );

`ifdef FORMAL
  localparam [2:0] REG_POLY       = 3'h0;
  localparam [2:0] REG_INIT       = 3'h1;
  localparam [2:0] REG_XOROUT     = 3'h2;
  localparam [2:0] REG_CFG        = 3'h3;
  localparam [2:0] REG_DATA_IN    = 3'h4;
  localparam [2:0] REG_FAULT_MASK = 3'h5;
  localparam [2:0] REG_RESULT     = 3'h6;
  localparam [2:0] REG_RAW_STATE  = 3'h7;

  function automatic [31:0] ref_bits(input [31:0] val, input [5:0] width);
    integer k;
    reg [31:0] rev;
    reg [31:0] m;
    begin
      m = crc_width_mask(width);
      rev = 32'd0;
      for (k = 0; k < 32; k = k + 1) begin
        rev[31 - k] = val[k] & m[k];
      end
      ref_bits = rev >> (6'd32 - width);
    end
  endfunction

  function automatic [5:0] eff_width(input [5:0] w);
    begin
      eff_width = ((w == 6'd0) || (w > 6'd32)) ? 6'd32 : w;
    end
  endfunction

  function automatic [31:0] crc_width_mask(input [5:0] width);
    begin
      if (width >= 6'd32) begin
        crc_width_mask = 32'hFFFF_FFFF;
      end else begin
        crc_width_mask = (32'd1 << width) - 32'd1;
      end
    end
  endfunction

  function automatic [31:0] crc_step_bit(
      input [31:0] state,
      input        din,
      input [5:0]  width,
      input [31:0] poly,
      input        lfsr_mode
  );
    reg [31:0] mask;
    reg        fb;
    reg [31:0] nxt;
    begin
      mask = crc_width_mask(width);
      fb   = lfsr_mode ? state[width - 1] : (din ^ state[width - 1]);
      nxt  = (state << 1) & mask;
      if (fb) begin
        nxt = nxt ^ (poly & mask);
      end
      crc_step_bit = nxt;
    end
  endfunction

  function automatic [31:0] crc_step_byte(
      input [31:0] state,
      input [7:0]  b,
      input [5:0]  width,
      input [31:0] poly,
      input        ref_in,
      input        lfsr_mode
  );
    integer k;
    reg [31:0] s;
    reg        din;
    begin
      s = state;
      for (k = 0; k < 8; k = k + 1) begin
        din = ref_in ? b[k] : b[7 - k];
        s   = crc_step_bit(s, din, width, poly, lfsr_mode);
      end
      crc_step_byte = s;
    end
  endfunction

  // Shadow CSR & state model
  reg [31:0] sh_poly;
  reg [31:0] sh_init;
  reg [31:0] sh_xorout;
  reg [5:0]  sh_width;
  reg        sh_ref_in;
  reg        sh_ref_out;
  reg        sh_lfsr_mode;
  reg [31:0] sh_fault_mask;
  reg [31:0] sh_state;

  wire [5:0] width_e = eff_width(sh_width);
  wire [5:0] wr_width_e = eff_width(reg_wdata[5:0]);
  wire [31:0] mask_w = crc_width_mask(width_e);

  reg f_past_valid = 1'b0;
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
      sh_poly       <= 32'd0;
      sh_init       <= 32'd0;
      sh_xorout     <= 32'd0;
      sh_width      <= 6'd32;
      sh_ref_in     <= 1'b0;
      sh_ref_out    <= 1'b0;
      sh_lfsr_mode  <= 1'b0;
      sh_fault_mask <= 32'd0;
      sh_state      <= 32'd0;
    end else begin
      if (reg_wr) begin
        case (reg_addr)
          REG_POLY:       sh_poly       <= reg_wdata;
          REG_INIT:       sh_init       <= reg_wdata;
          REG_XOROUT:     sh_xorout     <= reg_wdata;
          REG_CFG: begin
            sh_width     <= reg_wdata[5:0];
            sh_ref_in    <= reg_wdata[6];
            sh_ref_out   <= reg_wdata[7];
            sh_lfsr_mode <= reg_wdata[8];
          end
          REG_FAULT_MASK: sh_fault_mask <= reg_wdata;
          default: ; // RO regs 0x06/0x07 ignored; DATA_IN handled below
        endcase
      end

      if (sm_rst) begin
        if (reg_wr && (reg_addr == REG_INIT)) begin
          sh_state <= reg_wdata & mask_w;
        end else if (reg_wr && (reg_addr == REG_CFG)) begin
          sh_state <= sh_init & crc_width_mask(wr_width_e);
        end else begin
          sh_state <= sh_init & mask_w;
        end
      end else if (reg_wr && (reg_addr == REG_INIT)) begin
        sh_state <= reg_wdata & mask_w;
      end else if (reg_wr && (reg_addr == REG_CFG) && (wr_width_e != width_e)) begin
        sh_state <= sh_init & crc_width_mask(wr_width_e);
      end else if (reg_wr && (reg_addr == REG_DATA_IN)) begin
        sh_state <= crc_step_byte(sh_state, reg_wdata[7:0], width_e, sh_poly, sh_ref_in, sh_lfsr_mode);
      end else if (sm_bit_valid) begin
        sh_state <= crc_step_bit(sh_state, sm_bit, width_e, sh_poly, sh_lfsr_mode);
      end
    end
  end

  wire [31:0] res_no_flt  = ((sh_ref_out ? ref_bits(sh_state, width_e) : sh_state) ^ sh_xorout) & mask_w;
  wire [31:0] expected_rs = (res_no_flt ^ sh_fault_mask) & mask_w;

  // Note: full universal 8x single-bit vs byte-feed equivalence and RTL-driven
  // USB 2.0 CRC-5 vectors are proved in formal/crc_byte_equiv.sby and
  // formal/crc_usb5.sby respectively to avoid redundant per-cycle unrolling here.

  always @(posedge clk) begin
    if (f_past_valid && !$past(rst_n)) begin
      // 1. Reset state
      assert (crc_raw == 32'd0);
      assert (crc_result == 32'd0);
    end

    if (rst_n) begin
      // 2. Full state, finalized result, and reg_rdata match golden model
      assert (crc_raw == (sh_state & mask_w));
      assert (crc_result == expected_rs);
      if (reg_addr == REG_RESULT) begin
        assert (reg_rdata == crc_result);
      end
      if (reg_addr == REG_RAW_STATE) begin
        assert (reg_rdata == crc_raw);
      end

      // 3. FAULT_MASK XOR linearity (changing fault_mask leaves crc_raw untouched)
      if (f_past_valid && $past(rst_n) && $past(reg_wr) && ($past(reg_addr) == REG_FAULT_MASK) &&
          !$past(sm_rst) && !$past(sm_bit_valid)) begin
        assert (crc_raw == $past(crc_raw));
        assert ((crc_result ^ $past(crc_result)) == (($past(reg_wdata) ^ $past(sh_fault_mask)) & mask_w));
      end

      // 4. Read-only register writes ignored
      if (f_past_valid && $past(rst_n) && $past(reg_wr) &&
          (($past(reg_addr) == REG_RESULT) || ($past(reg_addr) == REG_RAW_STATE)) &&
          !$past(sm_rst) && !$past(sm_bit_valid)) begin
        assert (crc_raw == $past(crc_raw));
        assert (crc_result == $past(crc_result));
      end

      // Reachability covers
      cover (sh_fault_mask != 32'd0 && crc_raw != 32'd0);
      cover (sh_ref_in && sh_ref_out && width_e == 6'd5 && crc_result != 32'd0);
    end
  end
`endif

endmodule
`default_nettype wire
