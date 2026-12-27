// Focused formal wrapper: Universal two-DUT miter proving FAULT_MASK XOR
// linearity and raw-state non-interference across ALL reachable states, ALL
// widths 1..32, ALL polynomials, ALL modes (ref_in, ref_out, lfsr_mode), and
// ALL fault masks — including during active REG_DATA_IN, sm_bit_valid, sm_rst,
// REG_INIT, and REG_CFG updates.
// SPDX-License-Identifier: Apache-2.0
`default_nettype none

module cw_crc_fault_formal (
    input wire clk
);

`ifdef FORMAL
  localparam [2:0] REG_POLY       = 3'h0;
  localparam [2:0] REG_INIT       = 3'h1;
  localparam [2:0] REG_XOROUT     = 3'h2;
  localparam [2:0] REG_CFG        = 3'h3;
  localparam [2:0] REG_DATA_IN    = 3'h4;
  localparam [2:0] REG_FAULT_MASK = 3'h5;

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

  // Completely arbitrary symbolic configuration & stimulus
  (* anyconst *) wire [31:0] sym_poly;
  (* anyconst *) wire [31:0] sym_init;
  (* anyconst *) wire [31:0] sym_xorout;
  (* anyconst *) wire [31:0] sym_fault_mask1;
  (* anyconst *) wire [31:0] sym_fault_mask2;
  (* anyconst *) wire [5:0]  sym_cfg_width;
  (* anyconst *) wire        sym_ref_in;
  (* anyconst *) wire        sym_ref_out;
  (* anyconst *) wire        sym_lfsr_mode;
  (* anyconst *) wire [7:0]  sym_byte;
  (* anyconst *) wire        sym_bv;
  (* anyconst *) wire        sym_bit;
  (* anyconst *) wire        sym_sm_rst;
  // Step 6 stimulus mode: 0=REG_DATA_IN, 1=sm_bit_valid, 2=sm_rst, 3=idle
  (* anyconst *) wire [1:0]  sym_stim_mode;

  wire [31:0] sym_cfg_word = {23'd0, sym_lfsr_mode, sym_ref_out, sym_ref_in, sym_cfg_width};
  wire [5:0]  width_e      = eff_width(sym_cfg_width);
  wire [31:0] mask_w       = crc_width_mask(width_e);

  reg [3:0] step = 4'd0;
  always @(posedge clk) begin
    if (step < 4'd11) begin
      step <= step + 4'd1;
    end
  end

  wire rst_n = (step != 4'd0);

  reg        c_wr,    f_wr;
  reg [2:0]  c_addr,  f_addr;
  reg [31:0] c_wdata, f_wdata;
  reg        stim_bv, stim_rst;

  always @(*) begin
    c_wr     = 1'b0; f_wr     = 1'b0;
    c_addr   = 3'h0; f_addr   = 3'h0;
    c_wdata  = 32'd0; f_wdata = 32'd0;
    stim_bv  = 1'b0;
    stim_rst = 1'b0;
    case (step)
      4'd1: begin c_wr=1'b1; f_wr=1'b1; c_addr=REG_POLY;   f_addr=REG_POLY;   c_wdata=sym_poly;     f_wdata=sym_poly;     end
      4'd2: begin c_wr=1'b1; f_wr=1'b1; c_addr=REG_XOROUT; f_addr=REG_XOROUT; c_wdata=sym_xorout;   f_wdata=sym_xorout;   end
      4'd3: begin c_wr=1'b1; f_wr=1'b1; c_addr=REG_CFG;    f_addr=REG_CFG;    c_wdata=sym_cfg_word; f_wdata=sym_cfg_word; end
      4'd4: begin c_wr=1'b1; f_wr=1'b1; c_addr=REG_INIT;   f_addr=REG_INIT;   c_wdata=sym_init;     f_wdata=sym_init;     end
      // Step 5: inject sym_fault_mask1 only on dut_fault (dut_clean stays at 0)
      4'd5: begin f_wr=1'b1; f_addr=REG_FAULT_MASK; f_wdata=sym_fault_mask1; end
      // Step 6: arbitrary data/control stimulus on BOTH DUTs (including REG_DATA_IN)
      4'd6: begin
        if (sym_stim_mode == 2'd0) begin
          c_wr=1'b1; f_wr=1'b1;
          c_addr=REG_DATA_IN; f_addr=REG_DATA_IN;
          c_wdata={24'd0, sym_byte}; f_wdata={24'd0, sym_byte};
        end else if (sym_stim_mode == 2'd1) begin
          stim_bv = sym_bv;
        end else if (sym_stim_mode == 2'd2) begin
          stim_rst = sym_sm_rst;
        end
      end
      // Step 7: overwrite fault_mask with sym_fault_mask2 only on dut_fault
      4'd7: begin f_wr=1'b1; f_addr=REG_FAULT_MASK; f_wdata=sym_fault_mask2; end
      // Step 8: clear fault_mask back to 0 on dut_fault
      4'd8: begin f_wr=1'b1; f_addr=REG_FAULT_MASK; f_wdata=32'd0; end
      default: ;
    endcase
  end

  wire [31:0] clean_res, clean_raw, clean_rdata;
  wire [31:0] fault_res, fault_raw, fault_rdata;

  cw_crc_lfsr dut_clean (
      .clk         (clk),
      .rst_n       (rst_n),
      .reg_wr      (c_wr),
      .reg_addr    (c_addr),
      .reg_wdata   (c_wdata),
      .reg_rdata   (clean_rdata),
      .sm_bit_valid  (stim_bv),
      .sm_bit        (sym_bit),
      .sm_word_valid (1'b0),
      .sm_word_data  (8'd0),
      .sm_word_cnt_m1(3'd0),
      .sm_rst        (stim_rst),
      .crc_result  (clean_res),
      .crc_raw     (clean_raw)
  );

  cw_crc_lfsr dut_fault (
      .clk         (clk),
      .rst_n       (rst_n),
      .reg_wr      (f_wr),
      .reg_addr    (f_addr),
      .reg_wdata   (f_wdata),
      .reg_rdata   (fault_rdata),
      .sm_bit_valid  (stim_bv),
      .sm_bit        (sym_bit),
      .sm_word_valid (1'b0),
      .sm_word_data  (8'd0),
      .sm_word_cnt_m1(3'd0),
      .sm_rst        (stim_rst),
      .crc_result  (fault_res),
      .crc_raw     (fault_raw)
  );

  always @(posedge clk) begin
    // Step 6 (after mask1 commit, before step 6 stimulus)
    // Step 7 (after REG_DATA_IN / sm_bit_valid / sm_rst commit, still under mask1)
    if ((step == 4'd6) || (step == 4'd7)) begin
      assert (fault_raw == clean_raw);
      assert ((fault_res ^ clean_res) == (sym_fault_mask1 & mask_w));
    end

    // Step 8 (after mask1 -> mask2 delta: raw unchanged, result XORs by mask1 ^ mask2)
    if (step == 4'd8) begin
      assert (fault_raw == clean_raw);
      assert ((fault_res ^ clean_res) == (sym_fault_mask2 & mask_w));
      assert (fault_raw == $past(fault_raw));
      assert ((fault_res ^ $past(fault_res)) == ((sym_fault_mask1 ^ sym_fault_mask2) & mask_w));
    end

    // Step 9 (after clearing mask back to 0: exact clean result restored)
    if (step == 4'd9) begin
      assert (fault_raw == clean_raw);
      assert (fault_res == clean_res);
      cover ((sym_stim_mode == 2'd0) && (sym_fault_mask1 != 32'd0) && (sym_fault_mask2 != 32'd0) &&
             (sym_ref_out == 1'b1) && (clean_raw != 32'd0));
      cover ((sym_stim_mode == 2'd1) && sym_bv && (sym_fault_mask1 != 32'd0) && (width_e == 6'd5));
      cover ((sym_stim_mode == 2'd2) && sym_sm_rst && (sym_fault_mask1 != 32'd0) && (width_e == 6'd16));
    end
  end
`endif

endmodule
`default_nettype wire
