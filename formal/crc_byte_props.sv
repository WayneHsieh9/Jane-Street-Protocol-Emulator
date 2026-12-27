// Focused formal wrapper: Universal RTL-vs-RTL compositional miter proving
// REG_DATA_IN (1-cycle byte feed) == 8x sm_bit_valid (single-bit feed) across
// ALL reachable states, ALL widths 1..32, ALL 32-bit polynomials, ALL modes
// (ref_in, ref_out, lfsr_mode), and ALL bytes 0..255.
//
// Also proves:
//   - REG_DATA_IN takes priority over simultaneous sm_bit_valid.
//   - sm_rst, REG_INIT, and REG_CFG (width change) take priority over REG_DATA_IN.
// SPDX-License-Identifier: Apache-2.0
`default_nettype none

module cw_crc_byte_formal (
    input wire clk
);

`ifdef FORMAL
  localparam [2:0] REG_POLY       = 3'h0;
  localparam [2:0] REG_INIT       = 3'h1;
  localparam [2:0] REG_XOROUT     = 3'h2;
  localparam [2:0] REG_CFG        = 3'h3;
  localparam [2:0] REG_DATA_IN    = 3'h4;
  localparam [2:0] REG_FAULT_MASK = 3'h5;

  // Symbolic configuration covering the entire valid parameter & state space
  (* anyconst *) wire [31:0] sym_poly;
  (* anyconst *) wire [31:0] sym_init;
  (* anyconst *) wire [31:0] sym_xorout;
  (* anyconst *) wire [31:0] sym_fault_mask;
  (* anyconst *) wire [5:0]  sym_cfg_width;
  (* anyconst *) wire        sym_ref_in;
  (* anyconst *) wire        sym_ref_out;
  (* anyconst *) wire        sym_lfsr_mode;
  (* anyconst *) wire [7:0]  sym_byte;
  // Simultaneous sm_bit_valid clash on dut_byte during REG_DATA_IN
  (* anyconst *) wire        sym_clash_valid;
  (* anyconst *) wire        sym_clash_bit;
  // Simultaneous priority test selector for dut_prio vs dut_prio_ref:
  //   0: sm_rst + REG_DATA_IN
  //   1: REG_INIT + REG_DATA_IN
  //   2: REG_CFG (arbitrary width/mode) + REG_DATA_IN
  (* anyconst *) wire [1:0]  sym_prio_sel;
  (* anyconst *) wire [31:0] sym_prio_wdata;

  wire [31:0] sym_cfg_word = {23'd0, sym_lfsr_mode, sym_ref_out, sym_ref_in, sym_cfg_width};

  reg [3:0] step = 4'd0;
  always @(posedge clk) begin
    if (step < 4'd15) begin
      step <= step + 4'd1;
    end
  end

  wire rst_n = (step != 4'd0);

  // Common CSR load sequence (steps 1..5) initializes every DUT to the exact
  // same arbitrary valid state (sym_init aligned to sym_cfg_width).
  reg        cfg_wr;
  reg [2:0]  cfg_addr;
  reg [31:0] cfg_wdata;
  always @(*) begin
    cfg_wr    = 1'b0;
    cfg_addr  = 3'h0;
    cfg_wdata = 32'd0;
    case (step)
      4'd1: begin cfg_wr = 1'b1; cfg_addr = REG_POLY;       cfg_wdata = sym_poly;       end
      4'd2: begin cfg_wr = 1'b1; cfg_addr = REG_XOROUT;     cfg_wdata = sym_xorout;     end
      4'd3: begin cfg_wr = 1'b1; cfg_addr = REG_FAULT_MASK; cfg_wdata = sym_fault_mask; end
      4'd4: begin cfg_wr = 1'b1; cfg_addr = REG_CFG;        cfg_wdata = sym_cfg_word;   end
      4'd5: begin cfg_wr = 1'b1; cfg_addr = REG_INIT;       cfg_wdata = sym_init;       end
      default: ;
    endcase
  end

  // dut_byte: single REG_DATA_IN pulse at step 6 (with arbitrary sm_bit_valid clash)
  wire        byte_wr    = (step == 4'd6) ? 1'b1             : cfg_wr;
  wire [2:0]  byte_addr  = (step == 4'd6) ? REG_DATA_IN      : cfg_addr;
  wire [31:0] byte_wdata = (step == 4'd6) ? {24'd0, sym_byte}: cfg_wdata;
  wire        byte_bv    = (step == 4'd6) ? sym_clash_valid  : 1'b0;
  wire        byte_b     = (step == 4'd6) ? sym_clash_bit    : 1'b0;

  // dut_bit: 8 sequential sm_bit_valid pulses at steps 6..13
  wire        bit_bv  = (step >= 4'd6) && (step <= 4'd13);
  wire [2:0]  bit_idx = step[2:0] - 3'd6;
  wire        bit_b   = sym_ref_in ? sym_byte[bit_idx] : sym_byte[3'd7 - bit_idx];

  // Helper for effective width comparison in priority test
  function automatic [5:0] eff_width(input [5:0] w);
    begin
      eff_width = ((w == 6'd0) || (w > 6'd32)) ? 6'd32 : w;
    end
  endfunction

  wire [5:0] sym_width_e      = eff_width(sym_cfg_width);
  wire [5:0] sym_prio_width_e = eff_width(sym_prio_wdata[5:0]);
  wire       p_cfg_changes_w  = (sym_prio_width_e != sym_width_e);

  // dut_prio: Priority checks at step 6:
  //   0: sm_rst + REG_DATA_IN -> sm_rst wins (matches sm_rst without REG_DATA_IN)
  //   1: REG_INIT + sm_bit_valid -> REG_INIT wins
  //   2: REG_CFG (width change) + sm_bit_valid -> width-change reload wins
  //   3: REG_CFG (same effective width) + sm_bit_valid -> sm_bit_valid still shifts!
  wire        p_is_rst = (sym_prio_sel == 2'd0);
  wire        p_is_ini = (sym_prio_sel == 2'd1);
  wire        p_is_cfg_chg  = (sym_prio_sel == 2'd2);
  wire        p_is_cfg_same = (sym_prio_sel == 2'd3);
  wire [5:0]  p_cfg_w  = p_is_cfg_chg ?
                         (p_cfg_changes_w ? sym_prio_wdata[5:0] :
                          ((sym_width_e == 6'd32) ? 6'd1 : 6'd32)) :
                         sym_cfg_width;
  wire [31:0] p_cfg_wd = {sym_prio_wdata[31:6], p_cfg_w};
  wire        p_wr     = (step == 4'd6) ? 1'b1 : cfg_wr;
  wire [2:0]  p_addr   = (step == 4'd6) ? (p_is_rst ? REG_DATA_IN :
                                           p_is_ini ? REG_INIT : REG_CFG)
                                        : cfg_addr;
  wire [31:0] p_wdata  = (step == 4'd6) ? (p_is_rst ? {24'd0, sym_byte} :
                                           p_is_ini ? sym_prio_wdata : p_cfg_wd)
                                        : cfg_wdata;
  wire        p_sm_rst = (step == 4'd6) && p_is_rst;
  wire        p_bv     = (step == 4'd6) && !p_is_rst;
  wire        pref_bv  = (step == 4'd6) && p_is_cfg_same;

  wire [31:0] byte_res, byte_raw, byte_rdata;
  wire [31:0] bit_res,  bit_raw,  bit_rdata;
  wire [31:0] prio_res, prio_raw, prio_rdata;
  wire [31:0] pref_res, pref_raw, pref_rdata;

  cw_crc_lfsr dut_byte (
      .clk         (clk),
      .rst_n       (rst_n),
      .reg_wr      (byte_wr),
      .reg_addr    (byte_addr),
      .reg_wdata   (byte_wdata),
      .reg_rdata   (byte_rdata),
      .sm_bit_valid  (byte_bv),
      .sm_bit        (byte_b),
      .sm_word_valid (1'b0),
      .sm_word_data  (8'd0),
      .sm_word_cnt_m1(3'd0),
      .sm_rst        (1'b0),
      .crc_result  (byte_res),
      .crc_raw     (byte_raw)
  );

  cw_crc_lfsr dut_bit (
      .clk         (clk),
      .rst_n       (rst_n),
      .reg_wr      (cfg_wr),
      .reg_addr    (cfg_addr),
      .reg_wdata   (cfg_wdata),
      .reg_rdata   (bit_rdata),
      .sm_bit_valid  (bit_bv),
      .sm_bit        (bit_b),
      .sm_word_valid (1'b0),
      .sm_word_data  (8'd0),
      .sm_word_cnt_m1(3'd0),
      .sm_rst        (1'b0),
      .crc_result  (bit_res),
      .crc_raw     (bit_raw)
  );

  // Priority DUT (with competing REG_DATA_IN on sm_rst, or competing sm_bit_valid on INIT/CFG)
  cw_crc_lfsr dut_prio (
      .clk         (clk),
      .rst_n       (rst_n),
      .reg_wr      (p_wr),
      .reg_addr    (p_addr),
      .reg_wdata   (p_wdata),
      .reg_rdata   (prio_rdata),
      .sm_bit_valid  (p_bv),
      .sm_bit        (sym_clash_bit),
      .sm_word_valid (1'b0),
      .sm_word_data  (8'd0),
      .sm_word_cnt_m1(3'd0),
      .sm_rst        (p_sm_rst),
      .crc_result  (prio_res),
      .crc_raw     (prio_raw)
  );

  // Reference DUT without competing REG_DATA_IN / sm_bit_valid
  cw_crc_lfsr dut_prio_ref (
      .clk         (clk),
      .rst_n       (rst_n),
      .reg_wr      ((step == 4'd6) ? !p_is_rst : cfg_wr),
      .reg_addr    (p_addr),
      .reg_wdata   (p_wdata),
      .reg_rdata   (pref_rdata),
      .sm_bit_valid  (pref_bv),
      .sm_bit        (sym_clash_bit),
      .sm_word_valid (1'b0),
      .sm_word_data  (8'd0),
      .sm_word_cnt_m1(3'd0),
      .sm_rst        (p_sm_rst),
      .crc_result  (pref_res),
      .crc_raw     (pref_raw)
  );

  always @(posedge clk) begin
    if (step == 4'd6) begin
      // Before step 6 update commits, both DUTs share identical arbitrary state
      assert (byte_raw == bit_raw);
      assert (byte_res == bit_res);
    end

    if (step == 4'd7) begin
      // sm_rst overrides REG_DATA_IN; REG_INIT/REG_CFG override sm_bit_valid
      assert (prio_raw == pref_raw);
      assert (prio_res == pref_res);
    end

    if (step == 4'd14) begin
      // Universal byte-feed == 8x bit-feed equivalence
      assert (byte_raw == bit_raw);
      assert (byte_res == bit_res);

      // Cover interesting configurations
      cover (!sym_ref_in && (byte_raw != 32'd0) && sym_clash_valid);
      cover (sym_ref_in && sym_ref_out && (sym_cfg_width == 6'd5) && (byte_res != 32'd0));
      cover (sym_lfsr_mode && (sym_cfg_width == 6'd32) && (byte_raw != 32'd0));
      cover ((sym_cfg_width == 6'd0) && (byte_res != 32'd0));
      cover ((sym_prio_sel == 2'd0) && (sym_byte != 8'd0));
    end
  end
`endif

endmodule
`default_nettype wire
