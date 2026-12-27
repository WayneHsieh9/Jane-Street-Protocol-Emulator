// Focused formal wrapper: Verified USB 2.0 CRC-5 token vectors driven directly
// through cw_crc_lfsr (width=5, poly=0x05, init=0x1F, xorout=0x1F, ref=1):
//   11'h000 -> 5'h02
//   11'h710 -> 5'h05  (checked via 11x bit feed AND 1x byte + 3x bit feed)
//   11'h100 -> 5'h07
//   11'h7FF -> 5'h08
// SPDX-License-Identifier: Apache-2.0
`default_nettype none

module cw_crc_usb5_formal (
    input wire clk
);

`ifdef FORMAL
  localparam [2:0] REG_POLY      = 3'h0;
  localparam [2:0] REG_INIT      = 3'h1;
  localparam [2:0] REG_XOROUT    = 3'h2;
  localparam [2:0] REG_CFG       = 3'h3;
  localparam [2:0] REG_DATA_IN   = 3'h4;
  localparam [2:0] REG_RESULT    = 3'h6;
  localparam [2:0] REG_RAW_STATE = 3'h7;

  // cfg = width(5) | ref_in(bit 6) | ref_out(bit 7) | lfsr_mode=0(bit 8)
  localparam [31:0] USB5_CFG = {23'd0, 1'b0, 1'b1, 1'b1, 6'd5};

  localparam [10:0] VEC0 = 11'h000; localparam [31:0] EXP0 = 32'h02;
  localparam [10:0] VEC1 = 11'h710; localparam [31:0] EXP1 = 32'h05;
  localparam [10:0] VEC2 = 11'h100; localparam [31:0] EXP2 = 32'h07;
  localparam [10:0] VEC3 = 11'h7FF; localparam [31:0] EXP3 = 32'h08;

  reg [4:0] step = 5'd0;
  always @(posedge clk) begin
    if (step < 5'd20) begin
      step <= step + 5'd1;
    end
  end

  wire rst_n = (step != 5'd0);

  // Shared USB CRC-5 CSR setup at steps 1..4
  reg        cfg_wr;
  reg [2:0]  cfg_addr;
  reg [31:0] cfg_wdata;
  always @(*) begin
    cfg_wr    = 1'b0;
    cfg_addr  = REG_RESULT;
    cfg_wdata = 32'd0;
    case (step)
      5'd1: begin cfg_wr = 1'b1; cfg_addr = REG_POLY;   cfg_wdata = 32'h05;   end
      5'd2: begin cfg_wr = 1'b1; cfg_addr = REG_XOROUT; cfg_wdata = 32'h1F;   end
      5'd3: begin cfg_wr = 1'b1; cfg_addr = REG_CFG;    cfg_wdata = USB5_CFG; end
      5'd4: begin cfg_wr = 1'b1; cfg_addr = REG_INIT;   cfg_wdata = 32'h1F;   end
      // Read back raw state at step 17 for cross-check
      5'd17: begin cfg_wr = 1'b0; cfg_addr = REG_RAW_STATE; end
      default: ;
    endcase
  end

  // Bit-feed phase: 11 bits LSB-first at steps 5..15
  wire       bv_bit  = (step >= 5'd5) && (step <= 5'd15);
  wire [3:0] bit_idx = step[3:0] - 4'd5;

  // Mixed byte+bit phase for VEC1 (11'h710): byte 8'h10 at step 5, then bits [8..10] at steps 6..8
  wire        mix_wr    = (step == 5'd5) ? 1'b1 : cfg_wr;
  wire [2:0]  mix_addr  = (step == 5'd5) ? REG_DATA_IN : cfg_addr;
  wire [31:0] mix_wdata = (step == 5'd5) ? {24'd0, VEC1[7:0]} : cfg_wdata;
  wire        mix_bv    = (step >= 5'd6) && (step <= 5'd8);
  wire        mix_bit   = VEC1[step[3:0] + 4'd2]; // step 6->bit 8, 7->bit 9, 8->bit 10

  wire [31:0] res0, raw0, rd0;
  wire [31:0] res1, raw1, rd1;
  wire [31:0] res2, raw2, rd2;
  wire [31:0] res3, raw3, rd3;
  wire [31:0] resm, rawm, rdm;

  cw_crc_lfsr dut_v0 (
      .clk(clk), .rst_n(rst_n), .reg_wr(cfg_wr), .reg_addr(cfg_addr), .reg_wdata(cfg_wdata),
      .reg_rdata(rd0), .sm_bit_valid(bv_bit), .sm_bit(VEC0[bit_idx]), .sm_word_valid(1'b0), .sm_word_data(8'd0), .sm_word_cnt_m1(3'd0), .sm_rst(1'b0),
      .crc_result(res0), .crc_raw(raw0)
  );
  cw_crc_lfsr dut_v1 (
      .clk(clk), .rst_n(rst_n), .reg_wr(cfg_wr), .reg_addr(cfg_addr), .reg_wdata(cfg_wdata),
      .reg_rdata(rd1), .sm_bit_valid(bv_bit), .sm_bit(VEC1[bit_idx]), .sm_word_valid(1'b0), .sm_word_data(8'd0), .sm_word_cnt_m1(3'd0), .sm_rst(1'b0),
      .crc_result(res1), .crc_raw(raw1)
  );
  cw_crc_lfsr dut_v2 (
      .clk(clk), .rst_n(rst_n), .reg_wr(cfg_wr), .reg_addr(cfg_addr), .reg_wdata(cfg_wdata),
      .reg_rdata(rd2), .sm_bit_valid(bv_bit), .sm_bit(VEC2[bit_idx]), .sm_word_valid(1'b0), .sm_word_data(8'd0), .sm_word_cnt_m1(3'd0), .sm_rst(1'b0),
      .crc_result(res2), .crc_raw(raw2)
  );
  cw_crc_lfsr dut_v3 (
      .clk(clk), .rst_n(rst_n), .reg_wr(cfg_wr), .reg_addr(cfg_addr), .reg_wdata(cfg_wdata),
      .reg_rdata(rd3), .sm_bit_valid(bv_bit), .sm_bit(VEC3[bit_idx]), .sm_word_valid(1'b0), .sm_word_data(8'd0), .sm_word_cnt_m1(3'd0), .sm_rst(1'b0),
      .crc_result(res3), .crc_raw(raw3)
  );
  cw_crc_lfsr dut_mix (
      .clk(clk), .rst_n(rst_n), .reg_wr(mix_wr), .reg_addr(mix_addr), .reg_wdata(mix_wdata),
      .reg_rdata(rdm), .sm_bit_valid(mix_bv), .sm_bit(mix_bit), .sm_word_valid(1'b0), .sm_word_data(8'd0), .sm_word_cnt_m1(3'd0), .sm_rst(1'b0),
      .crc_result(resm), .crc_raw(rawm)
  );

  always @(posedge clk) begin
    if (step == 5'd16) begin
      // REG_RESULT readback matches all 4 USB 2.0 CRC-5 vectors
      assert (res0 == EXP0 && rd0 == EXP0);
      assert (res1 == EXP1 && rd1 == EXP1);
      assert (res2 == EXP2 && rd2 == EXP2);
      assert (res3 == EXP3 && rd3 == EXP3);
      // Mixed REG_DATA_IN byte + 3x sm_bit_valid matches 11x sm_bit_valid for 11'h710
      assert (resm == EXP1 && rdm == EXP1);
      assert (rawm == raw1);
    end

    if (step == 5'd17) begin
      assert (rd0 == raw0);
      assert (rd1 == raw1);
      assert (rd2 == raw2);
      assert (rd3 == raw3);
      assert (rdm == raw1);
      cover (res0 == EXP0 && res1 == EXP1 && res2 == EXP2 && res3 == EXP3 && resm == EXP1);
    end
  end
`endif

endmodule
`default_nettype wire
