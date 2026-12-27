// Focused formal wrapper: Unbounded k-induction (mode prove) of black-box
// 1-step & combinational invariants of cw_crc_lfsr across all reachable AND
// unreachable states (no shadow model required).
// SPDX-License-Identifier: Apache-2.0
`default_nettype none

module cw_crc_induct_formal (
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
    // 1. Synchronous/async reset forces outputs to zero
    if (f_past_valid && !$past(rst_n)) begin
      assert (crc_raw == 32'd0);
      assert (crc_result == 32'd0);
      if (reg_addr == REG_CFG) begin
        assert (reg_rdata == 32'd32);
      end
      if ((reg_addr == REG_POLY) || (reg_addr == REG_INIT) ||
          (reg_addr == REG_XOROUT) || (reg_addr == REG_FAULT_MASK) ||
          (reg_addr == REG_DATA_IN) || (reg_addr == REG_RESULT) ||
          (reg_addr == REG_RAW_STATE)) begin
        assert (reg_rdata == 32'd0);
      end
    end

    if (rst_n) begin
      // 2. Combinational readback invariants (hold unconditionally for all t)
      if (reg_addr == REG_DATA_IN) begin
        assert (reg_rdata == 32'd0);
      end
      if (reg_addr == REG_RESULT) begin
        assert (reg_rdata == crc_result);
      end
      if (reg_addr == REG_RAW_STATE) begin
        assert (reg_rdata == crc_raw);
      end
      if (reg_addr == REG_CFG) begin
        assert (reg_rdata[31:9] == 23'd0);
      end

      // 3. Single-cycle non-interference / RO write-ignore invariants
      if (f_past_valid && $past(rst_n) && $past(reg_wr) &&
          !$past(sm_rst) && !$past(sm_bit_valid)) begin
        // RO regs 0x06/0x07 never mutate state or result
        if (($past(reg_addr) == REG_RESULT) || ($past(reg_addr) == REG_RAW_STATE)) begin
          assert (crc_raw == $past(crc_raw));
          assert (crc_result == $past(crc_result));
        end
        // FAULT_MASK, POLY, and XOROUT writes never mutate raw state
        if (($past(reg_addr) == REG_FAULT_MASK) ||
            ($past(reg_addr) == REG_POLY) ||
            ($past(reg_addr) == REG_XOROUT)) begin
          assert (crc_raw == $past(crc_raw));
        end
        // POLY write never mutates finalized result either
        if ($past(reg_addr) == REG_POLY) begin
          assert (crc_result == $past(crc_result));
        end
      end

      // 4. Pure idle cycle holds raw state and finalized result
      if (f_past_valid && $past(rst_n) && !$past(reg_wr) &&
          !$past(sm_rst) && !$past(sm_bit_valid)) begin
        assert (crc_raw == $past(crc_raw));
        assert (crc_result == $past(crc_result));
      end

      // 5. CSR write commit visible immediately on readback next cycle
      if (f_past_valid && $past(rst_n) && $past(reg_wr) && (reg_addr == $past(reg_addr))) begin
        if (($past(reg_addr) == REG_POLY) || ($past(reg_addr) == REG_INIT) ||
            ($past(reg_addr) == REG_XOROUT) || ($past(reg_addr) == REG_FAULT_MASK)) begin
          assert (reg_rdata == $past(reg_wdata));
        end
        if ($past(reg_addr) == REG_CFG) begin
          assert (reg_rdata == {23'd0, $past(reg_wdata[8:0])});
        end
      end

      // 6. Covers for key inductive transitions
      cover (f_past_valid && $past(rst_n) && $past(reg_wr) &&
             ($past(reg_addr) == REG_RESULT) && (crc_raw != 32'd0));
      cover (f_past_valid && $past(rst_n) && $past(reg_wr) &&
             ($past(reg_addr) == REG_FAULT_MASK) && (crc_result != $past(crc_result)));
      cover (f_past_valid && $past(rst_n) && $past(reg_wr) &&
             ($past(reg_addr) == REG_CFG) && (reg_addr == REG_CFG) && (reg_rdata[5:0] == 6'd5));
    end
  end
`endif

endmodule
`default_nettype wire
