// Focused formal wrapper: cw_crc_lfsr CSRs, reset, RO ignore, priority,
// and simultaneous sm_rst + REG_CFG / REG_INIT collisions.
// SPDX-License-Identifier: Apache-2.0
//
// Constrains !(reg_wr && reg_addr == REG_DATA_IN) so the SMT solver avoids
// unrolling 8-bit symbolic GF(2) steps. REG_DATA_IN priority and equivalence
// are verified separately in formal/crc_byte_equiv.sby.
`default_nettype none

module cw_crc_csr_formal (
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

  reg [31:0] sh_poly;
  reg [31:0] sh_init;
  reg [31:0] sh_xorout;
  reg [5:0]  sh_width;
  reg        sh_ref_in;
  reg        sh_ref_out;
  reg        sh_lfsr_mode;
  reg [31:0] sh_fault_mask;
  reg [31:0] sh_state;

  wire [5:0]  width_e    = eff_width(sh_width);
  wire [5:0]  wr_width_e = eff_width(reg_wdata[5:0]);
  wire [31:0] mask_w     = crc_width_mask(width_e);

  reg f_past_valid = 1'b0;
  always @(posedge clk) begin
    f_past_valid <= 1'b1;
  end

  always @(*) begin
    if (!f_past_valid) begin
      assume (!rst_n);
    end
    // Keep 8-bit symbolic byte unroll out of CSR/priority proof
    assume (!(reg_wr && (reg_addr == REG_DATA_IN)));
    // Keep single-bit GF(2) stepping in crc_bit_equiv.sby; allow sm_bit_valid
    // here whenever it is overridden by sm_rst, REG_INIT, or REG_CFG width change.
    assume (!sm_bit_valid || sm_rst ||
            (reg_wr && (reg_addr == REG_INIT)) ||
            (reg_wr && (reg_addr == REG_CFG) && (wr_width_e != width_e)));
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
          default: ; // RO regs 0x06/0x07 ignored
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
      end
    end
  end

  wire [31:0] expected_res = (((sh_ref_out ? ref_bits(sh_state, width_e) : sh_state)
                               ^ sh_xorout ^ sh_fault_mask) & mask_w);

  reg [31:0] expected_rdata;
  always @(*) begin
    case (reg_addr)
      REG_POLY:       expected_rdata = sh_poly;
      REG_INIT:       expected_rdata = sh_init;
      REG_XOROUT:     expected_rdata = sh_xorout;
      REG_CFG:        expected_rdata = {23'd0, sh_lfsr_mode, sh_ref_out, sh_ref_in, sh_width};
      REG_DATA_IN:    expected_rdata = 32'd0;
      REG_FAULT_MASK: expected_rdata = sh_fault_mask;
      REG_RESULT:     expected_rdata = expected_res;
      REG_RAW_STATE:  expected_rdata = sh_state & mask_w;
      default:        expected_rdata = 32'd0;
    endcase
  end

  always @(posedge clk) begin
    if (f_past_valid && !$past(rst_n)) begin
      // 1. Reset defaults
      assert (crc_raw == 32'd0);
      assert (crc_result == 32'd0);
      assert (sh_width == 6'd32);
    end

    if (rst_n) begin
      // 2. Full CSR readback & output equivalence across all 8 addresses
      assert (crc_raw == (sh_state & mask_w));
      assert (crc_result == expected_res);
      assert (reg_rdata == expected_rdata);

      // 3. Upper unused bits above effective width are always zero
      assert ((crc_raw & ~mask_w) == 32'd0);
      assert ((crc_result & ~mask_w) == 32'd0);

      // 4. Simultaneous sm_rst + REG_CFG aligns seed to NEW effective width
      if (f_past_valid && $past(rst_n) && $past(sm_rst) &&
          $past(reg_wr) && ($past(reg_addr) == REG_CFG)) begin
        assert (crc_raw == ($past(sh_init) & crc_width_mask(eff_width($past(reg_wdata[5:0])))));
      end

      // 5. Simultaneous sm_rst + REG_INIT uses NEW reg_wdata masked to width
      if (f_past_valid && $past(rst_n) && $past(sm_rst) &&
          $past(reg_wr) && ($past(reg_addr) == REG_INIT)) begin
        assert (crc_raw == ($past(reg_wdata) & crc_width_mask(eff_width($past(sh_width)))));
      end

      // 6. REG_CFG with same effective width (e.g. 0 <-> 32 or >32 <-> 32) preserves state
      if (f_past_valid && $past(rst_n) && !$past(sm_rst) && !$past(sm_bit_valid) &&
          $past(reg_wr) && ($past(reg_addr) == REG_CFG) &&
          (eff_width($past(reg_wdata[5:0])) == eff_width($past(sh_width)))) begin
        assert (crc_raw == $past(crc_raw));
      end

      // 7. RO register writes (0x06 RESULT, 0x07 RAW_STATE) ignored
      if (f_past_valid && $past(rst_n) && $past(reg_wr) &&
          (($past(reg_addr) == REG_RESULT) || ($past(reg_addr) == REG_RAW_STATE)) &&
          !$past(sm_rst) && !$past(sm_bit_valid)) begin
        assert (crc_raw == $past(crc_raw));
        assert (crc_result == $past(crc_result));
      end

      // 8. Reachability covers for key collision & corner scenarios
      // Original line-196 collision witness: width 32 -> 1 while sm_rst=1 and init=32'h0000_0401
      cover (sm_rst && reg_wr && (reg_addr == REG_CFG) &&
             (width_e == 6'd32) && (wr_width_e == 6'd1) && (sh_init == 32'h0000_0401));
      // Simultaneous sm_rst + REG_INIT overriding previous init_reg
      cover (sm_rst && reg_wr && (reg_addr == REG_INIT) && (reg_wdata != sh_init));
      // Same effective width alias (e.g. raw 0 <-> 32 or >32 <-> 32) preserving non-zero state
      cover (!sm_rst && !sm_bit_valid && reg_wr && (reg_addr == REG_CFG) &&
             (wr_width_e == width_e) && (reg_wdata[5:0] != sh_width) && (crc_raw != 32'd0));
      // Simultaneous sm_rst + sm_bit_valid
      cover (sm_rst && sm_bit_valid);
      // RO write attempts
      cover (reg_wr && (reg_addr == REG_RESULT) && (crc_raw != 32'd0));
      cover (reg_wr && (reg_addr == REG_RAW_STATE) && (crc_raw != 32'd0));
    end
  end
`endif

endmodule
`default_nettype wire
