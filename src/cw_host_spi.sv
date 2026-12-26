// ChronoWire Zero-CDC Oversampled Host SPI Slave (Mode 0, MSB-First)
// All external SPI pins (spi_mosi, spi_sck, spi_cs_n) are 2-FF synchronized
// into the 60 MHz clk domain (max host SCK <= 12 MHz).
//
// Supported v1.0 opcodes (docs/architecture.md Section 4):
//   0x01 WRITE_IMEM : addr[7:0], (hi, lo)...   (auto-inc 16b BE writes)
//   0x02 READ_IMEM  : addr[7:0], dummy...      (auto-inc 16b BE reads, atomic snap)
//   0x03 WRITE_CSR  : csr_addr[7:0], val[7:0]  (auto-inc on extra bytes)
//   0x04 READ_CSR   : csr_addr[7:0], dummy...  (auto-inc on extra bytes)
//   0x05 PUSH_TX    : sm[7:0], data[7:0]...    (streams into SM TX FIFO)
//   0x06 PULL_RX    : sm[7:0], dummy...        (streams from SM RX FIFO; pop only
//                                               commits on bit 0 of each dummy byte
//                                               so CS deassert never over-pops!)
//   0x07 CRC_WRITE  : reg[7:0], b3, b2, b1, b0 (32b BE reg write; single strobe)
//   0x08 CRC_READ   : reg[7:0], 4 dummy bytes  (32b BE atomic snapshot read)
//   0x0F CTRL       : flags[7:0]               (single-cycle ctrl_wr strobe)
//
// SPDX-License-Identifier: Apache-2.0
`default_nettype none

module cw_host_spi #(
  parameter int IMEM_ADDR_W = cw_pkg::IMEM_ADDR_W,
  parameter int INSTR_W     = cw_pkg::INSTR_W
) (
  input  logic                   clk,
  input  logic                   rst_n,

  // External SPI Mode 0 pins (asynchronous to clk; synced internally)
  input  logic                   spi_mosi,
  input  logic                   spi_sck,
  input  logic                   spi_cs_n,
  output logic                   spi_miso,
  output logic                   miso_oe,

  // IMEM host R/W port (1-cycle synchronous SRAM read via imem_rd_req)
  output logic                   imem_wr,
  output logic                   imem_rd_req,
  output logic [IMEM_ADDR_W-1:0] imem_addr,
  output logic [INSTR_W-1:0]     imem_wdata,
  input  logic [INSTR_W-1:0]     imem_rdata,

  // CSR R/W port (combinational rdata)
  output logic                   csr_wr,
  output logic                   csr_rd,
  output logic [7:0]             csr_addr,
  output logic [7:0]             csr_wdata,
  input  logic [7:0]             csr_rdata,

  // TX FIFO push interface
  output logic                   tx_push,
  output logic                   tx_sm,
  output logic [7:0]             tx_wdata,

  // RX FIFO pull interface (FWFT combinational rdata)
  output logic                   rx_pop,
  output logic                   rx_sm,
  input  logic [7:0]             rx_rdata,
  input  logic                   rx_empty,

  // Shared CRC/LFSR 32-bit R/W interface (combinational rdata)
  output logic                   crc_wr,
  output logic [2:0]             crc_addr,
  output logic [31:0]            crc_wdata,
  input  logic [31:0]            crc_rdata,

  // CTRL single-cycle strobe
  output logic                   ctrl_wr,
  output logic [7:0]             ctrl_flags
);

  // -------------------------------------------------------------------------
  // 2-FF Input Synchronizers + Edge Detectors (Zero-CDC)
  // -------------------------------------------------------------------------
  logic [1:0] mosi_sync;
  logic [2:0] sck_sync;
  logic [1:0] cs_n_sync;

  logic mosi_s;
  logic sck_rise;
  logic sck_fall;
  logic cs_n_s;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      mosi_sync <= 2'b00;
      sck_sync  <= 3'b000;
      cs_n_sync <= 2'b11;
    end else begin
      mosi_sync <= {mosi_sync[0], spi_mosi};
      sck_sync  <= {sck_sync[1:0], spi_sck};
      cs_n_sync <= {cs_n_sync[0], spi_cs_n};
    end
  end

  assign mosi_s   = mosi_sync[1];
  assign sck_rise = sck_sync[1] && !sck_sync[2];
  assign sck_fall = !sck_sync[1] && sck_sync[2];
  assign cs_n_s   = cs_n_sync[1];

  // -------------------------------------------------------------------------
  // SPI Protocol State Machine
  // -------------------------------------------------------------------------
  typedef enum logic [2:0] {
    ST_CMD     = 3'd0,
    ST_ARG     = 3'd1,
    ST_PAYLOAD = 3'd2,
    ST_DONE    = 3'd3
  } spi_state_e;

  typedef enum logic [2:0] {
    RD_NONE    = 3'd0,
    RD_IMEM_HI = 3'd1,
    RD_IMEM_LO = 3'd2,
    RD_CSR     = 3'd3,
    RD_RX_FIFO = 3'd4,
    RD_CRC_B3  = 3'd5,
    RD_CRC_B2  = 3'd6,
    RD_CRC_B1  = 3'd7
  } rd_src_e;

  spi_state_e state_q;
  logic [7:0] cmd_q;
  logic [2:0] bit_cnt_q;
  logic [6:0] shift_in_q;
  logic [7:0] shift_out_q;
  logic       miso_q;

  logic [IMEM_ADDR_W-1:0] imem_ptr_q;
  logic [7:0]             csr_ptr_q;
  logic                   sm_sel_q;
  logic [1:0]             sub_idx_q;
  logic [31:0]            word_buf_q;

  logic       prep_rd_q;
  logic       rd_wait_q;
  rd_src_e    rd_src_q;
  logic       crc_b0_sel_q;
  logic       rx_pop_armed_q;

  // Combinational byte sampled on the 8th rising edge of a byte
  logic [7:0] rx_byte_comb;
  assign rx_byte_comb = {shift_in_q, mosi_s};

  // Combinational readback byte selector (also handles fast-SCK simultaneous fall)
  logic [7:0] rd_byte_comb;
  always_comb begin
    if (crc_b0_sel_q) begin
      rd_byte_comb = word_buf_q[7:0];
    end else begin
      unique case (rd_src_q)
        RD_IMEM_HI: rd_byte_comb = imem_rdata[15:8];
        RD_IMEM_LO: rd_byte_comb = word_buf_q[7:0];
        RD_CSR:     rd_byte_comb = csr_rdata;
        RD_RX_FIFO: rd_byte_comb = rx_empty ? 8'h00 : rx_rdata;
        RD_CRC_B3:  rd_byte_comb = crc_rdata[31:24];
        RD_CRC_B2:  rd_byte_comb = word_buf_q[23:16];
        RD_CRC_B1:  rd_byte_comb = word_buf_q[15:8];
        default:    rd_byte_comb = 8'h00;
      endcase
    end
  end

  assign spi_miso = miso_q;
  assign miso_oe  = !cs_n_s;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      state_q        <= ST_CMD;
      cmd_q          <= 8'h00;
      bit_cnt_q      <= 3'd0;
      shift_in_q     <= 7'h00;
      shift_out_q    <= 8'h00;
      miso_q         <= 1'b0;
      imem_ptr_q     <= '0;
      csr_ptr_q      <= 8'h00;
      sm_sel_q       <= 1'b0;
      sub_idx_q      <= 2'd0;
      word_buf_q     <= 32'h0000_0000;
      prep_rd_q      <= 1'b0;
      rd_wait_q      <= 1'b0;
      rd_src_q       <= RD_NONE;
      crc_b0_sel_q   <= 1'b0;
      rx_pop_armed_q <= 1'b0;

      imem_wr        <= 1'b0;
      imem_rd_req    <= 1'b0;
      imem_addr      <= '0;
      imem_wdata     <= '0;
      csr_wr         <= 1'b0;
      csr_rd         <= 1'b0;
      csr_addr       <= 8'h00;
      csr_wdata      <= 8'h00;
      tx_push        <= 1'b0;
      tx_sm          <= 1'b0;
      tx_wdata       <= 8'h00;
      rx_pop         <= 1'b0;
      rx_sm          <= 1'b0;
      crc_wr         <= 1'b0;
      crc_addr       <= 3'd0;
      crc_wdata      <= 32'h0000_0000;
      ctrl_wr        <= 1'b0;
      ctrl_flags     <= 8'h00;
    end else begin
      // Default: clear single-cycle strobes
      imem_wr     <= 1'b0;
      imem_rd_req <= 1'b0;
      csr_wr      <= 1'b0;
      csr_rd  <= 1'b0;
      tx_push <= 1'b0;
      rx_pop  <= 1'b0;
      crc_wr  <= 1'b0;
      ctrl_wr <= 1'b0;

      if (cs_n_s) begin
        // Frame idle / aborted / completed
        state_q        <= ST_CMD;
        bit_cnt_q      <= 3'd0;
        shift_in_q     <= 7'h00;
        shift_out_q    <= 8'h00;
        miso_q         <= 1'b0;
        sub_idx_q      <= 2'd0;
        prep_rd_q      <= 1'b0;
        rd_wait_q      <= 1'b0;
        rd_src_q       <= RD_NONE;
        crc_b0_sel_q   <= 1'b0;
        rx_pop_armed_q <= 1'b0;
      end else begin
        // Wait 1 extra clk cycle for synchronous SRAM A_DOUT after imem_rd_req
        if (rd_wait_q) begin
          rd_wait_q <= 1'b0;
          prep_rd_q <= 1'b1;
        end else if (prep_rd_q) begin
          prep_rd_q <= 1'b0;
          if (!sck_fall) begin
            shift_out_q <= rd_byte_comb;
          end

          if (!crc_b0_sel_q) begin
            unique case (rd_src_q)
              RD_IMEM_HI: word_buf_q[15:0] <= imem_rdata;
              RD_CRC_B3:  word_buf_q       <= crc_rdata;
              RD_CSR:     csr_rd           <= 1'b1;
              RD_RX_FIFO: rx_pop_armed_q   <= !rx_empty;
              default:    ;
            endcase
          end
        end

        // Mode 0 shift-out on falling edge of SCK (bypass if prep_rd_q same clk)
        if (sck_fall) begin
          if (prep_rd_q) begin
            miso_q       <= rd_byte_comb[7];
            shift_out_q  <= {rd_byte_comb[6:0], 1'b0};
            crc_b0_sel_q <= 1'b0;
          end else begin
            miso_q      <= shift_out_q[7];
            shift_out_q <= {shift_out_q[6:0], 1'b0};
          end
        end else if (prep_rd_q) begin
          crc_b0_sel_q <= 1'b0;
        end

        // Mode 0 sample on rising edge of SCK
        if (sck_rise) begin
          // Commit RX FIFO pop only once master actually starts clocking out the byte
          if (bit_cnt_q == 3'd0 && rx_pop_armed_q) begin
            rx_pop         <= 1'b1;
            rx_pop_armed_q <= 1'b0;
          end

          shift_in_q <= rx_byte_comb[6:0];

          if (bit_cnt_q != 3'd7) begin
            bit_cnt_q <= bit_cnt_q + 3'd1;
          end else begin
            bit_cnt_q <= 3'd0;

            unique case (state_q)
              ST_CMD: begin
                cmd_q     <= rx_byte_comb;
                sub_idx_q <= 2'd0;
                unique case (rx_byte_comb)
                  cw_pkg::CMD_WRITE_IMEM,
                  cw_pkg::CMD_READ_IMEM,
                  cw_pkg::CMD_WRITE_CSR,
                  cw_pkg::CMD_READ_CSR,
                  cw_pkg::CMD_PUSH_TX,
                  cw_pkg::CMD_PULL_RX,
                  cw_pkg::CMD_CRC_WRITE,
                  cw_pkg::CMD_CRC_READ,
                  cw_pkg::CMD_CTRL: state_q <= ST_ARG;
                  default:  state_q <= ST_DONE;
                endcase
              end

              ST_ARG: begin
                unique case (cmd_q)
                  cw_pkg::CMD_WRITE_IMEM: begin
                    imem_ptr_q <= rx_byte_comb[IMEM_ADDR_W-1:0];
                    imem_addr  <= rx_byte_comb[IMEM_ADDR_W-1:0];
                    sub_idx_q  <= 2'd0;
                    state_q    <= ST_PAYLOAD;
                  end

                  cw_pkg::CMD_READ_IMEM: begin
                    imem_ptr_q  <= rx_byte_comb[IMEM_ADDR_W-1:0];
                    imem_addr   <= rx_byte_comb[IMEM_ADDR_W-1:0];
                    imem_rd_req <= 1'b1;
                    sub_idx_q   <= 2'd0;
                    rd_src_q    <= RD_IMEM_HI;
                    rd_wait_q   <= 1'b1;
                    prep_rd_q   <= 1'b0;
                    state_q     <= ST_PAYLOAD;
                  end

                  cw_pkg::CMD_WRITE_CSR: begin
                    csr_ptr_q <= rx_byte_comb;
                    csr_addr  <= rx_byte_comb;
                    state_q   <= ST_PAYLOAD;
                  end

                  cw_pkg::CMD_READ_CSR: begin
                    csr_ptr_q <= rx_byte_comb;
                    csr_addr  <= rx_byte_comb;
                    rd_src_q  <= RD_CSR;
                    prep_rd_q <= 1'b1;
                    state_q   <= ST_PAYLOAD;
                  end

                  cw_pkg::CMD_PUSH_TX: begin
                    sm_sel_q <= rx_byte_comb[0];
                    tx_sm    <= rx_byte_comb[0];
                    state_q  <= ST_PAYLOAD;
                  end

                  cw_pkg::CMD_PULL_RX: begin
                    sm_sel_q  <= rx_byte_comb[0];
                    rx_sm     <= rx_byte_comb[0];
                    rd_src_q  <= RD_RX_FIFO;
                    prep_rd_q <= 1'b1;
                    state_q   <= ST_PAYLOAD;
                  end

                  cw_pkg::CMD_CRC_WRITE: begin
                    crc_addr  <= rx_byte_comb[2:0];
                    sub_idx_q <= 2'd0;
                    state_q   <= ST_PAYLOAD;
                  end

                  cw_pkg::CMD_CRC_READ: begin
                    crc_addr  <= rx_byte_comb[2:0];
                    sub_idx_q <= 2'd0;
                    rd_src_q  <= RD_CRC_B3;
                    prep_rd_q <= 1'b1;
                    state_q   <= ST_PAYLOAD;
                  end

                  cw_pkg::CMD_CTRL: begin
                    ctrl_wr    <= 1'b1;
                    ctrl_flags <= rx_byte_comb;
                    state_q    <= ST_DONE;
                  end

                  default: state_q <= ST_DONE;
                endcase
              end

              ST_PAYLOAD: begin
                unique case (cmd_q)
                  cw_pkg::CMD_WRITE_IMEM: begin
                    if (sub_idx_q[0] == 1'b0) begin
                      word_buf_q[15:8] <= rx_byte_comb;
                      sub_idx_q        <= 2'd1;
                    end else begin
                      imem_wr    <= 1'b1;
                      imem_addr  <= imem_ptr_q;
                      imem_wdata <= {word_buf_q[15:8], rx_byte_comb};
                      imem_ptr_q <= imem_ptr_q + {{(IMEM_ADDR_W-1){1'b0}}, 1'b1};
                      sub_idx_q  <= 2'd0;
                    end
                  end

                  cw_pkg::CMD_READ_IMEM: begin
                    if (sub_idx_q[0] == 1'b0) begin
                      // Next byte is lo half (already latched in word_buf_q[7:0]);
                      // advance imem_addr now so next word is ready after lo.
                      imem_ptr_q <= imem_ptr_q + {{(IMEM_ADDR_W-1){1'b0}}, 1'b1};
                      imem_addr  <= imem_ptr_q + {{(IMEM_ADDR_W-1){1'b0}}, 1'b1};
                      rd_src_q   <= RD_IMEM_LO;
                      prep_rd_q  <= 1'b1;
                      sub_idx_q  <= 2'd1;
                    end else begin
                      imem_rd_req <= 1'b1;
                      rd_src_q    <= RD_IMEM_HI;
                      rd_wait_q   <= 1'b1;
                      prep_rd_q   <= 1'b0;
                      sub_idx_q   <= 2'd0;
                    end
                  end

                  cw_pkg::CMD_WRITE_CSR: begin
                    csr_wr    <= 1'b1;
                    csr_addr  <= csr_ptr_q;
                    csr_wdata <= rx_byte_comb;
                    csr_ptr_q <= csr_ptr_q + 8'd1;
                  end

                  cw_pkg::CMD_READ_CSR: begin
                    csr_addr  <= csr_ptr_q + 8'd1;
                    csr_ptr_q <= csr_ptr_q + 8'd1;
                    rd_src_q  <= RD_CSR;
                    prep_rd_q <= 1'b1;
                  end

                  cw_pkg::CMD_PUSH_TX: begin
                    tx_push  <= 1'b1;
                    tx_sm    <= sm_sel_q;
                    tx_wdata <= rx_byte_comb;
                  end

                  cw_pkg::CMD_PULL_RX: begin
                    rx_sm     <= sm_sel_q;
                    rd_src_q  <= RD_RX_FIFO;
                    prep_rd_q <= 1'b1;
                  end

                  cw_pkg::CMD_CRC_WRITE: begin
                    unique case (sub_idx_q)
                      2'd0: begin
                        word_buf_q[31:24] <= rx_byte_comb;
                        sub_idx_q         <= 2'd1;
                      end
                      2'd1: begin
                        word_buf_q[23:16] <= rx_byte_comb;
                        sub_idx_q         <= 2'd2;
                      end
                      2'd2: begin
                        word_buf_q[15:8] <= rx_byte_comb;
                        sub_idx_q        <= 2'd3;
                      end
                      2'd3: begin
                        crc_wr    <= 1'b1;
                        crc_wdata <= {word_buf_q[31:8], rx_byte_comb};
                        sub_idx_q <= 2'd0;
                      end
                    endcase
                  end

                  cw_pkg::CMD_CRC_READ: begin
                    unique case (sub_idx_q)
                      2'd0: begin
                        rd_src_q     <= RD_CRC_B2;
                        crc_b0_sel_q <= 1'b0;
                        prep_rd_q    <= 1'b1;
                        sub_idx_q    <= 2'd1;
                      end
                      2'd1: begin
                        rd_src_q     <= RD_CRC_B1;
                        crc_b0_sel_q <= 1'b0;
                        prep_rd_q    <= 1'b1;
                        sub_idx_q    <= 2'd2;
                      end
                      2'd2: begin
                        crc_b0_sel_q <= 1'b1;
                        prep_rd_q    <= 1'b1;
                        sub_idx_q    <= 2'd3;
                      end
                      2'd3: begin
                        rd_src_q     <= RD_NONE;
                        crc_b0_sel_q <= 1'b0;
                        state_q      <= ST_DONE;
                      end
                    endcase
                  end

                  default: state_q <= ST_DONE;
                endcase
              end

              default: state_q <= ST_DONE;
            endcase
          end
        end
      end
    end
  end

endmodule
`default_nettype wire
