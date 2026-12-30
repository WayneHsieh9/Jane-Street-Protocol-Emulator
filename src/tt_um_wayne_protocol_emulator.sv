// Top-level Tiny Tapeout module for ChronoWire
// Jane Street Protocol Emulator ASIC Challenge (IHP 130nm CMOS5L, 8x4 tiles)
// SPDX-License-Identifier: Apache-2.0
`default_nettype none

module tt_um_wayne_protocol_emulator (
    input  wire [7:0] ui_in,    // Dedicated inputs
    output wire [7:0] uo_out,   // Dedicated outputs
    input  wire [7:0] uio_in,   // IOs: Input path
    output wire [7:0] uio_out,  // IOs: Output path
    output wire [7:0] uio_oe,   // IOs: Enable path (active high: 0=input, 1=output)
    input  wire       ena,      // always 1 when the design is powered
    input  wire       clk,      // clock (60 MHz RP2350 demo board target)
    input  wire       rst_n     // reset_n - low to reset
);

  /* verilator lint_off VARHIDDEN */
  localparam int NUM_SM      = cw_pkg::NUM_SM;
  localparam int IMEM_ADDR_W = cw_pkg::IMEM_ADDR_W;
  localparam int INSTR_W     = cw_pkg::INSTR_W;
  /* verilator lint_on VARHIDDEN */

  // =========================================================================
  // Host SPI Slave (oversampled in clk domain — zero CDC)
  // =========================================================================
  logic                   host_miso, host_miso_oe;
  logic                   host_imem_wr, host_imem_rd_req;
  logic [IMEM_ADDR_W-1:0] host_imem_addr;
  logic [INSTR_W-1:0]     host_imem_wdata, host_imem_rdata;

  logic                   host_csr_wr, host_csr_rd;
  logic [7:0]             host_csr_addr, host_csr_wdata, host_csr_rdata;

  logic                   host_tx_push, host_tx_sm;
  logic [7:0]             host_tx_wdata;
  logic                   host_rx_pop, host_rx_sm;
  logic [7:0]             host_rx_rdata;
  logic                   host_rx_empty;

  logic                   host_crc_wr;
  logic [2:0]             host_crc_addr;
  logic [31:0]            host_crc_wdata, crc_reg_rdata;

  logic                   host_ctrl_wr;
  logic [7:0]             host_ctrl_flags;

  cw_host_spi #(
    .IMEM_ADDR_W (IMEM_ADDR_W),
    .INSTR_W     (INSTR_W)
  ) u_host_spi (
    .clk        (clk),
    .rst_n      (rst_n),
    .spi_mosi   (ui_in[0]),
    .spi_sck    (ui_in[1]),
    .spi_cs_n   (ui_in[2]),
    .spi_miso   (host_miso),
    .miso_oe    (host_miso_oe),
    .imem_wr     (host_imem_wr),
    .imem_rd_req (host_imem_rd_req),
    .imem_addr   (host_imem_addr),
    .imem_wdata  (host_imem_wdata),
    .imem_rdata  (host_imem_rdata),
    .csr_wr     (host_csr_wr),
    .csr_rd     (host_csr_rd),
    .csr_addr   (host_csr_addr),
    .csr_wdata  (host_csr_wdata),
    .csr_rdata  (host_csr_rdata),
    .tx_push    (host_tx_push),
    .tx_sm      (host_tx_sm),
    .tx_wdata   (host_tx_wdata),
    .rx_pop     (host_rx_pop),
    .rx_sm      (host_rx_sm),
    .rx_rdata   (host_rx_rdata),
    .rx_empty   (host_rx_empty),
    .crc_wr     (host_crc_wr),
    .crc_addr   (host_crc_addr),
    .crc_wdata  (host_crc_wdata),
    .crc_rdata  (crc_reg_rdata),
    .ctrl_wr    (host_ctrl_wr),
    .ctrl_flags (host_ctrl_flags)
  );

  // =========================================================================
  // Shared IMEM (IHP SG13CMOS5L RM_IHPSG13_1P_256x16_c2_bm_bist hard macro:
  // 4x capacity, zero IMEM FFs, 1-cycle synchronous read into Stage 2 Execute)
  // =========================================================================
  logic                   barrel_imem_ren;
  logic [IMEM_ADDR_W-1:0] barrel_imem_addr;
  logic [INSTR_W-1:0]     barrel_imem_rdata;
  logic                   host_imem_req, host_imem_gnt, host_imem_rvalid;
  logic                   sm_imem_gnt, sm_imem_rvalid;
  logic [7:0]             glb_slot_wheel_q; // [3:0] wheel_cfg, [7] auto_skip
  logic [4:0]             edge_cap_ctrl_q;  // [0] en, [1] src_fe, [2] sm_sel, [4:3] mode
  logic [3:0]             edge_cap_pin_q;   // [3:0] pin index 0..15
  logic                   edge_cap_clr;
  logic                   edge_cap_ovf_w1c;
  logic                   edge_cap_pop;
  logic [7:0]             edge_cap_rdata;
  logic [5:0]             edge_cap_count;
  logic                   edge_cap_empty;
  logic                   edge_cap_ovf;
  logic [1:0]             fe_rx_dp_bus;

  assign edge_cap_clr     = host_csr_wr && (host_csr_addr == 8'h0A) && host_csr_wdata[5];
  assign edge_cap_ovf_w1c = host_csr_wr && (host_csr_addr == 8'h0A) && host_csr_wdata[6];
  assign edge_cap_pop     = host_csr_rd && (host_csr_addr == 8'h0C);

  assign host_imem_req = host_imem_wr | host_imem_rd_req;

  cw_imem_sram #(
    .ADDR_W (IMEM_ADDR_W),
    .DATA_W (INSTR_W)
  ) u_imem (
    .clk         (clk),
    .rst_n       (rst_n),
    .host_req    (host_imem_req),
    .host_wr     (host_imem_wr),
    .host_addr   (host_imem_addr),
    .host_wdata  (host_imem_wdata),
    .host_gnt    (host_imem_gnt),
    .host_rvalid (host_imem_rvalid),
    .host_rdata  (host_imem_rdata),
    .sm_req      (barrel_imem_ren),
    .sm_addr     (barrel_imem_addr),
    .sm_gnt      (sm_imem_gnt),
    .sm_rvalid   (sm_imem_rvalid),
    .sm_rdata    (barrel_imem_rdata)
  );

  // =========================================================================
  // Global & Per-SM CSRs
  // =========================================================================
  logic [7:0] glb_ctrl_q;     // [1:0] en, [4] loop0->1, [5] loop1->0, [6] uo0_as_proto
  logic [7:0] glb_irq_q;
  logic [7:0] glb_loop_map_q; // [3:0] SM0 loop pin, [7:4] SM1 loop pin

  logic       soft_rst_pulse;
  logic       step_pulse;
  logic       irq_clear_all;

  // Per-SM config registers (flat arrays)
  logic [15:0] cfg_clkdiv_q       [NUM_SM];
  logic [7:0]  cfg_clkdiv_frac_q  [NUM_SM];
  logic [3:0]  cfg_in_base_q      [NUM_SM];
  logic [3:0]  cfg_out_base_q     [NUM_SM];
  logic [3:0]  cfg_set_base_q     [NUM_SM];
  logic [3:0]  cfg_sideset_base_q [NUM_SM];
  logic [2:0]  cfg_out_cnt_m1_q   [NUM_SM];
  logic [2:0]  cfg_set_cnt_m1_q   [NUM_SM];
  logic [1:0]  cfg_sideset_cnt_q  [NUM_SM];
  logic [3:0]  cfg_jmp_pin_q      [NUM_SM];
  logic        cfg_od_en_q        [NUM_SM];
  logic [7:0]  cfg_wrap_top_q     [NUM_SM];
  logic [7:0]  cfg_wrap_bot_q     [NUM_SM];
  logic [7:0]  cfg_jmp_base_q     [NUM_SM];
  logic        cfg_in_right_q     [NUM_SM];
  logic        cfg_out_right_q    [NUM_SM];
  logic        cfg_autopush_q     [NUM_SM];
  logic        cfg_autopull_q     [NUM_SM];
  logic [3:0]  cfg_push_thresh_q  [NUM_SM];
  logic [1:0]  cfg_codec_mode_q   [NUM_SM];
  logic        cfg_diff_en_q      [NUM_SM];
  logic        cfg_inv_tx_q       [NUM_SM];
  logic        cfg_inv_rx_q       [NUM_SM];
  logic        cfg_fe_tx_en_q     [NUM_SM];
  logic        cfg_fe_rx_en_q     [NUM_SM];
  logic        cfg_dpll_en_q      [NUM_SM];
  logic [2:0]  cfg_stuff_n_q      [NUM_SM];
  logic        cfg_stuff_pol_q    [NUM_SM];
  logic        cfg_stuff_both_q   [NUM_SM];
  logic [2:0]  cfg_dpll_gain_q    [NUM_SM];
  logic [15:0] cfg_fe_period_q    [NUM_SM];
  logic [3:0]  cfg_fe_out_pin_q   [NUM_SM];
  logic [3:0]  cfg_fe_in_pin_q    [NUM_SM];
  logic [3:0]  cfg_status_sel_q   [NUM_SM];

  // Control pulses from CTRL opcode or GLB_CTRL write (registered to break
  // u_host_spi -> u_sm_barrel / FIFO / FE / pin-matrix critical paths)
  wire soft_rst_d      = (host_ctrl_wr && host_ctrl_flags[3]) ||
                         (host_csr_wr && (host_csr_addr == 8'h00) && host_csr_wdata[3]);
  wire step_pulse_d    = (host_ctrl_wr && host_ctrl_flags[2]) ||
                         (host_csr_wr && (host_csr_addr == 8'h00) && host_csr_wdata[2]);
  wire irq_clear_all_d = (host_ctrl_wr && host_ctrl_flags[4]);

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      soft_rst_pulse <= 1'b0;
      step_pulse     <= 1'b0;
      irq_clear_all  <= 1'b0;
    end else begin
      soft_rst_pulse <= soft_rst_d;
      step_pulse     <= step_pulse_d;
      irq_clear_all  <= irq_clear_all_d;
    end
  end

  // Synchronize external emul_en input and pre-register per-SM run enables
  logic [1:0] emul_en_sync_q;
  logic [1:0] sm_en_q;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      emul_en_sync_q <= 2'b00;
      sm_en_q        <= 2'b00;
    end else begin
      emul_en_sync_q <= {emul_en_sync_q[0], ui_in[4]};
      sm_en_q        <= {glb_ctrl_q[1] & emul_en_sync_q[1],
                         glb_ctrl_q[0] & emul_en_sync_q[1]};
    end
  end

  // Signals from SMs, FIFOs, and front-end slices
  logic [IMEM_ADDR_W-1:0] sm_pc_out      [NUM_SM];
  logic                   sm_running     [NUM_SM];
  logic                   sm_stalled     [NUM_SM];
  logic                   sm_jmp_base_we [NUM_SM];
  logic [4:0]             sm_jmp_base_wd [NUM_SM];
  logic [7:0]             sm_irq_set     [NUM_SM];
  logic [7:0]             sm_irq_clr     [NUM_SM];

  logic [7:0]             tx_rdata       [NUM_SM];
  logic                   tx_empty       [NUM_SM];
  logic                   tx_full        [NUM_SM];
  logic [4:0]             tx_count       [NUM_SM];
  logic                   sm_tx_pop      [NUM_SM];

  logic [7:0]             rx_rdata       [NUM_SM];
  logic                   rx_empty       [NUM_SM];
  logic                   rx_full        [NUM_SM];
  logic [4:0]             rx_count       [NUM_SM];
  logic                   sm_rx_push     [NUM_SM];
  logic [7:0]             sm_rx_wdata    [NUM_SM];

  logic [7:0]             fe_events      [NUM_SM];
  logic [7:0]             fe_rx_byte     [NUM_SM];
  logic                   fe_rx_bit_v    [NUM_SM];
  logic                   fe_rx_bit      [NUM_SM];
  logic                   fe_rx_byte_v   [NUM_SM];
  logic                   fe_se0_det     [NUM_SM];
  logic                   fe_rx_eop      [NUM_SM];
  logic                   fe_edge_det    [NUM_SM];
  logic                   fe_stuff_err   [NUM_SM];
  logic                   fe_dpll_lock   [NUM_SM];
  logic                   fe_dpll_unlock [NUM_SM];
  logic                   fe_arb_lost    [NUM_SM];
  logic                   fe_tx_ready    [NUM_SM];
  logic                   fe_out_val     [NUM_SM];
  logic                   fe_out_dp      [NUM_SM];
  logic                   fe_out_dm      [NUM_SM];
  logic                   fe_out_oe_n    [NUM_SM];

  logic                   sm_fe_tx_valid [NUM_SM];
  logic [7:0]             sm_fe_tx_data  [NUM_SM];
  logic [2:0]             sm_fe_tx_cnt_m1[NUM_SM];
  logic                   sm_fe_tx_bit_we[NUM_SM];
  logic                   sm_fe_tx_bit_v [NUM_SM];
  logic                   sm_fe_flush    [NUM_SM];
  logic                   sm_fe_eop      [NUM_SM];
  logic                   sm_fe_clr_err  [NUM_SM];

  logic                   sm_crc_wr      [NUM_SM];
  logic [7:0]             sm_crc_wdata   [NUM_SM];
  logic [2:0]             sm_crc_cnt_m1  [NUM_SM];
  logic                   sm_crc_rst     [NUM_SM];
  logic                   sm_crc_sel_we, sm_crc_sel_hi;
  logic [1:0]             crc_hi_sel_q;
  logic [1:0]             glb_crc_cfg_q; // [0] crc_dual_mode, [1] host_crc_bank
  logic                   barrel_active_sm;
  logic [31:0]            crc0_reg_rdata, crc1_reg_rdata;
  logic [31:0]            crc0_result, crc0_raw, crc1_result, crc1_raw;

  logic [15:0]            sm_pin_out_val [NUM_SM];
  logic [15:0]            sm_pin_out_we  [NUM_SM];
  logic [15:0]            sm_pin_dir_val [NUM_SM];
  logic [15:0]            sm_pin_dir_we  [NUM_SM];
  logic                   sm_pin_od_en   [NUM_SM];

  // Shared RX read mux for host SPI
  assign host_rx_rdata = host_rx_sm ? rx_rdata[1] : rx_rdata[0];
  assign host_rx_empty = host_rx_sm ? rx_empty[1] : rx_empty[0];

  // =========================================================================
  // CSR Write / IRQ Update
  // =========================================================================
  integer si;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      glb_ctrl_q       <= 8'h00;
      glb_irq_q        <= 8'h00;
      glb_loop_map_q   <= 8'h00;
      glb_slot_wheel_q <= 8'h8A; // auto_skip=1, wheel=[SM0, SM1, SM0, SM1]
      edge_cap_ctrl_q  <= 5'h00;
      edge_cap_pin_q   <= 4'h0;
      glb_crc_cfg_q    <= 2'b00;
      crc_hi_sel_q     <= 2'b00;
      for (si = 0; si < NUM_SM; si = si + 1) begin
        cfg_clkdiv_q[si]       <= 16'd0;
        cfg_clkdiv_frac_q[si]  <= 8'd0;
        cfg_in_base_q[si]      <= 4'd0;
        cfg_out_base_q[si]     <= 4'd0;
        cfg_set_base_q[si]     <= 4'd0;
        cfg_sideset_base_q[si] <= 4'd0;
        cfg_out_cnt_m1_q[si]   <= 3'd0;
        cfg_set_cnt_m1_q[si]   <= 3'd0;
        cfg_sideset_cnt_q[si]  <= 2'd0;
        cfg_jmp_pin_q[si]      <= 4'd0;
        cfg_od_en_q[si]        <= 1'b0;
        cfg_wrap_top_q[si]     <= 8'd31;
        cfg_wrap_bot_q[si]     <= 8'd0;
        cfg_jmp_base_q[si]     <= 8'd0;
        cfg_in_right_q[si]     <= 1'b0;
        cfg_out_right_q[si]    <= 1'b0;
        cfg_autopush_q[si]     <= 1'b0;
        cfg_autopull_q[si]     <= 1'b0;
        cfg_push_thresh_q[si]  <= 4'd8;
        cfg_codec_mode_q[si]   <= cw_pkg::CODEC_RAW;
        cfg_diff_en_q[si]      <= 1'b0;
        cfg_inv_tx_q[si]       <= 1'b0;
        cfg_inv_rx_q[si]       <= 1'b0;
        cfg_fe_tx_en_q[si]     <= 1'b0;
        cfg_fe_rx_en_q[si]     <= 1'b0;
        cfg_dpll_en_q[si]      <= 1'b0;
        cfg_stuff_n_q[si]      <= 3'd0;
        cfg_stuff_pol_q[si]    <= 1'b1;
        cfg_stuff_both_q[si]   <= 1'b0;
        cfg_dpll_gain_q[si]    <= 3'd2;
        cfg_fe_period_q[si]    <= 16'h0280; // 40.0 cyc/bit default
        cfg_fe_out_pin_q[si]   <= 4'd0;
        cfg_fe_in_pin_q[si]    <= 4'd0;
        cfg_status_sel_q[si]   <= 4'd0;
      end
    end else begin
      // Inter-SM IRQ matrix (RW1C from host, set/clr from SMs)
      glb_irq_q <= (irq_clear_all ? 8'h00 : (glb_irq_q & ~(sm_irq_clr[0] | sm_irq_clr[1])))
                   | sm_irq_set[0] | sm_irq_set[1];

      if (host_ctrl_wr) begin
        // CTRL[1:0] updates SM run mask (keep loopback & uo0_as_proto intact)
        glb_ctrl_q[1:0] <= host_ctrl_flags[1:0];
      end

      // CRC upper/lower 16-bit window selector (per-SM in dual mode; shared [0] in legacy mode)
      if (soft_rst_pulse) begin
        crc_hi_sel_q <= 2'b00;
      end else if (!glb_crc_cfg_q[0]) begin
        if (sm_crc_rst[0] || sm_crc_rst[1]) begin
          crc_hi_sel_q[0] <= 1'b0;
        end else if (sm_crc_sel_we) begin
          crc_hi_sel_q[0] <= sm_crc_sel_hi;
        end
      end else begin
        if (sm_crc_rst[0]) begin
          crc_hi_sel_q[0] <= 1'b0;
        end else if (sm_crc_sel_we && !barrel_active_sm) begin
          crc_hi_sel_q[0] <= sm_crc_sel_hi;
        end
        if (sm_crc_rst[1]) begin
          crc_hi_sel_q[1] <= 1'b0;
        end else if (sm_crc_sel_we && barrel_active_sm) begin
          crc_hi_sel_q[1] <= sm_crc_sel_hi;
        end
      end

      // SM SET JMP_BASE_LO writeback
      for (si = 0; si < NUM_SM; si = si + 1) begin
        if (sm_jmp_base_we[si]) begin
          cfg_jmp_base_q[si][4:0] <= sm_jmp_base_wd[si];
        end
      end

      if (host_csr_wr) begin
        case (host_csr_addr)
          8'h00: glb_ctrl_q     <= host_csr_wdata & 8'h73; // mask self-clearing [3:2]
          8'h03: glb_irq_q      <= (glb_irq_q & ~(host_csr_wdata | sm_irq_clr[0] | sm_irq_clr[1]))
                                     | sm_irq_set[0] | sm_irq_set[1];
          8'h04: glb_loop_map_q   <= host_csr_wdata;
          8'h09: glb_slot_wheel_q <= host_csr_wdata;
          8'h0A: edge_cap_ctrl_q  <= host_csr_wdata[4:0];
          8'h0B: edge_cap_pin_q   <= host_csr_wdata[3:0];
          8'h13: glb_crc_cfg_q    <= host_csr_wdata[1:0];
          8'h30: cfg_clkdiv_frac_q[0] <= host_csr_wdata;
          8'h50: cfg_clkdiv_frac_q[1] <= host_csr_wdata;
          default: begin
            if ((host_csr_addr[7:4] == 4'h2) || (host_csr_addr[7:4] == 4'h4)) begin
              logic idx;
              idx = host_csr_addr[6]; // 0x2x -> 0, 0x4x -> 1
              case (host_csr_addr[3:0])
                4'h0: cfg_clkdiv_q[idx][7:0]   <= host_csr_wdata;
                4'h1: cfg_clkdiv_q[idx][15:8]  <= host_csr_wdata;
                4'h2: begin
                  cfg_in_base_q[idx]  <= host_csr_wdata[3:0];
                  cfg_out_base_q[idx] <= host_csr_wdata[7:4];
                end
                4'h3: begin
                  cfg_set_base_q[idx]     <= host_csr_wdata[3:0];
                  cfg_sideset_base_q[idx] <= host_csr_wdata[7:4];
                end
                4'h4: begin
                  cfg_out_cnt_m1_q[idx]  <= host_csr_wdata[2:0];
                  cfg_set_cnt_m1_q[idx]  <= host_csr_wdata[5:3];
                  cfg_sideset_cnt_q[idx] <= host_csr_wdata[7:6];
                end
                4'h5: begin
                  cfg_jmp_pin_q[idx] <= host_csr_wdata[3:0];
                  cfg_od_en_q[idx]   <= host_csr_wdata[4];
                end
                4'h6: cfg_wrap_top_q[idx] <= host_csr_wdata;
                4'h7: cfg_wrap_bot_q[idx] <= host_csr_wdata;
                4'h8: cfg_jmp_base_q[idx] <= host_csr_wdata;
                4'h9: begin
                  cfg_in_right_q[idx]    <= host_csr_wdata[0];
                  cfg_out_right_q[idx]   <= host_csr_wdata[1];
                  cfg_autopush_q[idx]    <= host_csr_wdata[2];
                  cfg_autopull_q[idx]    <= host_csr_wdata[3];
                  cfg_push_thresh_q[idx] <= host_csr_wdata[7:4];
                end
                4'hA: begin
                  cfg_codec_mode_q[idx] <= host_csr_wdata[1:0];
                  cfg_diff_en_q[idx]    <= host_csr_wdata[2];
                  cfg_inv_tx_q[idx]     <= host_csr_wdata[3];
                  cfg_inv_rx_q[idx]     <= host_csr_wdata[4];
                  cfg_fe_tx_en_q[idx]   <= host_csr_wdata[5];
                  cfg_fe_rx_en_q[idx]   <= host_csr_wdata[6];
                  cfg_dpll_en_q[idx]    <= host_csr_wdata[7];
                end
                4'hB: begin
                  cfg_stuff_n_q[idx]    <= host_csr_wdata[2:0];
                  cfg_stuff_pol_q[idx]  <= host_csr_wdata[3];
                  cfg_dpll_gain_q[idx]  <= host_csr_wdata[6:4];
                  cfg_stuff_both_q[idx] <= host_csr_wdata[7];
                end
                4'hC: cfg_fe_period_q[idx][7:0]  <= host_csr_wdata;
                4'hD: cfg_fe_period_q[idx][15:8] <= host_csr_wdata;
                4'hE: begin
                  cfg_fe_out_pin_q[idx] <= host_csr_wdata[3:0];
                  cfg_fe_in_pin_q[idx]  <= host_csr_wdata[7:4];
                end
                4'hF: cfg_status_sel_q[idx] <= host_csr_wdata[3:0];
                default: ;
              endcase
            end
          end
        endcase
      end
    end
  end

  // =========================================================================
  // CSR Readback Mux
  // =========================================================================
  always_comb begin
    logic idx;
    idx            = 1'b0;
    host_csr_rdata = 8'h00;
    case (host_csr_addr)
      8'h00: host_csr_rdata = glb_ctrl_q;
      8'h01: host_csr_rdata = {rx_empty[1], rx_empty[0],
                               tx_empty[1], tx_empty[0],
                               tx_full[1],  tx_full[0],
                               sm_running[1], sm_running[0]};
      8'h02: host_csr_rdata = {fe_rx_byte_v[1], fe_rx_byte_v[0],
                               fe_se0_det[1],   fe_se0_det[0],
                               fe_stuff_err[1], fe_stuff_err[0],
                               rx_full[1],      rx_full[0]};
      8'h03: host_csr_rdata = glb_irq_q;
      8'h04: host_csr_rdata = glb_loop_map_q;
      8'h05: host_csr_rdata = sm_pc_out[0];
      8'h06: host_csr_rdata = sm_pc_out[1];
      8'h07: host_csr_rdata = {rx_count[0][4] ? 4'hF : rx_count[0][3:0],
                               tx_count[0][4] ? 4'hF : tx_count[0][3:0]};
      8'h08: host_csr_rdata = {rx_count[1][4] ? 4'hF : rx_count[1][3:0],
                               tx_count[1][4] ? 4'hF : tx_count[1][3:0]};
      8'h09: host_csr_rdata = glb_slot_wheel_q;
      8'h0A: host_csr_rdata = {1'b0, edge_cap_ovf, 1'b0, edge_cap_ctrl_q};
      8'h0B: host_csr_rdata = {4'h0, edge_cap_pin_q};
      8'h0C: host_csr_rdata = edge_cap_rdata;
      8'h0D: host_csr_rdata = {edge_cap_empty, edge_cap_ovf, edge_cap_count};
      8'h0E: host_csr_rdata = {3'd0, tx_count[0]};
      8'h0F: host_csr_rdata = {3'd0, rx_count[0]};
      8'h10: host_csr_rdata = {3'd0, tx_count[1]};
      8'h11: host_csr_rdata = {3'd0, rx_count[1]};
      8'h12: host_csr_rdata = {6'd0, fe_arb_lost[1], fe_arb_lost[0]};
      8'h13: host_csr_rdata = {4'h0, crc_hi_sel_q[1], crc_hi_sel_q[0], glb_crc_cfg_q};
      8'h30: host_csr_rdata = cfg_clkdiv_frac_q[0];
      8'h50: host_csr_rdata = cfg_clkdiv_frac_q[1];
      default: begin
        if ((host_csr_addr[7:4] == 4'h2) || (host_csr_addr[7:4] == 4'h4)) begin
          idx = host_csr_addr[6]; // 0x2x -> 0, 0x4x -> 1
          case (host_csr_addr[3:0])
            4'h0: host_csr_rdata = cfg_clkdiv_q[idx][7:0];
            4'h1: host_csr_rdata = cfg_clkdiv_q[idx][15:8];
            4'h2: host_csr_rdata = {cfg_out_base_q[idx], cfg_in_base_q[idx]};
            4'h3: host_csr_rdata = {cfg_sideset_base_q[idx], cfg_set_base_q[idx]};
            4'h4: host_csr_rdata = {cfg_sideset_cnt_q[idx], cfg_set_cnt_m1_q[idx], cfg_out_cnt_m1_q[idx]};
            4'h5: host_csr_rdata = {3'b000, cfg_od_en_q[idx], cfg_jmp_pin_q[idx]};
            4'h6: host_csr_rdata = cfg_wrap_top_q[idx];
            4'h7: host_csr_rdata = cfg_wrap_bot_q[idx];
            4'h8: host_csr_rdata = cfg_jmp_base_q[idx];
            4'h9: host_csr_rdata = {cfg_push_thresh_q[idx], cfg_autopull_q[idx],
                                    cfg_autopush_q[idx], cfg_out_right_q[idx], cfg_in_right_q[idx]};
            4'hA: host_csr_rdata = {cfg_dpll_en_q[idx], cfg_fe_rx_en_q[idx], cfg_fe_tx_en_q[idx],
                                    cfg_inv_rx_q[idx], cfg_inv_tx_q[idx], cfg_diff_en_q[idx],
                                    cfg_codec_mode_q[idx]};
            4'hB: host_csr_rdata = {cfg_stuff_both_q[idx], cfg_dpll_gain_q[idx], cfg_stuff_pol_q[idx], cfg_stuff_n_q[idx]};
            4'hC: host_csr_rdata = cfg_fe_period_q[idx][7:0];
            4'hD: host_csr_rdata = cfg_fe_period_q[idx][15:8];
            4'hE: host_csr_rdata = {cfg_fe_in_pin_q[idx], cfg_fe_out_pin_q[idx]};
            4'hF: host_csr_rdata = {4'h0, cfg_status_sel_q[idx]};
            default: host_csr_rdata = 8'h00;
          endcase
        end
      end
    endcase
  end

  // =========================================================================
  // Dual GF(2) CRC / LFSR / PRBS Engines (Arch v2 P8)
  //   CSR 0x13[0] = 0: legacy shared mode (SM0 & SM1 -> u_crc0)
  //   CSR 0x13[0] = 1: independent dual mode (SM0 -> u_crc0, SM1 -> u_crc1)
  //   CSR 0x13[1]    : host SPI CRC register bank select (0=u_crc0, 1=u_crc1)
  // =========================================================================
  wire        crc_dual_mode     = glb_crc_cfg_q[0];
  wire        host_crc_bank     = glb_crc_cfg_q[1];
  wire        host_crc0_wr      = host_crc_wr && !host_crc_bank;
  wire        host_crc1_wr      = host_crc_wr &&  host_crc_bank;
  assign      crc_reg_rdata     = host_crc_bank ? crc1_reg_rdata : crc0_reg_rdata;

  wire        sm_crc0_wr_eff    = crc_dual_mode ? sm_crc_wr[0] : (sm_crc_wr[0] | sm_crc_wr[1]);
  wire [7:0]  sm_crc0_wdata_eff = (crc_dual_mode || sm_crc_wr[0]) ? sm_crc_wdata[0] : sm_crc_wdata[1];
  wire [2:0]  sm_crc0_cnt_eff   = (crc_dual_mode || sm_crc_wr[0]) ? sm_crc_cnt_m1[0] : sm_crc_cnt_m1[1];
  wire        sm_crc0_bit_valid = sm_crc0_wr_eff && (sm_crc0_cnt_eff == 3'd0);
  wire        sm_crc0_bit       = sm_crc0_wdata_eff[0];
  wire        sm_crc0_word_v    = sm_crc0_wr_eff && (sm_crc0_cnt_eff != 3'd0);
  wire        sm_crc0_rst_eff   = crc_dual_mode ? sm_crc_rst[0] : (sm_crc_rst[0] | sm_crc_rst[1]);

  wire        sm_crc1_wr_eff    = crc_dual_mode && sm_crc_wr[1];
  wire        sm_crc1_bit_valid = sm_crc1_wr_eff && (sm_crc_cnt_m1[1] == 3'd0);
  wire        sm_crc1_bit       = sm_crc_wdata[1][0];
  wire        sm_crc1_word_v    = sm_crc1_wr_eff && (sm_crc_cnt_m1[1] != 3'd0);
  wire        sm_crc1_rst_eff   = crc_dual_mode && sm_crc_rst[1];

  wire [15:0] crc0_win          = crc_hi_sel_q[0] ? crc0_result[31:16] : crc0_result[15:0];
  wire [15:0] crc1_win          = crc_hi_sel_q[1] ? crc1_result[31:16] : crc1_result[15:0];
  wire [15:0] crc_lo_mux        = (crc_dual_mode && barrel_active_sm) ? crc1_win : crc0_win;

  cw_crc_lfsr u_crc0 (
    .clk            (clk),
    .rst_n          (rst_n),
    .reg_wr         (host_crc0_wr),
    .reg_addr       (host_crc_addr),
    .reg_wdata      (host_crc_wdata),
    .reg_rdata      (crc0_reg_rdata),
    .sm_bit_valid   (sm_crc0_bit_valid),
    .sm_bit         (sm_crc0_bit),
    .sm_word_valid  (sm_crc0_word_v),
    .sm_word_data   (sm_crc0_wdata_eff),
    .sm_word_cnt_m1 (sm_crc0_cnt_eff),
    .sm_rst         (sm_crc0_rst_eff),
    .crc_result     (crc0_result),
    .crc_raw        (crc0_raw)
  );

  cw_crc_lfsr u_crc1 (
    .clk            (clk),
    .rst_n          (rst_n),
    .reg_wr         (host_crc1_wr),
    .reg_addr       (host_crc_addr),
    .reg_wdata      (host_crc_wdata),
    .reg_rdata      (crc1_reg_rdata),
    .sm_bit_valid   (sm_crc1_bit_valid),
    .sm_bit         (sm_crc1_bit),
    .sm_word_valid  (sm_crc1_word_v),
    .sm_word_data   (sm_crc_wdata[1]),
    .sm_word_cnt_m1 (sm_crc_cnt_m1[1]),
    .sm_rst         (sm_crc1_rst_eff),
    .crc_result     (crc1_result),
    .crc_raw        (crc1_raw)
  );

  // =========================================================================
  // Pin & Loopback Matrix (registered outputs; safe Hi-Z on reset)
  // =========================================================================
  logic [15:0] out_bus_q;
  logic [7:0]  uio_oe_q;

  // Input buses per SM (with optional internal loopback driven from post-FE/OD overlay)
  logic [15:0] out_bus_drv;
  logic [7:0]  uio_oe_drv;
  logic [15:0] in_bus_raw;
  logic [15:0] in_bus_sm [NUM_SM];
  logic        loop_bit_0, loop_bit_1;

  assign in_bus_raw = {4'b0000, 1'b0, ui_in[7:5], uio_in[7:0]};
  assign loop_bit_0 = (cfg_od_en_q[0] && (glb_loop_map_q[3:0] < 4'd8) &&
                       !uio_oe_drv[glb_loop_map_q[2:0]])
                      ? 1'b1 : out_bus_drv[glb_loop_map_q[3:0]];
  assign loop_bit_1 = (cfg_od_en_q[1] && (glb_loop_map_q[7:4] < 4'd8) &&
                       !uio_oe_drv[glb_loop_map_q[6:4]])
                      ? 1'b1 : out_bus_drv[glb_loop_map_q[7:4]];

  always_comb begin
    logic [3:0] lp0, lp0_n, lp1, lp1_n;
    lp0   = glb_loop_map_q[3:0];
    lp0_n = lp0 + 4'd1;
    lp1   = glb_loop_map_q[7:4];
    lp1_n = lp1 + 4'd1;
    in_bus_sm[0] = in_bus_raw;
    in_bus_sm[1] = in_bus_raw;
    // GLB_CTRL[4] = loop SM0->SM1, GLB_CTRL[5] = loop SM1->SM0
    if (glb_ctrl_q[4]) begin
      in_bus_sm[1][11] = loop_bit_0;
      if (lp0 < 4'd8) in_bus_sm[1][{1'b0, lp0[2:0]}] = loop_bit_0;
      if (cfg_diff_en_q[0] && (lp0 < 4'd7)) begin
        in_bus_sm[1][{1'b0, lp0_n[2:0]}] = out_bus_drv[lp0_n];
      end
    end
    if (glb_ctrl_q[5]) begin
      in_bus_sm[0][11] = loop_bit_1;
      if (lp1 < 4'd8) in_bus_sm[0][{1'b0, lp1[2:0]}] = loop_bit_1;
      if (cfg_diff_en_q[1] && (lp1 < 4'd7)) begin
        in_bus_sm[0][{1'b0, lp1_n[2:0]}] = out_bus_drv[lp1_n];
      end
    end
  end

  integer pi;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      out_bus_q <= 16'h0000;
      uio_oe_q  <= 8'h00;
    end else if (soft_rst_pulse) begin
      out_bus_q <= 16'h0000;
      uio_oe_q  <= 8'h00;
    end else begin
      // Apply SM0 and SM1 direct pin/dir writes (SM0 wins on exact same-cycle collision)
      for (pi = 0; pi < 8; pi = pi + 1) begin
        if (sm_pin_dir_we[0][pi])      uio_oe_q[pi] <= sm_pin_dir_val[0][pi];
        else if (sm_pin_dir_we[1][pi]) uio_oe_q[pi] <= sm_pin_dir_val[1][pi];

        if (sm_pin_out_we[0][pi]) begin
          if (sm_pin_od_en[0]) begin
            out_bus_q[pi] <= 1'b0;
            uio_oe_q[pi]  <= ~sm_pin_out_val[0][pi];
          end else begin
            out_bus_q[pi] <= sm_pin_out_val[0][pi];
          end
        end else if (sm_pin_out_we[1][pi]) begin
          if (sm_pin_od_en[1]) begin
            out_bus_q[pi] <= 1'b0;
            uio_oe_q[pi]  <= ~sm_pin_out_val[1][pi];
          end else begin
            out_bus_q[pi] <= sm_pin_out_val[1][pi];
          end
        end
      end

      for (pi = 8; pi < 16; pi = pi + 1) begin
        if (sm_pin_out_we[0][pi])      out_bus_q[pi] <= sm_pin_out_val[0][pi];
        else if (sm_pin_out_we[1][pi]) out_bus_q[pi] <= sm_pin_out_val[1][pi];
      end
    end
  end

  // Combinational front-end output overlay when fe_tx_en=1 (for zero-jitter TX)
  always_comb begin
    logic [3:0] p0, p1;
    out_bus_drv = out_bus_q;
    uio_oe_drv  = uio_oe_q;
    p0          = 4'd0;
    p1          = 4'd0;
    for (int f = NUM_SM - 1; f >= 0; f = f - 1) begin
      if (cfg_fe_tx_en_q[f]) begin
        p0 = cfg_fe_out_pin_q[f];
        p1 = cfg_fe_out_pin_q[f] + 4'd1;
        if (cfg_diff_en_q[f]) begin
          out_bus_drv[p0] = fe_out_dp[f];
          if (p0 < 4'd8) uio_oe_drv[p0[2:0]] = ~fe_out_oe_n[f];
          if (p0 < 4'd15) begin
            out_bus_drv[p1] = fe_out_dm[f];
            if (p1 < 4'd8) uio_oe_drv[p1[2:0]] = ~fe_out_oe_n[f];
          end
        end else if (cfg_od_en_q[f] && (p0 < 4'd8)) begin
          out_bus_drv[p0]     = 1'b0;
          uio_oe_drv[p0[2:0]] = fe_out_oe_n[f] ? 1'b0 : ~fe_out_dp[f];
        end else begin
          out_bus_drv[p0] = fe_out_dp[f];
          if (p0 < 4'd8) uio_oe_drv[p0[2:0]] = ~fe_out_oe_n[f];
        end
      end
    end
  end

  // =========================================================================
  // 2x State Machines + FIFOs + Front-End Slices
  // =========================================================================
  logic [7:0] sm_fe_rx_data_arr [NUM_SM];

  genvar g;
  generate
    for (g = 0; g < NUM_SM; g = g + 1) begin : gen_sm
      wire tx_push_g = host_tx_push && (host_tx_sm == g[0]);
      wire rx_pop_g  = host_rx_pop  && (host_rx_sm == g[0]);

      cw_fifo #(
        .DEPTH  (cw_pkg::FIFO_DEPTH),
        .DATA_W (cw_pkg::FIFO_DATA_W),
        .CNT_W  (cw_pkg::FIFO_CNT_W)
      ) u_tx_fifo (
        .clk     (clk),
        .rst_n   (rst_n),
        .clr     (soft_rst_pulse),
        .push    (tx_push_g),
        .wr_data (host_tx_wdata),
        .pop     (sm_tx_pop[g]),
        .rd_data (tx_rdata[g]),
        .full    (tx_full[g]),
        .empty   (tx_empty[g]),
        .count   (tx_count[g])
      );

      cw_fifo #(
        .DEPTH  (cw_pkg::FIFO_DEPTH),
        .DATA_W (cw_pkg::FIFO_DATA_W),
        .CNT_W  (cw_pkg::FIFO_CNT_W)
      ) u_rx_fifo (
        .clk     (clk),
        .rst_n   (rst_n),
        .clr     (soft_rst_pulse),
        .push    (sm_rx_push[g]),
        .wr_data (sm_rx_wdata[g]),
        .pop     (rx_pop_g),
        .rd_data (rx_rdata[g]),
        .full    (rx_full[g]),
        .empty   (rx_empty[g]),
        .count   (rx_count[g])
      );

      wire [3:0] fe_in_p0 = cfg_fe_in_pin_q[g];
      wire [3:0] fe_in_p1 = cfg_fe_in_pin_q[g] + 4'd1;
      assign fe_rx_dp_bus[g] = in_bus_sm[g][fe_in_p0];
      wire       fe_tx_v_in   = sm_fe_tx_valid[g] | sm_fe_tx_bit_we[g];
      wire       fe_tx_b_in   = sm_fe_tx_bit_we[g] ? sm_fe_tx_bit_v[g] : sm_fe_tx_data[g][0];
      wire [6:0] fe_tx_hi_in  = sm_fe_tx_bit_we[g] ? 7'd0 : sm_fe_tx_data[g][7:1];
      wire [2:0] fe_tx_cnt_in = sm_fe_tx_bit_we[g] ? 3'd0 : sm_fe_tx_cnt_m1[g];

      cw_front_end u_fe (
        .clk            (clk),
        .rst_n          (rst_n),
        .codec_mode     (cfg_codec_mode_q[g]),
        .diff_en        (cfg_diff_en_q[g]),
        .inv_tx         (cfg_inv_tx_q[g]),
        .inv_rx         (cfg_inv_rx_q[g]),
        .fe_tx_en       (cfg_fe_tx_en_q[g]),
        .fe_rx_en       (cfg_fe_rx_en_q[g]),
        .dpll_en        (cfg_dpll_en_q[g]),
        .stuff_n        (cfg_stuff_n_q[g]),
        .stuff_pol      (cfg_stuff_pol_q[g]),
        .stuff_both_pol (cfg_stuff_both_q[g]),
        .dpll_gain      (cfg_dpll_gain_q[g]),
        .fe_period_q8_4 (cfg_fe_period_q[g]),
        .clr_err        (sm_fe_clr_err[g] | soft_rst_pulse),
        .tx_valid       (fe_tx_v_in),
        .tx_bit         (fe_tx_b_in),
        .tx_data_hi     (fe_tx_hi_in),
        .tx_cnt_m1      (fe_tx_cnt_in),
        .tx_flush       (sm_fe_flush[g] | soft_rst_pulse),
        .tx_eop         (sm_fe_eop[g]),
        .tx_ready       (fe_tx_ready[g]),
        .fe_out_val     (fe_out_val[g]),
        .fe_out_dp      (fe_out_dp[g]),
        .fe_out_dm      (fe_out_dm[g]),
        .fe_out_oe_n    (fe_out_oe_n[g]),
        .rx_dp_in       (in_bus_sm[g][fe_in_p0]),
        .rx_dm_in       (in_bus_sm[g][fe_in_p1]),
        .rx_bit_valid   (fe_rx_bit_v[g]),
        .rx_bit         (fe_rx_bit[g]),
        .rx_byte_valid  (fe_rx_byte_v[g]),
        .rx_byte        (fe_rx_byte[g]),
        .se0_det        (fe_se0_det[g]),
        .rx_eop         (fe_rx_eop[g]),
        .edge_det       (fe_edge_det[g]),
        .stuff_err      (fe_stuff_err[g]),
        .dpll_lock      (fe_dpll_lock[g]),
        .dpll_unlock    (fe_dpll_unlock[g]),
        .arb_lost       (fe_arb_lost[g])
      );

      assign fe_events[g] = {
        fe_rx_eop[g],
        fe_tx_ready[g],
        fe_dpll_lock[g],
        fe_stuff_err[g],
        fe_edge_det[g],
        fe_se0_det[g],
        fe_rx_byte_v[g],
        fe_rx_bit_v[g]
      };

      wire [7:0] sm_fe_rx_mux = fe_rx_byte[g];
      assign sm_fe_rx_data_arr[g] = sm_fe_rx_mux;
    end
  endgenerate

  cw_sm_barrel #(
    .IMEM_ADDR_W (IMEM_ADDR_W),
    .INSTR_W     (INSTR_W)
  ) u_sm_barrel (
    .clk               (clk),
    .rst_n             (rst_n),
    .soft_rst          (soft_rst_pulse),
    .en                (sm_en_q),
    .step_pulse        (step_pulse),
    .wheel_cfg         (glb_slot_wheel_q[3:0]),
    .auto_skip         (glb_slot_wheel_q[7]),
    .host_imem_busy    (host_imem_req),
    .imem_ren          (barrel_imem_ren),
    .imem_addr         (barrel_imem_addr),
    .imem_rdata        (barrel_imem_rdata),
    .cfg0_clkdiv       (cfg_clkdiv_q[0]),       .cfg1_clkdiv       (cfg_clkdiv_q[1]),
    .cfg0_clkdiv_frac  (cfg_clkdiv_frac_q[0]),  .cfg1_clkdiv_frac  (cfg_clkdiv_frac_q[1]),
    .cfg0_in_base      (cfg_in_base_q[0]),      .cfg1_in_base      (cfg_in_base_q[1]),
    .cfg0_out_base     (cfg_out_base_q[0]),     .cfg1_out_base     (cfg_out_base_q[1]),
    .cfg0_set_base     (cfg_set_base_q[0]),     .cfg1_set_base     (cfg_set_base_q[1]),
    .cfg0_sideset_base (cfg_sideset_base_q[0]), .cfg1_sideset_base (cfg_sideset_base_q[1]),
    .cfg0_out_cnt_m1   (cfg_out_cnt_m1_q[0]),   .cfg1_out_cnt_m1   (cfg_out_cnt_m1_q[1]),
    .cfg0_set_cnt_m1   (cfg_set_cnt_m1_q[0]),   .cfg1_set_cnt_m1   (cfg_set_cnt_m1_q[1]),
    .cfg0_sideset_cnt  (cfg_sideset_cnt_q[0]),  .cfg1_sideset_cnt  (cfg_sideset_cnt_q[1]),
    .cfg0_jmp_pin      (cfg_jmp_pin_q[0]),      .cfg1_jmp_pin      (cfg_jmp_pin_q[1]),
    .cfg0_od_en        (cfg_od_en_q[0]),        .cfg1_od_en        (cfg_od_en_q[1]),
    .cfg0_wrap_top     (cfg_wrap_top_q[0]),     .cfg1_wrap_top     (cfg_wrap_top_q[1]),
    .cfg0_wrap_bot     (cfg_wrap_bot_q[0]),     .cfg1_wrap_bot     (cfg_wrap_bot_q[1]),
    .cfg0_jmp_base     (cfg_jmp_base_q[0]),     .cfg1_jmp_base     (cfg_jmp_base_q[1]),
    .cfg0_in_right     (cfg_in_right_q[0]),     .cfg1_in_right     (cfg_in_right_q[1]),
    .cfg0_out_right    (cfg_out_right_q[0]),    .cfg1_out_right    (cfg_out_right_q[1]),
    .cfg0_autopush     (cfg_autopush_q[0]),     .cfg1_autopush     (cfg_autopush_q[1]),
    .cfg0_autopull     (cfg_autopull_q[0]),     .cfg1_autopull     (cfg_autopull_q[1]),
    .cfg0_push_thresh  (cfg_push_thresh_q[0]),  .cfg1_push_thresh  (cfg_push_thresh_q[1]),
    .cfg0_status_sel   (cfg_status_sel_q[0]),   .cfg1_status_sel   (cfg_status_sel_q[1]),
    .in_bus0           (in_bus_sm[0]),          .in_bus1           (in_bus_sm[1]),
    .pin_out_val0      (sm_pin_out_val[0]),     .pin_out_val1      (sm_pin_out_val[1]),
    .pin_out_we0       (sm_pin_out_we[0]),      .pin_out_we1       (sm_pin_out_we[1]),
    .pin_dir_val0      (sm_pin_dir_val[0]),     .pin_dir_val1      (sm_pin_dir_val[1]),
    .pin_dir_we0       (sm_pin_dir_we[0]),      .pin_dir_we1       (sm_pin_dir_we[1]),
    .pin_od_en0        (sm_pin_od_en[0]),       .pin_od_en1        (sm_pin_od_en[1]),
    .tx_rdata0         (tx_rdata[0]),           .tx_rdata1         (tx_rdata[1]),
    .tx_empty0         (tx_empty[0]),           .tx_empty1         (tx_empty[1]),
    .tx_pop0           (sm_tx_pop[0]),          .tx_pop1           (sm_tx_pop[1]),
    .rx_push0          (sm_rx_push[0]),         .rx_push1          (sm_rx_push[1]),
    .rx_wdata0         (sm_rx_wdata[0]),        .rx_wdata1         (sm_rx_wdata[1]),
    .rx_full0          (rx_full[0]),            .rx_full1          (rx_full[1]),
    .irq_in            (glb_irq_q),
    .irq_set0          (sm_irq_set[0]),         .irq_set1          (sm_irq_set[1]),
    .irq_clr0          (sm_irq_clr[0]),         .irq_clr1          (sm_irq_clr[1]),
    .fe_events0        (fe_events[0]),          .fe_events1        (fe_events[1]),
    .fe_rx_data0       (sm_fe_rx_data_arr[0]),  .fe_rx_data1       (sm_fe_rx_data_arr[1]),
    .fe_rx_bit0        (fe_rx_bit[0]),          .fe_rx_bit1        (fe_rx_bit[1]),
    .fe_dpll_unlock0   (fe_dpll_unlock[0]),     .fe_dpll_unlock1   (fe_dpll_unlock[1]),
    .fe_arb_lost0      (fe_arb_lost[0]),        .fe_arb_lost1      (fe_arb_lost[1]),
    .fe_tx_valid0      (sm_fe_tx_valid[0]),     .fe_tx_valid1      (sm_fe_tx_valid[1]),
    .fe_tx_data0       (sm_fe_tx_data[0]),      .fe_tx_data1       (sm_fe_tx_data[1]),
    .fe_tx_cnt_m10     (sm_fe_tx_cnt_m1[0]),    .fe_tx_cnt_m11     (sm_fe_tx_cnt_m1[1]),
    .fe_tx_bit_we0     (sm_fe_tx_bit_we[0]),    .fe_tx_bit_we1     (sm_fe_tx_bit_we[1]),
    .fe_tx_bit_val0    (sm_fe_tx_bit_v[0]),     .fe_tx_bit_val1    (sm_fe_tx_bit_v[1]),
    .fe_flush0         (sm_fe_flush[0]),        .fe_flush1         (sm_fe_flush[1]),
    .fe_eop0           (sm_fe_eop[0]),          .fe_eop1           (sm_fe_eop[1]),
    .fe_clr_err0       (sm_fe_clr_err[0]),      .fe_clr_err1       (sm_fe_clr_err[1]),
    .crc_lo            (crc_lo_mux),
    .crc_wr0           (sm_crc_wr[0]),          .crc_wr1           (sm_crc_wr[1]),
    .crc_wdata0        (sm_crc_wdata[0]),       .crc_wdata1        (sm_crc_wdata[1]),
    .crc_cnt_m10       (sm_crc_cnt_m1[0]),      .crc_cnt_m11       (sm_crc_cnt_m1[1]),
    .crc_rst0          (sm_crc_rst[0]),         .crc_rst1          (sm_crc_rst[1]),
    .crc_sel_we        (sm_crc_sel_we),         .crc_sel_hi        (sm_crc_sel_hi),
    .jmp_base_we0      (sm_jmp_base_we[0]),     .jmp_base_we1      (sm_jmp_base_we[1]),
    .jmp_base_wd0      (sm_jmp_base_wd[0]),     .jmp_base_wd1      (sm_jmp_base_wd[1]),
    .pc_out0           (sm_pc_out[0]),          .pc_out1           (sm_pc_out[1]),
    .running_out0      (sm_running[0]),         .running_out1      (sm_running[1]),
    .stalled_out0      (sm_stalled[0]),         .stalled_out1      (sm_stalled[1]),
    .active_sm_out     (barrel_active_sm)
  );

  // =========================================================================
  // Hardware Edge-Timestamp Capture FIFO (Arch v2 P7, CSRs 0x0A..0x0D)
  // =========================================================================
  cw_edge_cap #(
    .DEPTH (32),
    .CNT_W (6)
  ) u_edge_cap (
    .clk         (clk),
    .rst_n       (rst_n),
    .en          (edge_cap_ctrl_q[0]),
    .src_fe      (edge_cap_ctrl_q[1]),
    .sm_sel      (edge_cap_ctrl_q[2]),
    .mode        (edge_cap_ctrl_q[4:3]),
    .clr         (edge_cap_clr),
    .ovf_w1c     (edge_cap_ovf_w1c),
    .pin_sel     (edge_cap_pin_q),
    .in_bus_raw  (in_bus_raw),
    .fe_edge_det ({fe_edge_det[1], fe_edge_det[0]}),
    .fe_rx_dp    (fe_rx_dp_bus),
    .pop         (edge_cap_pop),
    .rd_data     (edge_cap_rdata),
    .count       (edge_cap_count),
    .empty       (edge_cap_empty),
    .ovf         (edge_cap_ovf)
  );

  // =========================================================================
  // Top-level Tiny Tapeout Pin Assignments
  // =========================================================================
  assign uio_out = out_bus_drv[7:0];
  assign uio_oe  = uio_oe_drv;
  assign uo_out[0]   = host_miso_oe ? host_miso : (glb_ctrl_q[6] ? out_bus_drv[8] : 1'b0);
  assign uo_out[7:1] = out_bus_drv[15:9];

  // Unused inputs / signals tie-off to prevent lint warnings
  wire _unused = &{ena, ui_in[3], host_ctrl_flags[7:5],
                   host_imem_gnt, host_imem_rvalid, sm_imem_gnt, sm_imem_rvalid,
                   glb_slot_wheel_q[6:4],
                   sm_stalled[0], sm_stalled[1],
                   fe_out_val[0], fe_out_val[1],
                   crc0_raw, crc1_raw,
                   1'b0};

endmodule
`default_nettype wire
