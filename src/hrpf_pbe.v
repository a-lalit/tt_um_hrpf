/*
 * Copyright (c) 2027 a-lalit
 * SPDX-License-Identifier: Apache-2.0
 *
 * Hard Protocol Datapath — Protocol Bit Engine (PBE0 / PBE1)
 * - Dual independent 16.16 DPLL-NCOs (TX & RX) for native full-duplex & loopback
 * - 8-entry TX_LUT[7:0], RX_DATA_LUT[7:0], RX_ERR_LUT[7:0]
 * - 3-bit physical symbol output {tx_oe, tx_dp, tx_dn} with SE0/SE1/HiZ/J/K & diff_pol_inv
 * - Polarity-agnostic Bit Stuffer / Destuffer (1..7, ones-only or CAN both-pol)
 * - Dual dedicated 32-bit TX & RX CRC registers (LSB-first reflected & MSB-first)
 * - 32-bit OSR/ISR with programmable word width (1..32b) & exact 16-bit bit counter
 * - Dual 16x32-bit FIFOs (TX & RX) + Auto-DMA (64b SRAM burst via 32b skid reg)
 */

`default_nettype none
`include "hrpf_defs.vh"

module hrpf_pbe (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        srst,

    // CSR Interface (offset 0x00..0x7F within PBE0/PBE1 region)
    input  wire        csr_wr,
    input  wire        csr_rd,
    input  wire [7:0]  csr_addr,
    input  wire [31:0] csr_wdata,
    output reg  [31:0] csr_rdata,

    // GTP Control Command Interface (from Walkers / Micro-Ops)
    input  wire        gtp_cmd_valid,
    input  wire [3:0]  gtp_cmd_op,
    input  wire [11:0] gtp_cmd_arg,

    // eFPGA Real-Time Control Overrides
    input  wire [1:0]  efpga_ctl,       // [0]: TX bit XOR/override, [1]: NCO resync

    // SRAM DMA Master Interface (64-bit)
    output reg         dma_req,
    output reg         dma_we,
    output reg  [7:0]  dma_addr,
    output reg  [63:0] dma_wdata,
    output reg  [63:0] dma_bmask,
    input  wire        dma_gnt,
    input  wire        dma_rvalid,
    input  wire [63:0] dma_rdata,

    // Physical Pin Mux Interface
    output reg         tx_oe,
    output reg         tx_dp,
    output reg         tx_dn,
    input  wire        rx_dp,
    input  wire        rx_dn,

    // Status & Live Taps (to GTP Condition Matrix & eFPGA)
    output wire        stat_tx_done,
    output wire        stat_rx_done,
    output wire        stat_tx_empty,
    output wire        stat_rx_avail,
    output wire        stat_crc_ok,
    output wire        stat_err,
    output wire        tx_bit_tick,
    output wire        rx_eop_flag,
    output wire [7:0]  efpga_taps       // {fifo_flag, stuff_err, crc_ok, rx_valid, half_tick, bit_tick, rx_bit, tx_bit}
);

    // -------------------------------------------------------------------------
    // CSR Registers (Offset Map):
    //   0x00: CTRL        [0]=tx_en, [1]=rx_en, [2]=tx_start, [3]=rx_start,
    //                     [4]=tx_flush, [5]=rx_flush, [6]=tx_append_crc, [7]=lsb_first,
    //                     [8]=diff_pol_inv, [9]=tx_dma_en, [10]=rx_dma_en, [11]=rx_stop_on_eop,
    //                     [12]=crc_tx_en, [13]=crc_rx_en, [14]=crc_lsb, [15]=crc_inv_out,
    //                     [20:16]=word_width_m1 (0..31 -> 1..32b), [25:21]=crc_width_m1 (0..31 -> 1..32b),
    //                     [27:26]=rx_dpll_mode, [28]=diff_rx_mode
    //   0x04: NCO_TX      [31:16]=div_int, [15:0]=div_frac
    //   0x08: NCO_RX      [31:16]=div_int, [15:0]=div_frac
    //   0x0C: LUT_CFG     [7:0]=tx_lut, [15:8]=rx_data_lut, [23:16]=rx_err_lut, [26:24]=sym_cmd, [31:27]=sym_bits
    //   0x10: STUFF_CFG   [0]=stuff_en, [3:1]=stuff_len, [4]=stuff_both_pol
    //   0x14: CRC_POLY    32b
    //   0x18: CRC_INIT    32b
    //   0x1C: CRC_RESIDUE 32b
    //   0x20: TX_BITS     [15:0]=tx_total_bits
    //   0x24: RX_BITS     [15:0]=rx_max_bits
    //   0x28: DMA_TX_CFG  [5:0]=row_ptr (0..63 -> SRAM 192..255), [14:8]=word_len (0..127)
    //   0x2C: DMA_RX_CFG  [5:0]=row_ptr (0..63 -> SRAM 192..255), [14:8]=word_lim (0..127)
    //   0x30: TX_FIFO     WO: push 32b word into TX FIFO
    //   0x34: RX_FIFO     RO: pop 32b word from RX FIFO
    //   0x38: STATUS      RO: {rx_bits_rcvd[15:0], rx_lvl[4:0], tx_lvl[4:0],
    //                          rx_se0, err, crc_ok, rx_avail, tx_empty, rx_done, tx_done}
    //   0x3C: TX_CRC_RO   RO: live tx_crc_reg
    //   0x40: RX_CRC_RO   RO: live rx_crc_reg
    // -------------------------------------------------------------------------
    reg [31:0] reg_ctrl;
    reg [31:0] reg_nco_tx;
    reg [31:0] reg_nco_rx;
    reg [31:0] reg_lut;
    reg [31:0] reg_stuff;
    reg [31:0] reg_crc_poly;
    reg [31:0] reg_crc_init;
    reg [31:0] reg_crc_res;
    reg [15:0] reg_tx_bits;
    reg [15:0] reg_rx_bits;
    reg [31:0] reg_dma_tx;
    reg [31:0] reg_dma_rx;

    wire       cfg_tx_en        = reg_ctrl[0];
    wire       cfg_rx_en        = reg_ctrl[1];
    wire       cfg_tx_append_crc= reg_ctrl[6];
    wire       cfg_lsb_first    = reg_ctrl[7];
    wire       cfg_diff_pol_inv = reg_ctrl[8];
    wire       cfg_tx_dma_en    = reg_ctrl[9];
    wire       cfg_rx_dma_en    = reg_ctrl[10];
    wire       cfg_rx_stop_eop  = reg_ctrl[11];
    wire       cfg_crc_tx_en    = reg_ctrl[12];
    wire       cfg_crc_rx_en    = reg_ctrl[13];
    wire       cfg_crc_lsb      = reg_ctrl[14];
    wire       cfg_crc_inv_out  = reg_ctrl[15];
    wire [4:0] cfg_word_w_m1    = reg_ctrl[20:16];
    wire [4:0] cfg_crc_w_m1     = reg_ctrl[25:21];
    wire [1:0] cfg_rx_dpll_mode = reg_ctrl[27:26];
    wire       cfg_diff_rx_mode = reg_ctrl[28];

    wire [7:0] cfg_tx_lut       = reg_lut[7:0];
    wire [7:0] cfg_rx_data_lut  = reg_lut[15:8];
    wire [7:0] cfg_rx_err_lut   = reg_lut[23:16];

    wire       cfg_stuff_en     = reg_stuff[0];
    wire [2:0] cfg_stuff_len    = reg_stuff[3:1];
    wire       cfg_stuff_both   = reg_stuff[4];

    // Pulse triggers
    reg        tx_start_pulse;
    reg        rx_start_pulse;
    reg        sym_start_pulse;
    reg [2:0]  sym_cmd_lat;
    reg [7:0]  sym_len_lat;
    reg        tx_flush_pulse;
    reg        rx_flush_pulse;

    // -------------------------------------------------------------------------
    // Dual 16x32 FIFOs
    // -------------------------------------------------------------------------
    wire        tx_fifo_push;
    wire [31:0] tx_fifo_din;
    reg         tx_fifo_pop;
    wire [31:0] tx_fifo_dout;
    wire        tx_fifo_full;
    wire        tx_fifo_empty;
    wire [4:0]  tx_fifo_level;
    wire [4:0]  tx_fifo_free;

    reg         rx_fifo_push;
    reg  [31:0] rx_fifo_din;
    wire        rx_fifo_pop;
    wire [31:0] rx_fifo_dout;
    wire        rx_fifo_full;
    wire        rx_fifo_empty;
    wire [4:0]  rx_fifo_level;
    wire [4:0]  rx_fifo_free;

    wire csr_tx_push = csr_wr && (csr_addr == 8'h30);
    wire csr_rx_pop  = csr_rd && (csr_addr == 8'h34);

    reg         dma_tx_push;
    reg  [31:0] dma_tx_din;
    reg         dma_rx_pop;

    assign tx_fifo_push = csr_tx_push || dma_tx_push;
    assign tx_fifo_din  = csr_tx_push ? csr_wdata : dma_tx_din;
    assign rx_fifo_pop  = csr_rx_pop  || dma_rx_pop;

    wire [2:0] tx_fifo_level_i, tx_fifo_free_i;
    wire [2:0] rx_fifo_level_i, rx_fifo_free_i;
    assign tx_fifo_level = {2'b00, tx_fifo_level_i};
    assign tx_fifo_free  = {2'b00, tx_fifo_free_i};
    assign rx_fifo_level = {2'b00, rx_fifo_level_i};
    assign rx_fifo_free  = {2'b00, rx_fifo_free_i};

    hrpf_fifo #(.WIDTH(32), .DEPTH(4), .ADDR_W(2)) u_tx_fifo (
        .clk  (clk),
        .rst_n(rst_n && !srst),
        .flush(tx_flush_pulse),
        .push (tx_fifo_push),
        .din  (tx_fifo_din),
        .pop  (tx_fifo_pop),
        .dout (tx_fifo_dout),
        .full (tx_fifo_full),
        .empty(tx_fifo_empty),
        .level(tx_fifo_level_i),
        .free (tx_fifo_free_i)
    );

    hrpf_fifo #(.WIDTH(32), .DEPTH(4), .ADDR_W(2)) u_rx_fifo (
        .clk  (clk),
        .rst_n(rst_n && !srst),
        .flush(rx_flush_pulse),
        .push (rx_fifo_push),
        .din  (rx_fifo_din),
        .pop  (rx_fifo_pop),
        .dout (rx_fifo_dout),
        .full (rx_fifo_full),
        .empty(rx_fifo_empty),
        .level(rx_fifo_level_i),
        .free (rx_fifo_free_i)
    );

    // -------------------------------------------------------------------------
    // TX & RX 16.16 DPLL-NCOs
    // -------------------------------------------------------------------------
    wire tx_half_tick;
    wire tx_phase;
    wire rx_half_tick;
    wire rx_bit_tick;
    wire rx_phase;

    reg  rx_dp_d1;
    wire rx_edge = (rx_dp ^ rx_dp_d1);

    reg [2:0] tx_state;
    localparam TX_IDLE   = 3'd0;
    localparam TX_LOAD   = 3'd1;
    localparam TX_DATA   = 3'd2;
    localparam TX_CRC    = 3'd3;
    localparam TX_TRAIL  = 3'd4; // Trailing stuff bit after final CRC/payload bit
    localparam TX_SYM    = 3'd5;

    wire tx_nco_en = (tx_state != TX_IDLE);

    hrpf_nco u_tx_nco (
        .clk          (clk),
        .rst_n        (rst_n && !srst),
        .en           (tx_nco_en),
        .div_int      (reg_nco_tx[31:16]),
        .div_frac     (reg_nco_tx[15:0]),
        .dpll_mode    (2'd0),
        .rx_edge      (1'b0),
        .sync_reset   (tx_start_pulse || sym_start_pulse),
        .half_bit_tick(tx_half_tick),
        .bit_tick     (tx_bit_tick),
        .phase        (tx_phase)
    );

    reg rx_active;

    hrpf_nco u_rx_nco (
        .clk          (clk),
        .rst_n        (rst_n && !srst),
        .en           (rx_active),
        .div_int      (reg_nco_rx[31:16]),
        .div_frac     (reg_nco_rx[15:0]),
        .dpll_mode    (cfg_rx_dpll_mode),
        .rx_edge      (rx_edge),
        .sync_reset   (rx_start_pulse || efpga_ctl[1]),
        .half_bit_tick(rx_half_tick),
        .bit_tick     (rx_bit_tick),
        .phase        (rx_phase)
    );

    // -------------------------------------------------------------------------
    // Dual Dedicated CRC Engines (TX & RX)
    // -------------------------------------------------------------------------
    wire [31:0] tx_crc_reg;
    wire        tx_crc_out_bit;
    wire        tx_crc_match_unused;
    reg         tx_crc_step;
    reg         tx_crc_shift_out;
    wire        tx_raw_bit;

    hrpf_crc u_tx_crc (
        .clk         (clk),
        .rst_n       (rst_n && !srst),
        .load_init   (tx_start_pulse),
        .step_en     (tx_crc_step && cfg_crc_tx_en),
        .shift_out_en(tx_crc_shift_out),
        .bit_in      (tx_raw_bit),
        .crc_lsb     (cfg_crc_lsb),
        .crc_inv_out (cfg_crc_inv_out),
        .crc_poly    (reg_crc_poly),
        .crc_init    (reg_crc_init),
        .crc_residue (reg_crc_res),
        .crc_reg     (tx_crc_reg),
        .crc_out_bit (tx_crc_out_bit),
        .crc_match   (tx_crc_match_unused)
    );

    wire [31:0] rx_crc_reg;
    wire        rx_crc_out_unused;
    wire        rx_crc_match;
    reg         rx_crc_step;
    wire        rx_unstuffed_bit;

    hrpf_crc u_rx_crc (
        .clk         (clk),
        .rst_n       (rst_n && !srst),
        .load_init   (rx_start_pulse),
        .step_en     (rx_crc_step && cfg_crc_rx_en),
        .shift_out_en(1'b0),
        .bit_in      (rx_unstuffed_bit),
        .crc_lsb     (cfg_crc_lsb),
        .crc_inv_out (cfg_crc_inv_out),
        .crc_poly    (reg_crc_poly),
        .crc_init    (reg_crc_init),
        .crc_residue (reg_crc_res),
        .crc_reg     (rx_crc_reg),
        .crc_out_bit (rx_crc_out_unused),
        .crc_match   (rx_crc_match)
    );

    // -------------------------------------------------------------------------
    // TX Stuffer & RX Destuffer
    // -------------------------------------------------------------------------
    wire       tx_stall_osr;
    wire       tx_stuffed_bit;
    wire [2:0] tx_run_cnt_unused;
    wire       tx_run_bit_unused;
    reg        tx_stuff_step;

    wire tx_payload_or_crc_bit = (tx_state == TX_CRC) ? tx_crc_out_bit : tx_raw_bit;

    hrpf_tx_stuffer u_tx_stuffer (
        .clk           (clk),
        .rst_n         (rst_n && !srst),
        .clear         (tx_start_pulse || (tx_state == TX_IDLE)),
        .stuff_en      (cfg_stuff_en && (tx_state == TX_DATA || tx_state == TX_CRC || tx_state == TX_TRAIL)),
        .stuff_len     (cfg_stuff_len),
        .stuff_both_pol(cfg_stuff_both),
        .step_en       (tx_stuff_step),
        .data_bit_in   (tx_payload_or_crc_bit ^ efpga_ctl[0]),
        .stall_osr     (tx_stall_osr),
        .wire_bit_out  (tx_stuffed_bit),
        .run_cnt       (tx_run_cnt_unused),
        .run_bit       (tx_run_bit_unused)
    );

    wire       rx_drop;
    wire       rx_stuff_err;
    wire [2:0] rx_run_cnt_unused;
    wire       rx_run_bit_unused;
    reg        rx_destuff_step;
    wire       rx_lut_data_bit;

    hrpf_rx_destuffer u_rx_destuffer (
        .clk           (clk),
        .rst_n         (rst_n && !srst),
        .clear         (rx_start_pulse || !rx_active),
        .stuff_en      (cfg_stuff_en),
        .stuff_len     (cfg_stuff_len),
        .stuff_both_pol(cfg_stuff_both),
        .step_en       (rx_destuff_step),
        .wire_bit_in   (rx_lut_data_bit),
        .rx_drop       (rx_drop),
        .rx_stuff_err  (rx_stuff_err),
        .data_bit_out  (rx_unstuffed_bit),
        .run_cnt       (rx_run_cnt_unused),
        .run_bit       (rx_run_bit_unused)
    );

    // -------------------------------------------------------------------------
    // TX Datapath: 32-bit OSR + 8-Entry TX LUT + 3-bit Physical Symbol Stage
    // -------------------------------------------------------------------------
    reg [31:0] osr;
    reg [5:0]  osr_bits_left;
    reg [15:0] tx_rem_bits;
    reg [5:0]  tx_crc_rem;
    reg [7:0]  tx_sym_rem;
    reg        tx_prev_end_bit;
    reg        tx_done_reg;
    reg        tx_cur_wire_bit;

    assign tx_raw_bit = cfg_lsb_first ? osr[0] : osr[31];

    wire [2:0] tx_lut_idx = {tx_prev_end_bit, tx_cur_wire_bit, tx_phase};
    wire       tx_line_bit = cfg_tx_lut[tx_lut_idx];

    // Map 1-bit line code or special symbol to {tx_oe, tx_dp, tx_dn}
    wire eff_line_bit = tx_line_bit ^ cfg_diff_pol_inv;

    always @(*) begin
        tx_oe = 1'b0;
        tx_dp = 1'b0;
        tx_dn = 1'b0;
        if (tx_state == TX_SYM) begin
            case (sym_cmd_lat)
                `SYM_SE0: begin tx_oe = 1'b1; tx_dp = 1'b0; tx_dn = 1'b0; end
                `SYM_SE1: begin tx_oe = 1'b1; tx_dp = 1'b1; tx_dn = 1'b1; end
                `SYM_HIZ: begin tx_oe = 1'b0; tx_dp = 1'b0; tx_dn = 1'b0; end
                `SYM_J:   begin tx_oe = 1'b1; tx_dp = ~cfg_diff_pol_inv; tx_dn = cfg_diff_pol_inv; end
                `SYM_K:   begin tx_oe = 1'b1; tx_dp = cfg_diff_pol_inv;  tx_dn = ~cfg_diff_pol_inv; end
                default:  begin tx_oe = 1'b0; tx_dp = 1'b0; tx_dn = 1'b0; end
            endcase
        end else if (tx_state == TX_DATA || tx_state == TX_CRC || tx_state == TX_TRAIL) begin
            tx_oe = 1'b1;
            tx_dp = eff_line_bit;
            tx_dn = ~eff_line_bit;
        end
    end

    // TX FSM
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tx_state        <= TX_IDLE;
            osr             <= 32'd0;
            osr_bits_left   <= 6'd0;
            tx_rem_bits     <= 16'd0;
            tx_crc_rem      <= 6'd0;
            tx_sym_rem      <= 8'd0;
            tx_prev_end_bit <= 1'b1; // Idle line state = 1 (J / recessive)
            tx_done_reg     <= 1'b0;
            tx_cur_wire_bit <= 1'b1;
            tx_fifo_pop     <= 1'b0;
            tx_crc_step     <= 1'b0;
            tx_crc_shift_out<= 1'b0;
            tx_stuff_step   <= 1'b0;
        end else if (srst) begin
            tx_state        <= TX_IDLE;
            osr             <= 32'd0;
            osr_bits_left   <= 6'd0;
            tx_rem_bits     <= 16'd0;
            tx_crc_rem      <= 6'd0;
            tx_sym_rem      <= 8'd0;
            tx_prev_end_bit <= 1'b1;
            tx_done_reg     <= 1'b0;
            tx_cur_wire_bit <= 1'b1;
            tx_fifo_pop     <= 1'b0;
            tx_crc_step     <= 1'b0;
            tx_crc_shift_out<= 1'b0;
            tx_stuff_step   <= 1'b0;
        end else begin
            tx_fifo_pop      <= 1'b0;
            tx_crc_step      <= 1'b0;
            tx_crc_shift_out <= 1'b0;
            tx_stuff_step    <= 1'b0;

            if (sym_start_pulse) begin
                tx_state    <= TX_SYM;
                tx_sym_rem  <= (sym_len_lat == 8'd0) ? 8'd1 : sym_len_lat;
                tx_done_reg <= 1'b0;
            end else if (tx_start_pulse && cfg_tx_en) begin
                tx_done_reg <= 1'b0;
                tx_rem_bits <= reg_tx_bits;
                tx_crc_rem  <= {1'b0, cfg_crc_w_m1} + 6'd1;
                if (reg_tx_bits == 16'd0) begin
                    tx_state    <= TX_IDLE;
                    tx_done_reg <= 1'b1;
                end else if (!tx_fifo_empty) begin
                    osr             <= tx_fifo_dout;
                    osr_bits_left   <= {1'b0, cfg_word_w_m1} + 6'd1;
                    tx_fifo_pop     <= 1'b1;
                    tx_state        <= TX_DATA;
                    tx_cur_wire_bit <= cfg_lsb_first ? tx_fifo_dout[0] : tx_fifo_dout[31];
                end else begin
                    tx_state <= TX_LOAD;
                end
            end else begin
                case (tx_state)
                    TX_IDLE: begin
                        // Wait for start
                    end

                    TX_LOAD: begin
                        if (!tx_fifo_empty) begin
                            osr             <= tx_fifo_dout;
                            osr_bits_left   <= {1'b0, cfg_word_w_m1} + 6'd1;
                            tx_fifo_pop     <= 1'b1;
                            tx_state        <= TX_DATA;
                            tx_cur_wire_bit <= cfg_lsb_first ? tx_fifo_dout[0] : tx_fifo_dout[31];
                        end
                    end

                    TX_DATA: begin
                        tx_cur_wire_bit <= tx_stuffed_bit;
                        if (tx_bit_tick) begin
                            tx_prev_end_bit <= tx_line_bit;
                            tx_stuff_step   <= 1'b1;
                            if (!tx_stall_osr) begin
                                tx_crc_step <= 1'b1;
                                if (tx_rem_bits == 16'd1) begin
                                    tx_rem_bits <= 16'd0;
                                    if (cfg_tx_append_crc) begin
                                        tx_state <= TX_CRC;
                                    end else begin
                                        // Check if trailing stuff bit will be needed on next cycle
                                        tx_state <= TX_TRAIL;
                                    end
                                end else begin
                                    tx_rem_bits <= tx_rem_bits - 16'd1;
                                    if (osr_bits_left == 6'd1) begin
                                        if (!tx_fifo_empty) begin
                                            osr           <= tx_fifo_dout;
                                            osr_bits_left <= {1'b0, cfg_word_w_m1} + 6'd1;
                                            tx_fifo_pop   <= 1'b1;
                                        end else begin
                                            osr_bits_left <= 6'd0;
                                            tx_state      <= TX_LOAD;
                                        end
                                    end else begin
                                        osr           <= cfg_lsb_first ? {1'b0, osr[31:1]} : {osr[30:0], 1'b0};
                                        osr_bits_left <= osr_bits_left - 6'd1;
                                    end
                                end
                            end
                        end
                    end

                    TX_CRC: begin
                        tx_cur_wire_bit <= tx_stuffed_bit;
                        if (tx_bit_tick) begin
                            tx_prev_end_bit <= tx_line_bit;
                            tx_stuff_step   <= 1'b1;
                            if (!tx_stall_osr) begin
                                tx_crc_shift_out <= 1'b1;
                                if (tx_crc_rem == 6'd1) begin
                                    tx_crc_rem <= 6'd0;
                                    tx_state   <= TX_TRAIL;
                                end else begin
                                    tx_crc_rem <= tx_crc_rem - 6'd1;
                                end
                            end
                        end
                    end

                    TX_TRAIL: begin
                        // If final payload/CRC bit triggered a stuff bit, emit it before TX_DONE
                        if (tx_stall_osr) begin
                            tx_cur_wire_bit <= tx_stuffed_bit;
                            if (tx_bit_tick) begin
                                tx_prev_end_bit <= tx_line_bit;
                                tx_stuff_step   <= 1'b1;
                                tx_state        <= TX_IDLE;
                                tx_done_reg     <= 1'b1;
                            end
                        end else begin
                            tx_state    <= TX_IDLE;
                            tx_done_reg <= 1'b1;
                        end
                    end

                    TX_SYM: begin
                        if (tx_bit_tick) begin
                            if (sym_cmd_lat == `SYM_J) tx_prev_end_bit <= 1'b1;
                            else if (sym_cmd_lat == `SYM_K) tx_prev_end_bit <= 1'b0;
                            if (tx_sym_rem == 8'd1) begin
                                tx_sym_rem  <= 8'd0;
                                tx_state    <= TX_IDLE;
                                tx_done_reg <= 1'b1;
                            end else begin
                                tx_sym_rem <= tx_sym_rem - 8'd1;
                            end
                        end
                    end

                    default: tx_state <= TX_IDLE;
                endcase
            end
        end
    end

    // -------------------------------------------------------------------------
    // RX Datapath: Half-Bit Sampler + 8-Entry RX LUTs + Destuffer + 32-bit ISR
    // -------------------------------------------------------------------------
    reg        rx_s0;
    reg        rx_prev_s1;
    reg [31:0] isr;
    reg [5:0]  isr_bit_cnt;
    reg [15:0] rx_bits_rcvd;
    reg        rx_done_reg;
    reg        rx_err_reg;
    reg        rx_eop_reg;

    wire rx_se0_now = cfg_diff_rx_mode && (!rx_dp && !rx_dn);
    wire rx_eff_bit = rx_dp ^ cfg_diff_pol_inv;

    wire [2:0] rx_lut_idx  = {rx_prev_s1, rx_s0, rx_eff_bit};
    assign rx_lut_data_bit = cfg_rx_data_lut[rx_lut_idx];
    wire       rx_lut_err  = cfg_rx_err_lut[rx_lut_idx];

    wire [5:0] target_word_w = {1'b0, cfg_word_w_m1} + 6'd1;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rx_dp_d1        <= 1'b1;
            rx_active       <= 1'b0;
            rx_s0           <= 1'b1;
            rx_prev_s1      <= 1'b1;
            isr             <= 32'd0;
            isr_bit_cnt     <= 6'd0;
            rx_bits_rcvd    <= 16'd0;
            rx_done_reg     <= 1'b0;
            rx_err_reg      <= 1'b0;
            rx_eop_reg      <= 1'b0;
            rx_fifo_push    <= 1'b0;
            rx_fifo_din     <= 32'd0;
            rx_destuff_step <= 1'b0;
            rx_crc_step     <= 1'b0;
        end else if (srst) begin
            rx_dp_d1        <= 1'b1;
            rx_active       <= 1'b0;
            rx_s0           <= 1'b1;
            rx_prev_s1      <= 1'b1;
            isr             <= 32'd0;
            isr_bit_cnt     <= 6'd0;
            rx_bits_rcvd    <= 16'd0;
            rx_done_reg     <= 1'b0;
            rx_err_reg      <= 1'b0;
            rx_eop_reg      <= 1'b0;
            rx_fifo_push    <= 1'b0;
            rx_fifo_din     <= 32'd0;
            rx_destuff_step <= 1'b0;
            rx_crc_step     <= 1'b0;
        end else begin
            rx_dp_d1        <= rx_dp;
            rx_fifo_push    <= 1'b0;
            rx_destuff_step <= 1'b0;
            rx_crc_step     <= 1'b0;

            if (rx_start_pulse && cfg_rx_en) begin
                rx_active    <= 1'b1;
                rx_s0        <= 1'b1;
                rx_prev_s1   <= 1'b1;
                isr          <= 32'd0;
                isr_bit_cnt  <= 6'd0;
                rx_bits_rcvd <= 16'd0;
                rx_done_reg  <= 1'b0;
                rx_err_reg   <= 1'b0;
                rx_eop_reg   <= 1'b0;
            end else if (rx_active) begin
                if (rx_half_tick) begin
                    if (rx_se0_now && cfg_rx_stop_eop) begin
                        // Out-of-band USB SE0 EOP detection: flush partial word & finish
                        rx_active   <= 1'b0;
                        rx_done_reg <= 1'b1;
                        rx_eop_reg  <= 1'b1;
                        if (isr_bit_cnt != 6'd0) begin
                            rx_fifo_push <= 1'b1;
                            rx_fifo_din  <= isr;
                            isr_bit_cnt  <= 6'd0;
                        end
                    end else if (!rx_phase) begin
                        rx_s0 <= rx_eff_bit;
                    end else begin
                        // End of bit cell: evaluate RX LUTs
                        rx_prev_s1 <= rx_eff_bit;
                        if (rx_lut_err) begin
                            if (cfg_rx_stop_eop) begin
                                // Line-code violation as EOP (e.g. 10BASE-T Manchester TP_IDL)
                                rx_active   <= 1'b0;
                                rx_done_reg <= 1'b1;
                                rx_eop_reg  <= 1'b1;
                                if (isr_bit_cnt != 6'd0) begin
                                    rx_fifo_push <= 1'b1;
                                    rx_fifo_din  <= isr;
                                    isr_bit_cnt  <= 6'd0;
                                end
                            end else begin
                                rx_err_reg <= 1'b1;
                            end
                        end else begin
                            rx_destuff_step <= 1'b1;
                            if (rx_stuff_err) begin
                                rx_err_reg <= 1'b1;
                            end else if (!rx_drop) begin
                                rx_crc_step  <= 1'b1;
                                rx_bits_rcvd <= rx_bits_rcvd + 16'd1;

                                // Shift into ISR
                                if (cfg_lsb_first) begin
                                    // LSB-first: place incoming bit at top of active width or shift right
                                    if (isr_bit_cnt + 6'd1 >= target_word_w) begin
                                        rx_fifo_push <= 1'b1;
                                        rx_fifo_din  <= ({rx_unstuffed_bit, isr[31:1]}) >> (6'd32 - target_word_w);
                                        isr          <= 32'd0;
                                        isr_bit_cnt  <= 6'd0;
                                    end else begin
                                        isr         <= {rx_unstuffed_bit, isr[31:1]};
                                        isr_bit_cnt <= isr_bit_cnt + 6'd1;
                                    end
                                end else begin
                                    // MSB-first: shift left
                                    if (isr_bit_cnt + 6'd1 >= target_word_w) begin
                                        rx_fifo_push <= 1'b1;
                                        rx_fifo_din  <= {isr[30:0], rx_unstuffed_bit};
                                        isr          <= 32'd0;
                                        isr_bit_cnt  <= 6'd0;
                                    end else begin
                                        isr         <= {isr[30:0], rx_unstuffed_bit};
                                        isr_bit_cnt <= isr_bit_cnt + 6'd1;
                                    end
                                end

                                // Max bit count reached
                                if ((reg_rx_bits != 16'd0) && (rx_bits_rcvd + 16'd1 >= reg_rx_bits)) begin
                                    rx_active   <= 1'b0;
                                    rx_done_reg <= 1'b1;
                                    if (isr_bit_cnt + 6'd1 < target_word_w) begin
                                        rx_fifo_push <= 1'b1;
                                        rx_fifo_din  <= cfg_lsb_first ?
                                            ({rx_unstuffed_bit, isr[31:1]} >> (6'd31 - isr_bit_cnt)) :
                                            {isr[30:0], rx_unstuffed_bit};
                                        isr_bit_cnt  <= 6'd0;
                                    end
                                end
                            end
                        end
                    end
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // Auto-DMA Engine (64-bit SRAM Rows 192..255 <-> Dual 16x32 FIFOs)
    // -------------------------------------------------------------------------
    reg [2:0]  dma_state;
    localparam DMA_IDLE     = 3'd0;
    localparam DMA_TX_REQ   = 3'd1;
    localparam DMA_TX_WAIT  = 3'd2;
    localparam DMA_TX_SKID  = 3'd3;
    localparam DMA_RX_POP1  = 3'd4;
    localparam DMA_RX_POP2  = 3'd5;
    localparam DMA_RX_WR    = 3'd6;

    reg [5:0]  dma_tx_row;
    reg [6:0]  dma_tx_rem_w;
    reg [31:0] dma_tx_skid;
    reg [5:0]  dma_rx_row;
    reg [6:0]  dma_rx_rem_w;
    reg [31:0] dma_rx_lo;
    reg [31:0] dma_rx_hi;
    reg        dma_rx_has_hi;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            dma_state     <= DMA_IDLE;
            dma_req       <= 1'b0;
            dma_we        <= 1'b0;
            dma_addr      <= 8'd192;
            dma_wdata     <= 64'd0;
            dma_bmask     <= 64'd0;
            dma_tx_push   <= 1'b0;
            dma_tx_din    <= 32'd0;
            dma_rx_pop    <= 1'b0;
            dma_tx_row    <= 6'd0;
            dma_tx_rem_w  <= 7'd0;
            dma_tx_skid   <= 32'd0;
            dma_rx_row    <= 6'd0;
            dma_rx_rem_w  <= 7'd0;
            dma_rx_lo     <= 32'd0;
            dma_rx_hi     <= 32'd0;
            dma_rx_has_hi <= 1'b0;
        end else if (srst) begin
            dma_state     <= DMA_IDLE;
            dma_req       <= 1'b0;
            dma_tx_push   <= 1'b0;
            dma_rx_pop    <= 1'b0;
        end else begin
            dma_tx_push <= 1'b0;
            dma_rx_pop  <= 1'b0;

            // Reload pointers when DMA config written
            if (csr_wr && (csr_addr == 8'h28)) begin
                dma_tx_row   <= csr_wdata[5:0];
                dma_tx_rem_w <= csr_wdata[14:8];
            end
            if (csr_wr && (csr_addr == 8'h2C)) begin
                dma_rx_row   <= csr_wdata[5:0];
                dma_rx_rem_w <= csr_wdata[14:8];
            end
            if (gtp_cmd_valid && (gtp_cmd_op == 4'd5)) begin
                dma_tx_row   <= gtp_cmd_arg[5:0];
                dma_tx_rem_w <= {1'b0, gtp_cmd_arg[11:6]};
            end
            if (gtp_cmd_valid && (gtp_cmd_op == 4'd6)) begin
                dma_rx_row   <= gtp_cmd_arg[5:0];
                dma_rx_rem_w <= {1'b0, gtp_cmd_arg[11:6]};
            end

            case (dma_state)
                DMA_IDLE: begin
                    dma_req <= 1'b0;
                    if (cfg_tx_dma_en && (dma_tx_rem_w != 7'd0) && (tx_fifo_free >= 5'd2)) begin
                        dma_req   <= 1'b1;
                        dma_we    <= 1'b0;
                        dma_addr  <= 8'd192 + {2'd0, dma_tx_row};
                        dma_state <= DMA_TX_REQ;
                    end else if (cfg_rx_dma_en && (dma_rx_rem_w != 7'd0) &&
                                 ((rx_fifo_level >= 5'd2) || (rx_done_reg && !rx_fifo_empty))) begin
                        dma_rx_lo     <= rx_fifo_dout;
                        dma_rx_pop    <= 1'b1;
                        dma_rx_has_hi <= 1'b0;
                        dma_state     <= (rx_fifo_level >= 5'd2 && dma_rx_rem_w >= 7'd2) ? DMA_RX_POP2 : DMA_RX_WR;
                    end
                end

                DMA_TX_REQ: begin
                    if (dma_gnt) begin
                        dma_req   <= 1'b0;
                        dma_state <= DMA_TX_WAIT;
                    end
                end

                DMA_TX_WAIT: begin
                    if (dma_rvalid) begin
                        dma_tx_push  <= 1'b1;
                        dma_tx_din   <= dma_rdata[31:0];
                        dma_tx_skid  <= dma_rdata[63:32];
                        dma_tx_row   <= dma_tx_row + 6'd1;
                        if (dma_tx_rem_w >= 7'd2) begin
                            dma_tx_rem_w <= dma_tx_rem_w - 7'd1;
                            dma_state    <= DMA_TX_SKID;
                        end else begin
                            dma_tx_rem_w <= 7'd0;
                            dma_state    <= DMA_IDLE;
                        end
                    end
                end

                DMA_TX_SKID: begin
                    dma_tx_push  <= 1'b1;
                    dma_tx_din   <= dma_tx_skid;
                    dma_tx_rem_w <= dma_tx_rem_w - 7'd1;
                    dma_state    <= DMA_IDLE;
                end

                DMA_RX_POP2: begin
                    dma_rx_hi     <= rx_fifo_dout;
                    dma_rx_pop    <= 1'b1;
                    dma_rx_has_hi <= 1'b1;
                    dma_state     <= DMA_RX_WR;
                end

                DMA_RX_WR: begin
                    dma_req   <= 1'b1;
                    dma_we    <= 1'b1;
                    dma_addr  <= 8'd192 + {2'd0, dma_rx_row};
                    dma_wdata <= {dma_rx_hi, dma_rx_lo};
                    dma_bmask <= dma_rx_has_hi ? 64'hFFFF_FFFF_FFFF_FFFF : 64'h0000_0000_FFFF_FFFF;
                    if (dma_gnt) begin
                        dma_req      <= 1'b0;
                        dma_rx_row   <= dma_rx_row + 6'd1;
                        dma_rx_rem_w <= dma_rx_has_hi ? (dma_rx_rem_w - 7'd2) : (dma_rx_rem_w - 7'd1);
                        dma_state    <= DMA_IDLE;
                    end
                end

                default: dma_state <= DMA_IDLE;
            endcase
        end
    end

    // -------------------------------------------------------------------------
    // CSR Write & GTP Command Handling
    // -------------------------------------------------------------------------
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            reg_ctrl        <= 32'h001F_0080; // default word_width=32b, lsb_first=1
            reg_nco_tx      <= 32'h0014_0000; // default DIV_INT=20, FRAC=0 (1.5 Mbps @ 60 MHz)
            reg_nco_rx      <= 32'h0014_0000;
            reg_lut         <= 32'h0000_CCCC; // default NRZ
            reg_stuff       <= 32'h0000_000C; // default len=6, disabled
            reg_crc_poly    <= 32'hEDB8_8320;
            reg_crc_init    <= 32'hFFFF_FFFF;
            reg_crc_res     <= 32'hDEBB_20E3;
            reg_tx_bits     <= 16'd0;
            reg_rx_bits     <= 16'd0;
            reg_dma_tx      <= 32'd0;
            reg_dma_rx      <= 32'd0;
            tx_start_pulse  <= 1'b0;
            rx_start_pulse  <= 1'b0;
            sym_start_pulse <= 1'b0;
            sym_cmd_lat     <= 3'd0;
            sym_len_lat     <= 8'd0;
            tx_flush_pulse  <= 1'b0;
            rx_flush_pulse  <= 1'b0;
        end else if (srst) begin
            tx_start_pulse  <= 1'b0;
            rx_start_pulse  <= 1'b0;
            sym_start_pulse <= 1'b0;
            tx_flush_pulse  <= 1'b1;
            rx_flush_pulse  <= 1'b1;
        end else begin
            tx_start_pulse  <= 1'b0;
            rx_start_pulse  <= 1'b0;
            sym_start_pulse <= 1'b0;
            tx_flush_pulse  <= 1'b0;
            rx_flush_pulse  <= 1'b0;

            if (csr_wr) begin
                case (csr_addr)
                    8'h00: begin
                        reg_ctrl       <= csr_wdata;
                        tx_start_pulse <= csr_wdata[2];
                        rx_start_pulse <= csr_wdata[3];
                        tx_flush_pulse <= csr_wdata[4];
                        rx_flush_pulse <= csr_wdata[5];
                    end
                    8'h04: reg_nco_tx   <= csr_wdata;
                    8'h08: reg_nco_rx   <= csr_wdata;
                    8'h0C: begin
                        reg_lut <= csr_wdata;
                        if (csr_wdata[26:24] != `SYM_DATA) begin
                            sym_start_pulse <= 1'b1;
                            sym_cmd_lat     <= csr_wdata[26:24];
                            sym_len_lat     <= {3'd0, csr_wdata[31:27]};
                        end
                    end
                    8'h10: reg_stuff    <= csr_wdata;
                    8'h14: reg_crc_poly <= csr_wdata;
                    8'h18: reg_crc_init <= csr_wdata;
                    8'h1C: reg_crc_res  <= csr_wdata;
                    8'h20: reg_tx_bits  <= csr_wdata[15:0];
                    8'h24: reg_rx_bits  <= csr_wdata[15:0];
                    8'h28: reg_dma_tx   <= csr_wdata;
                    8'h2C: reg_dma_rx   <= csr_wdata;
                    default: ;
                endcase
            end else if (gtp_cmd_valid) begin
                case (gtp_cmd_op)
                    4'd1: begin // START TX
                        reg_ctrl[0]    <= 1'b1;
                        tx_start_pulse <= 1'b1;
                        if (gtp_cmd_arg[7:0] != 8'd0) reg_tx_bits <= {8'd0, gtp_cmd_arg[7:0]};
                    end
                    4'd2: begin // START RX
                        reg_ctrl[1]    <= 1'b1;
                        rx_start_pulse <= 1'b1;
                        if (gtp_cmd_arg[7:0] != 8'd0) reg_rx_bits <= {8'd0, gtp_cmd_arg[7:0]};
                    end
                    4'd3: begin // EMIT SPECIAL SYMBOL: arg[10:8]=sym, arg[7:0]=len
                        sym_start_pulse <= 1'b1;
                        sym_cmd_lat     <= gtp_cmd_arg[10:8];
                        sym_len_lat     <= gtp_cmd_arg[7:0];
                    end
                    4'd4: begin // UOP_PBE_CFG: update crc/stuff/append flags
                        reg_ctrl[6]  <= gtp_cmd_arg[0]; // tx_append_crc
                        reg_ctrl[12] <= gtp_cmd_arg[1]; // crc_tx_en
                        reg_ctrl[13] <= gtp_cmd_arg[2]; // crc_rx_en
                        reg_stuff[0] <= gtp_cmd_arg[3]; // stuff_en
                    end
                    4'd5: begin // TX DMA
                        reg_ctrl[0]    <= 1'b1;
                        reg_ctrl[9]    <= 1'b1;
                        tx_start_pulse <= 1'b1;
                    end
                    4'd6: begin // RX DMA
                        reg_ctrl[1]    <= 1'b1;
                        reg_ctrl[10]   <= 1'b1;
                        rx_start_pulse <= 1'b1;
                    end
                    default: ;
                endcase
            end
        end
    end

    // CSR Read Mux
    assign stat_tx_done  = tx_done_reg;
    assign stat_rx_done  = rx_done_reg;
    assign stat_tx_empty = tx_fifo_empty;
    assign stat_rx_avail = !rx_fifo_empty;
    assign stat_crc_ok   = rx_crc_match;
    assign stat_err      = rx_err_reg;
    assign rx_eop_flag   = rx_eop_reg;

    assign efpga_taps = {
        !rx_fifo_empty,
        rx_err_reg,
        rx_crc_match,
        rx_fifo_push,
        rx_half_tick,
        tx_bit_tick,
        rx_dp,
        tx_dp
    };

    always @(*) begin
        case (csr_addr)
            8'h00: csr_rdata = reg_ctrl;
            8'h04: csr_rdata = reg_nco_tx;
            8'h08: csr_rdata = reg_nco_rx;
            8'h0C: csr_rdata = reg_lut;
            8'h10: csr_rdata = reg_stuff;
            8'h14: csr_rdata = reg_crc_poly;
            8'h18: csr_rdata = reg_crc_init;
            8'h1C: csr_rdata = reg_crc_res;
            8'h20: csr_rdata = {16'd0, reg_tx_bits};
            8'h24: csr_rdata = {16'd0, reg_rx_bits};
            8'h28: csr_rdata = reg_dma_tx;
            8'h2C: csr_rdata = reg_dma_rx;
            8'h34: csr_rdata = rx_fifo_dout;
            8'h38: csr_rdata = {
                rx_bits_rcvd[14:0],
                rx_fifo_level,
                tx_fifo_level,
                rx_se0_now,
                rx_err_reg,
                rx_crc_match,
                !rx_fifo_empty,
                tx_fifo_empty,
                rx_done_reg,
                tx_done_reg
            };
            8'h3C: csr_rdata = tx_crc_reg;
            8'h40: csr_rdata = rx_crc_reg;
            default: csr_rdata = 32'd0;
        endcase
    end

endmodule

`default_nettype wire
