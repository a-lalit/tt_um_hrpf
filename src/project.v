/*
 * Copyright (c) 2027 a-lalit
 * SPDX-License-Identifier: Apache-2.0
 *
 * Top-Level ASIC Module: tt_um_hrpf
 * Hybrid Reconfigurable Protocol Fabric — IHP 130 nm SG13G2 (Tiny Tapeout 8x4 Tiles)
 *
 * Subsystems:
 *  - Hard Protocol Datapath (HPD): Dual PBE0/PBE1 engines (16.16 DPLL-NCO, 8-entry TX/RX LUTs,
 *    polarity-agnostic bit stuffer/destuffer, unified 1-32b CRC, 16x32 FIFOs, Auto-DMA)
 *  - Graph / Token Control Plane (GTP): 4 concurrent hardware walkers (W0..W3), polymorphic
 *    64-bit Node ISA, 4-op Micro-Op Engine, 8-slot Associative Token Mailbox
 *  - Embedded FPGA Fabric (eFPGA): 4x4 Acyclic-DAG LUT4-FF (684-bit bitstream) with 1-cycle
 *    atomic Column-3 Partial Reconfiguration (156-bit double-buffered PR shadow)
 *  - Hard SRAM Macro: RM_IHPSG13_1P_256x64_c2_bm_bist (2 KB) with deterministic 1-cycle arbiter
 *  - Single-Clock Oversampled SPI Host + Optional 4-Bit FastLoad + 24-Pin Programmable Pin Mux
 */

`default_nettype none
`include "hrpf_defs.vh"

module tt_um_hrpf (
    input  wire [7:0] ui_in,    // [7]=cs_n, [6]=sclk, [5]=mosi, [4:0]=protocol inputs
    output wire [7:0] uo_out,   // [7]=miso (reclaimable), [6:0]=protocol outputs
    input  wire [7:0] uio_in,   // 8 bidirectional protocol inputs (or [3:0] FastLoad)
    output wire [7:0] uio_out,  // 8 bidirectional protocol outputs
    output wire [7:0] uio_oe,   // 8 bidirectional output enables (active-high; 0 on reset)
    input  wire       ena,      // always 1 when design is powered
    input  wire       clk,      // 60 MHz nominal (48-60 MHz supported)
    input  wire       rst_n     // active-low reset
);

    wire _unused = &{ena, 1'b0};

    // -------------------------------------------------------------------------
    // Reset Synchronizer (Asynchronous assert / Synchronous deassert)
    // -------------------------------------------------------------------------
    reg [1:0] rst_sync;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) rst_sync <= 2'b00;
        else        rst_sync <= {rst_sync[0], 1'b1};
    end
    wire rst_n_sync = rst_sync[1];

    // Latch 4-bit FastLoad strap on rst_n_sync release (ui_in[4] == 1)
    reg fast_load_strap;
    reg strap_latched;
    always @(posedge clk or negedge rst_n_sync) begin
        if (!rst_n_sync) begin
            fast_load_strap <= 1'b0;
            strap_latched   <= 1'b0;
        end else if (!strap_latched) begin
            fast_load_strap <= ui_in[4];
            strap_latched   <= 1'b1;
        end
    end

    // -------------------------------------------------------------------------
    // Host SPI & Unified CSR Bus
    // -------------------------------------------------------------------------
    wire        csr_wr;
    wire        csr_rd;
    wire [15:0] csr_addr;
    wire [31:0] csr_wdata;
    reg  [31:0] csr_rdata;

    wire        host_sram_req;
    wire        host_sram_we;
    wire [7:0]  host_sram_addr;
    wire [63:0] host_sram_wdata;
    wire [63:0] host_sram_bmask;
    wire        host_sram_gnt;
    wire        host_sram_rvalid;
    wire [63:0] sram_rdata_q;

    wire        spi_efpga_shift_en;
    wire        spi_efpga_shift_bit;
    wire        spi_pr_shift_en;
    wire        spi_pr_shift_bit;
    wire        host_miso;

    reg         reg_fast_load_en;
    wire        eff_fast_load_en = fast_load_strap || reg_fast_load_en;

    hrpf_spi_host u_spi_host (
        .clk            (clk),
        .rst_n          (rst_n_sync),
        .spi_cs_n       (ui_in[7]),
        .spi_sclk       (ui_in[6]),
        .spi_mosi       (ui_in[5]),
        .fast_nibble_in (uio_in[3:0]),
        .fast_load_en   (eff_fast_load_en),
        .spi_miso       (host_miso),
        .csr_wr         (csr_wr),
        .csr_rd         (csr_rd),
        .csr_addr       (csr_addr),
        .csr_wdata      (csr_wdata),
        .csr_rdata      (csr_rdata),
        .sram_req       (host_sram_req),
        .sram_we        (host_sram_we),
        .sram_addr      (host_sram_addr),
        .sram_wdata     (host_sram_wdata),
        .sram_bmask     (host_sram_bmask),
        .sram_gnt       (host_sram_gnt),
        .sram_rvalid    (host_sram_rvalid),
        .sram_rdata     (sram_rdata_q),
        .efpga_shift_en (spi_efpga_shift_en),
        .efpga_shift_bit(spi_efpga_shift_bit),
        .pr_shift_en    (spi_pr_shift_en),
        .pr_shift_bit   (spi_pr_shift_bit)
    );

    // Region Decode
    wire sel_soc   = (csr_addr[15:8] == `REG_SOC_BASE);
    wire sel_pbe0  = (csr_addr[15:8] == `REG_PBE0_BASE);
    wire sel_pbe1  = (csr_addr[15:8] == `REG_PBE1_BASE);
    wire sel_gtp   = (csr_addr[15:8] == `REG_GTP_BASE);
    wire sel_efpga = (csr_addr[15:8] == `REG_EFPGA_BASE);

    // -------------------------------------------------------------------------
    // Global SoC CSRs (0x0000..0x00FF) & eFPGA Config CSRs (0x0400..0x04FF)
    //   0x0000: CHIP_ID       RO: 32'h48525046 ("HRPF")
    //   0x0004: CTRL_SRST     [0]=srst_pbe0, [1]=srst_pbe1, [2]=srst_gtp, [3]=srst_efpga,
    //                         [4]=fast_load_en, [5]=reclaim_miso, [6]=glitch_filt_en
    //   0x0008: IRQ_STATUS    RO: {28'd0, walker_irq[3:0]}
    //   0x000C: PINMUX_UIO    [15:0]=uio_src_cfg, [23:16]=uio_mode_cfg
    //   0x0010: PINMUX_UO     [27:0]=uo_src_cfg
    //   0x0014: PINMUX_RX     [3:0]=pbe0_dp, [7:4]=pbe0_dn, [11:8]=pbe1_dp, [15:12]=pbe1_dn
    //   0x0018: SRAM_PART     [7:0]=graph_limit (default 192)
    //   0x0400: EFPGA_CTRL    [0]=efpga_en, [1]=efpga_srst, [2]=pr_commit (pulse), [3]=pr_commit_clr
    //   0x0404: BITSTREAM_WR  WO: 32-bit word pushed into full bitstream shift register
    //   0x0408: PR_SHADOW_WR  WO: 32-bit word pushed into Col-3 PR shadow shift register
    //   0x040C: FAB_PROBE     RO: {16'd0, fab_probe_q[15:0]}
    // -------------------------------------------------------------------------
    reg        srst_pbe0, srst_pbe1, srst_gtp, srst_efpga;
    reg        reclaim_miso, glitch_filt_en;
    reg [15:0] uio_src_cfg;
    reg [7:0]  uio_mode_cfg;
    reg [27:0] uo_src_cfg;
    reg [3:0]  pbe0_rx_dp_sel, pbe0_rx_dn_sel, pbe1_rx_dp_sel, pbe1_rx_dn_sel;
    reg [7:0]  sram_part;

    reg        efpga_en;
    reg        efpga_csr_srst;
    reg        csr_pr_commit;
    reg        pr_commit_clr;

    // 32-bit CSR bitstream/PR word serializer
    reg [31:0] csr_shift_buf;
    reg [5:0]  csr_shift_rem;
    reg        csr_shift_is_pr;

    // 1 us tick generator (60 cycles @ 60 MHz) for eFPGA sys_taps
    reg [5:0]  us_cnt;
    wire       global_tick_1us = (us_cnt == 6'd59);

    always @(posedge clk or negedge rst_n_sync) begin
        if (!rst_n_sync) begin
            srst_pbe0        <= 1'b0;
            srst_pbe1        <= 1'b0;
            srst_gtp         <= 1'b0;
            srst_efpga       <= 1'b0;
            reg_fast_load_en <= 1'b0;
            reclaim_miso     <= 1'b0;
            glitch_filt_en   <= 1'b0;
            uio_src_cfg      <= 16'h3210; // pair0=PBE0, pair1=PBE1, pair2=GTP, pair3=eFPGA
            uio_mode_cfg     <= 8'h00;    // Safe Hi-Z on reset!
            uo_src_cfg       <= 28'h3210;
            pbe0_rx_dp_sel   <= 4'd5;     // uio_in[0]
            pbe0_rx_dn_sel   <= 4'd6;     // uio_in[1]
            pbe1_rx_dp_sel   <= 4'd7;     // uio_in[2]
            pbe1_rx_dn_sel   <= 4'd8;     // uio_in[3]
            sram_part        <= 8'd192;
            efpga_en         <= 1'b0;
            efpga_csr_srst   <= 1'b0;
            csr_pr_commit    <= 1'b0;
            pr_commit_clr    <= 1'b1;
            csr_shift_buf    <= 32'd0;
            csr_shift_rem    <= 6'd0;
            csr_shift_is_pr  <= 1'b0;
            us_cnt           <= 6'd0;
        end else begin
            csr_pr_commit <= 1'b0;
            us_cnt        <= global_tick_1us ? 6'd0 : (us_cnt + 6'd1);

            if (csr_shift_rem != 6'd0) begin
                csr_shift_buf <= {csr_shift_buf[30:0], 1'b0};
                csr_shift_rem <= csr_shift_rem - 6'd1;
            end

            if (csr_wr && sel_soc) begin
                case (csr_addr[7:0])
                    8'h04: begin
                        srst_pbe0        <= csr_wdata[0];
                        srst_pbe1        <= csr_wdata[1];
                        srst_gtp         <= csr_wdata[2];
                        srst_efpga       <= csr_wdata[3];
                        reg_fast_load_en <= csr_wdata[4];
                        reclaim_miso     <= csr_wdata[5];
                        glitch_filt_en   <= csr_wdata[6];
                    end
                    8'h0C: begin
                        uio_src_cfg  <= csr_wdata[15:0];
                        uio_mode_cfg <= csr_wdata[23:16];
                    end
                    8'h10: uo_src_cfg <= csr_wdata[27:0];
                    8'h14: begin
                        pbe0_rx_dp_sel <= csr_wdata[3:0];
                        pbe0_rx_dn_sel <= csr_wdata[7:4];
                        pbe1_rx_dp_sel <= csr_wdata[11:8];
                        pbe1_rx_dn_sel <= csr_wdata[15:12];
                    end
                    8'h18: sram_part <= csr_wdata[7:0];
                    default: ;
                endcase
            end

            if (csr_wr && sel_efpga) begin
                case (csr_addr[7:0])
                    8'h00: begin
                        efpga_en       <= csr_wdata[0];
                        efpga_csr_srst <= csr_wdata[1];
                        csr_pr_commit  <= csr_wdata[2];
                        pr_commit_clr  <= csr_wdata[3];
                    end
                    8'h04: begin
                        csr_shift_buf   <= csr_wdata;
                        csr_shift_rem   <= 6'd32;
                        csr_shift_is_pr <= 1'b0;
                    end
                    8'h08: begin
                        csr_shift_buf   <= csr_wdata;
                        csr_shift_rem   <= 6'd32;
                        csr_shift_is_pr <= 1'b1;
                    end
                    default: ;
                endcase
            end
        end
    end

    // -------------------------------------------------------------------------
    // SRAM Arbiter + Hard Macro RM_IHPSG13_1P_256x64_c2_bm_bist
    // -------------------------------------------------------------------------
    wire        pbe0_dma_req, pbe0_dma_we, pbe0_dma_gnt, pbe0_dma_rvalid;
    wire [7:0]  pbe0_dma_addr;
    wire [63:0] pbe0_dma_wdata, pbe0_dma_bmask;

    wire        pbe1_dma_req, pbe1_dma_we, pbe1_dma_gnt, pbe1_dma_rvalid;
    wire [7:0]  pbe1_dma_addr;
    wire [63:0] pbe1_dma_wdata, pbe1_dma_bmask;

    wire [3:0]  gtp_sram_req, gtp_sram_gnt, gtp_sram_rvalid;
    wire [7:0]  gtp_sram_addr0, gtp_sram_addr1, gtp_sram_addr2, gtp_sram_addr3;
    wire        sram_men, sram_wen, sram_ren;
    wire [7:0]  sram_addr_w;
    wire [63:0] sram_din_w, sram_bm_w, sram_dout_raw;

    hrpf_sram_arbiter u_sram_arb (
        .clk         (clk),
        .rst_n       (rst_n_sync),
        .pbe0_req    (pbe0_dma_req),
        .pbe0_we     (pbe0_dma_we),
        .pbe0_addr   (pbe0_dma_addr),
        .pbe0_wdata  (pbe0_dma_wdata),
        .pbe0_bmask  (pbe0_dma_bmask),
        .pbe0_gnt    (pbe0_dma_gnt),
        .pbe0_rvalid (pbe0_dma_rvalid),
        .pbe1_req    (pbe1_dma_req),
        .pbe1_we     (pbe1_dma_we),
        .pbe1_addr   (pbe1_dma_addr),
        .pbe1_wdata  (pbe1_dma_wdata),
        .pbe1_bmask  (pbe1_dma_bmask),
        .pbe1_gnt    (pbe1_dma_gnt),
        .pbe1_rvalid (pbe1_dma_rvalid),
        .gtp_req     (gtp_sram_req),
        .gtp_addr0   (gtp_sram_addr0),
        .gtp_addr1   (gtp_sram_addr1),
        .gtp_addr2   (gtp_sram_addr2),
        .gtp_addr3   (gtp_sram_addr3),
        .gtp_gnt     (gtp_sram_gnt),
        .gtp_rvalid  (gtp_sram_rvalid),
        .host_req    (host_sram_req),
        .host_we     (host_sram_we),
        .host_addr   (host_sram_addr),
        .host_wdata  (host_sram_wdata),
        .host_bmask  (host_sram_bmask),
        .host_gnt    (host_sram_gnt),
        .host_rvalid (host_sram_rvalid),
        .sram_rdata_q(sram_rdata_q),
        .sram_men    (sram_men),
        .sram_wen    (sram_wen),
        .sram_ren    (sram_ren),
        .sram_addr_out(sram_addr_w),
        .sram_din_out(sram_din_w),
        .sram_bm_out (sram_bm_w),
        .sram_dout_raw(sram_dout_raw)
    );

    // Top-level Hard IHP SG13G2 256x64 Single-Port SRAM Macro
    // Instance name "u_sram" matches src/config.json MACROS & PDN_MACRO_CONNECTIONS
    RM_IHPSG13_1P_256x64_c2_bm_bist u_sram (
        .A_CLK      (clk),
        .A_MEN      (sram_men),
        .A_WEN      (sram_wen),
        .A_REN      (sram_ren),
        .A_ADDR     (sram_addr_w),
        .A_DIN      (sram_din_w),
        .A_DLY      (1'b1),      // Mandatory tie-high per IHP PDK assertion
        .A_DOUT     (sram_dout_raw),
        .A_BM       (sram_bm_w),
        .A_BIST_CLK (1'b0),
        .A_BIST_EN  (1'b0),
        .A_BIST_MEN (1'b0),
        .A_BIST_WEN (1'b0),
        .A_BIST_REN (1'b0),
        .A_BIST_ADDR(8'd0),
        .A_BIST_DIN (64'd0),
        .A_BIST_BM  (64'd0)
    );

    // -------------------------------------------------------------------------
    // Hard Protocol Datapath: PBE0 & PBE1
    // -------------------------------------------------------------------------
    wire [31:0] pbe0_csr_rdata, pbe1_csr_rdata;
    wire        pbe0_cmd_valid, pbe1_cmd_valid;
    wire [3:0]  pbe0_cmd_op, pbe1_cmd_op;
    wire [11:0] pbe0_cmd_arg, pbe1_cmd_arg;
    wire        pbe0_tx_oe, pbe0_tx_dp, pbe0_tx_dn;
    wire        pbe1_tx_oe, pbe1_tx_dp, pbe1_tx_dn;
    wire        pbe0_rx_dp, pbe0_rx_dn, pbe1_rx_dp, pbe1_rx_dn;
    wire [5:0]  pbe0_stat, pbe1_stat;
    wire        pbe0_bit_tick, pbe1_bit_tick;
    wire        pbe0_eop, pbe1_eop;
    wire [7:0]  pbe0_taps, pbe1_taps;
    wire [3:0]  efpga_hpd_ctl;

    hrpf_pbe u_pbe0 (
        .clk          (clk),
        .rst_n        (rst_n_sync),
        .srst         (srst_pbe0),
        .csr_wr       (csr_wr && sel_pbe0),
        .csr_rd       (csr_rd && sel_pbe0),
        .csr_addr     (csr_addr[7:0]),
        .csr_wdata    (csr_wdata),
        .csr_rdata    (pbe0_csr_rdata),
        .gtp_cmd_valid(pbe0_cmd_valid),
        .gtp_cmd_op   (pbe0_cmd_op),
        .gtp_cmd_arg  (pbe0_cmd_arg),
        .efpga_ctl    (efpga_hpd_ctl[1:0]),
        .dma_req      (pbe0_dma_req),
        .dma_we       (pbe0_dma_we),
        .dma_addr     (pbe0_dma_addr),
        .dma_wdata    (pbe0_dma_wdata),
        .dma_bmask    (pbe0_dma_bmask),
        .dma_gnt      (pbe0_dma_gnt),
        .dma_rvalid   (pbe0_dma_rvalid),
        .dma_rdata    (sram_rdata_q),
        .tx_oe        (pbe0_tx_oe),
        .tx_dp        (pbe0_tx_dp),
        .tx_dn        (pbe0_tx_dn),
        .rx_dp        (pbe0_rx_dp),
        .rx_dn        (pbe0_rx_dn),
        .stat_tx_done (pbe0_stat[0]),
        .stat_rx_done (pbe0_stat[1]),
        .stat_tx_empty(pbe0_stat[2]),
        .stat_rx_avail(pbe0_stat[3]),
        .stat_crc_ok  (pbe0_stat[4]),
        .stat_err     (pbe0_stat[5]),
        .tx_bit_tick  (pbe0_bit_tick),
        .rx_eop_flag  (pbe0_eop),
        .efpga_taps   (pbe0_taps)
    );

    hrpf_pbe u_pbe1 (
        .clk          (clk),
        .rst_n        (rst_n_sync),
        .srst         (srst_pbe1),
        .csr_wr       (csr_wr && sel_pbe1),
        .csr_rd       (csr_rd && sel_pbe1),
        .csr_addr     (csr_addr[7:0]),
        .csr_wdata    (csr_wdata),
        .csr_rdata    (pbe1_csr_rdata),
        .gtp_cmd_valid(pbe1_cmd_valid),
        .gtp_cmd_op   (pbe1_cmd_op),
        .gtp_cmd_arg  (pbe1_cmd_arg),
        .efpga_ctl    (efpga_hpd_ctl[3:2]),
        .dma_req      (pbe1_dma_req),
        .dma_we       (pbe1_dma_we),
        .dma_addr     (pbe1_dma_addr),
        .dma_wdata    (pbe1_dma_wdata),
        .dma_bmask    (pbe1_dma_bmask),
        .dma_gnt      (pbe1_dma_gnt),
        .dma_rvalid   (pbe1_dma_rvalid),
        .dma_rdata    (sram_rdata_q),
        .tx_oe        (pbe1_tx_oe),
        .tx_dp        (pbe1_tx_dp),
        .tx_dn        (pbe1_tx_dn),
        .rx_dp        (pbe1_rx_dp),
        .rx_dn        (pbe1_rx_dn),
        .stat_tx_done (pbe1_stat[0]),
        .stat_rx_done (pbe1_stat[1]),
        .stat_tx_empty(pbe1_stat[2]),
        .stat_rx_avail(pbe1_stat[3]),
        .stat_crc_ok  (pbe1_stat[4]),
        .stat_err     (pbe1_stat[5]),
        .tx_bit_tick  (pbe1_bit_tick),
        .rx_eop_flag  (pbe1_eop),
        .efpga_taps   (pbe1_taps)
    );

    // -------------------------------------------------------------------------
    // Graph / Token Control Plane (GTP)
    // -------------------------------------------------------------------------
    wire [31:0] gtp_csr_rdata;
    wire [7:0]  gtp_pin_val;
    wire        gtp_pin_edge_any;
    wire [3:0]  efpga_cond;
    wire [5:0]  gtp_pin_out;
    wire [3:0]  gtp_efpga_act;
    wire        gtp_pr_commit;
    wire        tok_match_any;
    wire [3:0]  walker_irq;

    hrpf_gtp u_gtp (
        .clk            (clk),
        .rst_n          (rst_n_sync),
        .srst           (srst_gtp),
        .csr_wr         (csr_wr && sel_gtp),
        .csr_addr       (csr_addr[7:0]),
        .csr_wdata      (csr_wdata),
        .csr_rdata      (gtp_csr_rdata),
        .sram_req       (gtp_sram_req),
        .sram_addr0     (gtp_sram_addr0),
        .sram_addr1     (gtp_sram_addr1),
        .sram_addr2     (gtp_sram_addr2),
        .sram_addr3     (gtp_sram_addr3),
        .sram_gnt       (gtp_sram_gnt),
        .sram_rvalid    (gtp_sram_rvalid),
        .sram_rdata     (sram_rdata_q),
        .pin_val        (gtp_pin_val),
        .pin_edge_any   (gtp_pin_edge_any),
        .pbe0_stat      (pbe0_stat),
        .pbe1_stat      (pbe1_stat),
        .pbe0_bit_tick  (pbe0_bit_tick),
        .pbe1_bit_tick  (pbe1_bit_tick),
        .efpga_cond     (efpga_cond),
        .pbe0_cmd_valid (pbe0_cmd_valid),
        .pbe0_cmd_op    (pbe0_cmd_op),
        .pbe0_cmd_arg   (pbe0_cmd_arg),
        .pbe1_cmd_valid (pbe1_cmd_valid),
        .pbe1_cmd_op    (pbe1_cmd_op),
        .pbe1_cmd_arg   (pbe1_cmd_arg),
        .gtp_pin_out    (gtp_pin_out),
        .efpga_act      (gtp_efpga_act),
        .pr_commit_pulse(gtp_pr_commit),
        .tok_match_any  (tok_match_any),
        .walker_irq     (walker_irq)
    );

    // -------------------------------------------------------------------------
    // Embedded FPGA Fabric (4x4 Acyclic-DAG + Col-3 PR)
    // -------------------------------------------------------------------------
    wire [12:0] proto_in_sync;
    wire [3:0]  efpga_pin_out;
    wire [15:0] fab_probe_q;

    // 32-Signal System Tap Bus (strictly registered sources -> zero external comb loop!)
    wire [31:0] efpga_sys_taps = {
        pbe1_eop,
        pbe0_eop,
        global_tick_1us,
        tok_match_any,
        gtp_efpga_act,
        pbe1_taps,
        pbe0_taps,
        proto_in_sync[7:0]
    };

    wire eff_cfg_shift_en  = spi_efpga_shift_en || ((csr_shift_rem != 6'd0) && !csr_shift_is_pr);
    wire eff_cfg_shift_bit = spi_efpga_shift_en ? spi_efpga_shift_bit : csr_shift_buf[31];
    wire eff_pr_shift_en   = spi_pr_shift_en || ((csr_shift_rem != 6'd0) && csr_shift_is_pr);
    wire eff_pr_shift_bit  = spi_pr_shift_en ? spi_pr_shift_bit : csr_shift_buf[31];

    hrpf_efpga u_efpga (
        .clk          (clk),
        .rst_n        (rst_n_sync),
        .efpga_en     (efpga_en),
        .efpga_srst   (srst_efpga || efpga_csr_srst),
        .cfg_shift_en (eff_cfg_shift_en),
        .cfg_shift_bit(eff_cfg_shift_bit),
        .pr_shift_en  (eff_pr_shift_en),
        .pr_shift_bit (eff_pr_shift_bit),
        .pr_commit    (csr_pr_commit || gtp_pr_commit),
        .pr_commit_clr(pr_commit_clr),
        .sys_taps     (efpga_sys_taps),
        .efpga_cond   (efpga_cond),
        .efpga_pin    (efpga_pin_out),
        .efpga_hpd_ctl(efpga_hpd_ctl),
        .fab_probe_q  (fab_probe_q)
    );

    // -------------------------------------------------------------------------
    // Programmable 24-Pin Tiny Tapeout Pin Mux
    // -------------------------------------------------------------------------
    hrpf_pinmux u_pinmux (
        .clk             (clk),
        .rst_n           (rst_n_sync),
        .ui_proto_in     (ui_in[4:0]),
        .uio_in          (uio_in),
        .uo_proto_out    (uo_out[6:0]),
        .uio_out         (uio_out),
        .uio_oe          (uio_oe),
        .host_cs_n       (ui_in[7]),
        .host_miso       (host_miso),
        .reclaim_miso    (reclaim_miso),
        .uo_out7         (uo_out[7]),
        .glitch_filt_en  (glitch_filt_en),
        .uio_src_cfg     (uio_src_cfg),
        .uio_mode_cfg    (uio_mode_cfg),
        .uo_src_cfg      (uo_src_cfg),
        .pbe0_rx_dp_sel  (pbe0_rx_dp_sel),
        .pbe0_rx_dn_sel  (pbe0_rx_dn_sel),
        .pbe1_rx_dp_sel  (pbe1_rx_dp_sel),
        .pbe1_rx_dn_sel  (pbe1_rx_dn_sel),
        .pbe0_tx_oe      (pbe0_tx_oe),
        .pbe0_tx_dp      (pbe0_tx_dp),
        .pbe0_tx_dn      (pbe0_tx_dn),
        .pbe1_tx_oe      (pbe1_tx_oe),
        .pbe1_tx_dp      (pbe1_tx_dp),
        .pbe1_tx_dn      (pbe1_tx_dn),
        .gtp_pin_out     (gtp_pin_out),
        .efpga_pin_out   (efpga_pin_out),
        .proto_in_sync   (proto_in_sync),
        .pbe0_rx_dp      (pbe0_rx_dp),
        .pbe0_rx_dn      (pbe0_rx_dn),
        .pbe1_rx_dp      (pbe1_rx_dp),
        .pbe1_rx_dn      (pbe1_rx_dn),
        .gtp_pin_val     (gtp_pin_val),
        .gtp_pin_edge_any(gtp_pin_edge_any)
    );

    // -------------------------------------------------------------------------
    // Unified CSR Readback Mux
    // -------------------------------------------------------------------------
    always @(*) begin
        csr_rdata = 32'd0;
        if (sel_soc) begin
            case (csr_addr[7:0])
                8'h00: csr_rdata = `HRPF_CHIP_ID;
                8'h04: csr_rdata = {25'd0, glitch_filt_en, reclaim_miso, reg_fast_load_en,
                                    srst_efpga, srst_gtp, srst_pbe1, srst_pbe0};
                8'h08: csr_rdata = {28'd0, walker_irq};
                8'h0C: csr_rdata = {8'd0, uio_mode_cfg, uio_src_cfg};
                8'h10: csr_rdata = {4'd0, uo_src_cfg};
                8'h14: csr_rdata = {16'd0, pbe1_rx_dn_sel, pbe1_rx_dp_sel, pbe0_rx_dn_sel, pbe0_rx_dp_sel};
                8'h18: csr_rdata = {24'd0, sram_part};
                default: csr_rdata = 32'd0;
            endcase
        end else if (sel_pbe0) begin
            csr_rdata = pbe0_csr_rdata;
        end else if (sel_pbe1) begin
            csr_rdata = pbe1_csr_rdata;
        end else if (sel_gtp) begin
            csr_rdata = gtp_csr_rdata;
        end else if (sel_efpga) begin
            case (csr_addr[7:0])
                8'h00: csr_rdata = {28'd0, pr_commit_clr, 1'b0, efpga_csr_srst, efpga_en};
                8'h0C: csr_rdata = {16'd0, fab_probe_q};
                default: csr_rdata = 32'd0;
            endcase
        end
    end

endmodule

`default_nettype wire
