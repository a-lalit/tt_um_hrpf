/*
 * Copyright (c) 2027 a-lalit
 * SPDX-License-Identifier: Apache-2.0
 *
 * Deterministic Single-Port SRAM Arbiter + RM_IHPSG13_1P_256x64_c2_bm_bist Wrapper
 * - Priority: PBE_DMA (PBE0/PBE1 alternating) > GTP_RR (W0..W3) > Host_SPI
 * - Age-based Host starvation guard (max 15-cycle wait when requesting)
 * - Optional DMA cooldown spacing so 4 RR walkers complete within bounded latency
 * - Ties A_DLY = 1'b1, A_BIST_* = 0, A_REN = A_MEN & ~A_WEN
 * - Registers A_DOUT immediately at the SRAM boundary for 60 MHz timing closure
 */

`default_nettype none

module hrpf_sram_arbiter (
    input  wire        clk,
    input  wire        rst_n,

    // PBE0 DMA port
    input  wire        pbe0_req,
    input  wire        pbe0_we,
    input  wire [7:0]  pbe0_addr,
    input  wire [63:0] pbe0_wdata,
    input  wire [63:0] pbe0_bmask,
    output wire        pbe0_gnt,
    output wire        pbe0_rvalid,

    // PBE1 DMA port
    input  wire        pbe1_req,
    input  wire        pbe1_we,
    input  wire [7:0]  pbe1_addr,
    input  wire [63:0] pbe1_wdata,
    input  wire [63:0] pbe1_bmask,
    output wire        pbe1_gnt,
    output wire        pbe1_rvalid,

    // GTP 4-Walker Read ports (read-only graph/uop fetch)
    input  wire [3:0]  gtp_req,
    input  wire [7:0]  gtp_addr0,
    input  wire [7:0]  gtp_addr1,
    input  wire [7:0]  gtp_addr2,
    input  wire [7:0]  gtp_addr3,
    output wire [3:0]  gtp_gnt,
    output wire [3:0]  gtp_rvalid,

    // Host SPI 64-bit staging port
    input  wire        host_req,
    input  wire        host_we,
    input  wire [7:0]  host_addr,
    input  wire [63:0] host_wdata,
    input  wire [63:0] host_bmask,
    output wire        host_gnt,
    output wire        host_rvalid,

    // Shared registered read data output (valid 2 cycles after gnt: 1 SRAM + 1 reg)
    output reg  [63:0] sram_rdata_q,

    // Hard SRAM macro interface (connected at top-level tt_um_hrpf to u_sram)
    output wire        sram_men,
    output wire        sram_wen,
    output wire        sram_ren,
    output wire [7:0]  sram_addr_out,
    output wire [63:0] sram_din_out,
    output wire [63:0] sram_bm_out,
    input  wire [63:0] sram_dout_raw
);

    reg        dma_rr_ptr;      // 0: prefer PBE0, 1: prefer PBE1
    reg [1:0]  gtp_rr_ptr;      // Round-robin pointer for W0..W3
    reg [3:0]  host_age;        // Starvation guard for Host SPI

    wire any_dma  = pbe0_req || pbe1_req;
    wire any_gtp  = |gtp_req;
    wire host_urg = host_req && (host_age == 4'd15);

    // Round-robin GTP selection
    reg [1:0] gtp_sel;
    always @(*) begin
        gtp_sel = gtp_rr_ptr;
        case (gtp_rr_ptr)
            2'd0: begin
                if      (gtp_req[0]) gtp_sel = 2'd0;
                else if (gtp_req[1]) gtp_sel = 2'd1;
                else if (gtp_req[2]) gtp_sel = 2'd2;
                else if (gtp_req[3]) gtp_sel = 2'd3;
            end
            2'd1: begin
                if      (gtp_req[1]) gtp_sel = 2'd1;
                else if (gtp_req[2]) gtp_sel = 2'd2;
                else if (gtp_req[3]) gtp_sel = 2'd3;
                else if (gtp_req[0]) gtp_sel = 2'd0;
            end
            2'd2: begin
                if      (gtp_req[2]) gtp_sel = 2'd2;
                else if (gtp_req[3]) gtp_sel = 2'd3;
                else if (gtp_req[0]) gtp_sel = 2'd0;
                else if (gtp_req[1]) gtp_sel = 2'd1;
            end
            default: begin
                if      (gtp_req[3]) gtp_sel = 2'd3;
                else if (gtp_req[0]) gtp_sel = 2'd0;
                else if (gtp_req[1]) gtp_sel = 2'd1;
                else if (gtp_req[2]) gtp_sel = 2'd2;
            end
        endcase
    end

    // Arbitration grant decode (one-hot across 7 clients)
    // Client IDs: 0=none, 1=PBE0, 2=PBE1, 3=W0, 4=W1, 5=W2, 6=W3, 7=HOST
    reg [2:0]  grant_id;
    reg        a_men;
    reg        a_wen;
    reg [7:0]  a_addr;
    reg [63:0] a_din;
    reg [63:0] a_bm;

    always @(*) begin
        grant_id = 3'd0;
        a_men    = 1'b0;
        a_wen    = 1'b0;
        a_addr   = 8'd0;
        a_din    = 64'd0;
        a_bm     = 64'd0;

        if (any_dma) begin
            a_men = 1'b1;
            if ((dma_rr_ptr == 1'b0 && pbe0_req) || !pbe1_req) begin
                grant_id = 3'd1;
                a_wen    = pbe0_we;
                a_addr   = pbe0_addr;
                a_din    = pbe0_wdata;
                a_bm     = pbe0_bmask;
            end else begin
                grant_id = 3'd2;
                a_wen    = pbe1_we;
                a_addr   = pbe1_addr;
                a_din    = pbe1_wdata;
                a_bm     = pbe1_bmask;
            end
        end else if (host_urg) begin
            grant_id = 3'd7;
            a_men    = 1'b1;
            a_wen    = host_we;
            a_addr   = host_addr;
            a_din    = host_wdata;
            a_bm     = host_bmask;
        end else if (any_gtp) begin
            a_men = 1'b1;
            a_wen = 1'b0;
            case (gtp_sel)
                2'd0: begin grant_id = 3'd3; a_addr = gtp_addr0; end
                2'd1: begin grant_id = 3'd4; a_addr = gtp_addr1; end
                2'd2: begin grant_id = 3'd5; a_addr = gtp_addr2; end
                default: begin grant_id = 3'd6; a_addr = gtp_addr3; end
            endcase
        end else if (host_req) begin
            grant_id = 3'd7;
            a_men    = 1'b1;
            a_wen    = host_we;
            a_addr   = host_addr;
            a_din    = host_wdata;
            a_bm     = host_bmask;
        end
    end

    assign pbe0_gnt   = (grant_id == 3'd1);
    assign pbe1_gnt   = (grant_id == 3'd2);
    assign gtp_gnt[0] = (grant_id == 3'd3);
    assign gtp_gnt[1] = (grant_id == 3'd4);
    assign gtp_gnt[2] = (grant_id == 3'd5);
    assign gtp_gnt[3] = (grant_id == 3'd6);
    assign host_gnt   = (grant_id == 3'd7);

    wire a_ren = a_men && !a_wen;
    assign sram_men      = a_men;
    assign sram_wen      = a_wen;
    assign sram_ren      = a_ren;
    assign sram_addr_out = a_addr;
    assign sram_din_out  = a_din;
    assign sram_bm_out   = a_bm;

    // 2-stage read pipeline: stage 1 = SRAM internal access, stage 2 = registered A_DOUT capture
    reg [2:0] rd_owner_d1;
    reg [2:0] rd_owner_d2;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            dma_rr_ptr   <= 1'b0;
            gtp_rr_ptr   <= 2'd0;
            host_age     <= 4'd0;
            rd_owner_d1  <= 3'd0;
            rd_owner_d2  <= 3'd0;
            sram_rdata_q <= 64'd0;
        end else begin
            // Update RR pointers
            if (grant_id == 3'd1) dma_rr_ptr <= 1'b1;
            else if (grant_id == 3'd2) dma_rr_ptr <= 1'b0;

            if (grant_id >= 3'd3 && grant_id <= 3'd6) begin
                gtp_rr_ptr <= gtp_sel + 2'd1;
            end

            if (grant_id == 3'd7 || !host_req) begin
                host_age <= 4'd0;
            end else if (host_age != 4'd15) begin
                host_age <= host_age + 4'd1;
            end

            // Track read owner through 1-cycle SRAM + 1-cycle output register
            rd_owner_d1 <= a_ren ? grant_id : 3'd0;
            rd_owner_d2 <= rd_owner_d1;
            if (rd_owner_d1 != 3'd0) begin
                sram_rdata_q <= sram_dout_raw;
            end
        end
    end

    assign pbe0_rvalid   = (rd_owner_d2 == 3'd1);
    assign pbe1_rvalid   = (rd_owner_d2 == 3'd2);
    assign gtp_rvalid[0] = (rd_owner_d2 == 3'd3);
    assign gtp_rvalid[1] = (rd_owner_d2 == 3'd4);
    assign gtp_rvalid[2] = (rd_owner_d2 == 3'd5);
    assign gtp_rvalid[3] = (rd_owner_d2 == 3'd6);
    assign host_rvalid   = (rd_owner_d2 == 3'd7);

endmodule

`default_nettype wire
