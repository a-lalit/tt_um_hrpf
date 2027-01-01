/*
 * Copyright (c) 2027 a-lalit
 * SPDX-License-Identifier: Apache-2.0
 *
 * Programmable 24-Pin Tiny Tapeout Pin Mux
 * - 2-FF input synchronizer + optional 3-tap majority glitch filter on all 13 protocol inputs
 * - 4 bidirectional uio pairs (0,1), (2,3), (4,5), (6,7) supporting:
 *     00: HiZ, 01: Push-Pull, 10: Open-Drain, 11: Differential + SE0/SE1
 * - All 24 output/OE pins registered on posedge clk for clean I/O timing closure
 * - Safe reset: uio_oe = 8'h00 (all bidirectional pins Hi-Z)
 */

`default_nettype none
`include "hrpf_defs.vh"

module hrpf_pinmux (
    input  wire        clk,
    input  wire        rst_n,

    // Raw Tiny Tapeout external pins
    input  wire [4:0]  ui_proto_in,     // ui_in[4:0]
    input  wire [7:0]  uio_in,
    output reg  [6:0]  uo_proto_out,    // uo_out[6:0]
    output reg  [7:0]  uio_out,
    output reg  [7:0]  uio_oe,

    // Host SPI MISO & reclaim control
    input  wire        host_cs_n,
    input  wire        host_miso,
    input  wire        reclaim_miso,
    output reg         uo_out7,

    // Configuration registers
    input  wire        glitch_filt_en,
    input  wire [15:0] uio_src_cfg,     // 4 pairs x 4b source select
    input  wire [7:0]  uio_mode_cfg,    // 4 pairs x 2b drive mode
    input  wire [27:0] uo_src_cfg,      // 7 outputs x 4b source select
    input  wire [3:0]  pbe0_rx_dp_sel,  // selects from 13 synced inputs
    input  wire [3:0]  pbe0_rx_dn_sel,
    input  wire [3:0]  pbe1_rx_dp_sel,
    input  wire [3:0]  pbe1_rx_dn_sel,

    // Internal protocol TX sources
    input  wire        pbe0_tx_oe,
    input  wire        pbe0_tx_dp,
    input  wire        pbe0_tx_dn,
    input  wire        pbe1_tx_oe,
    input  wire        pbe1_tx_dp,
    input  wire        pbe1_tx_dn,
    input  wire [5:0]  gtp_pin_out,
    input  wire [3:0]  efpga_pin_out,

    // Synchronized / filtered outputs to internal subsystems
    output wire [12:0] proto_in_sync,
    output wire        pbe0_rx_dp,
    output wire        pbe0_rx_dn,
    output wire        pbe1_rx_dp,
    output wire        pbe1_rx_dn,
    output wire [7:0]  gtp_pin_val,
    output wire        gtp_pin_edge_any
);

    // -------------------------------------------------------------------------
    // 2-FF Synchronizer + Optional 3-Tap Majority Glitch Filter (13 inputs)
    // -------------------------------------------------------------------------
    wire [12:0] raw_in = {uio_in, ui_proto_in};
    reg  [12:0] sync1, sync2, tap1, tap2, prev_filt;

    wire [12:0] maj3 = (sync2 & tap1) | (tap1 & tap2) | (sync2 & tap2);
    assign proto_in_sync = glitch_filt_en ? maj3 : sync2;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sync1     <= 13'd0;
            sync2     <= 13'd0;
            tap1      <= 13'd0;
            tap2      <= 13'd0;
            prev_filt <= 13'd0;
        end else begin
            sync1     <= raw_in;
            sync2     <= sync1;
            tap1      <= sync2;
            tap2      <= tap1;
            prev_filt <= proto_in_sync;
        end
    end

    // Safe 4-bit indexing into 13-bit vector (indices 13..15 return 0)
    wire [15:0] padded_in = {3'd0, proto_in_sync};
    assign pbe0_rx_dp = padded_in[pbe0_rx_dp_sel];
    assign pbe0_rx_dn = padded_in[pbe0_rx_dn_sel];
    assign pbe1_rx_dp = padded_in[pbe1_rx_dp_sel];
    assign pbe1_rx_dn = padded_in[pbe1_rx_dn_sel];

    assign gtp_pin_val      = proto_in_sync[7:0];
    assign gtp_pin_edge_any = |(proto_in_sync ^ prev_filt);

    // -------------------------------------------------------------------------
    // Output Muxes for 4 Bidirectional uio Pairs (0,1), (2,3), (4,5), (6,7)
    // Source codes (4b):
    //   0: PBE0 (dp, dn, oe)
    //   1: PBE1 (dp, dn, oe)
    //   2: GTP pin out {gtp[2*p+1], gtp[2*p]}
    //   3: eFPGA pin out {efpga[p], efpga[p]}
    // -------------------------------------------------------------------------
    integer p;
    reg [3:0] p_src;
    reg [1:0] p_mode;
    reg       s_oe, s_dp, s_dn;
    reg [7:0] uio_out_next;
    reg [7:0] uio_oe_next;

    always @(*) begin
        uio_out_next = 8'd0;
        uio_oe_next  = 8'd0;
        for (p = 0; p < 4; p = p + 1) begin
            p_src  = uio_src_cfg[p*4 +: 4];
            p_mode = uio_mode_cfg[p*2 +: 2];
            case (p_src)
                4'd0: begin s_oe = pbe0_tx_oe; s_dp = pbe0_tx_dp; s_dn = pbe0_tx_dn; end
                4'd1: begin s_oe = pbe1_tx_oe; s_dp = pbe1_tx_dp; s_dn = pbe1_tx_dn; end
                4'd2: begin
                    s_oe = 1'b1;
                    s_dp = (p < 3) ? gtp_pin_out[p*2]   : gtp_pin_out[4];
                    s_dn = (p < 3) ? gtp_pin_out[p*2+1] : gtp_pin_out[5];
                end
                4'd3: begin
                    s_oe = 1'b1;
                    s_dp = efpga_pin_out[p];
                    s_dn = ~efpga_pin_out[p];
                end
                default: begin s_oe = 1'b0; s_dp = 1'b0; s_dn = 1'b0; end
            endcase

            case (p_mode)
                `PIN_MODE_HIZ: begin
                    uio_out_next[p*2 +: 2] = 2'b00;
                    uio_oe_next[p*2 +: 2]  = 2'b00;
                end
                `PIN_MODE_PP: begin
                    uio_out_next[p*2]     = s_dp;
                    uio_out_next[p*2 + 1] = s_dn;
                    uio_oe_next[p*2 +: 2] = {s_oe, s_oe};
                end
                `PIN_MODE_OD: begin
                    // Open-Drain: drive 0 when s_dp==0 (oe=1, out=0), release Hi-Z when s_dp==1
                    uio_out_next[p*2]     = 1'b0;
                    uio_out_next[p*2 + 1] = 1'b0;
                    uio_oe_next[p*2]      = s_oe && !s_dp;
                    uio_oe_next[p*2 + 1]  = s_oe && !s_dn;
                end
                `PIN_MODE_DIFF: begin
                    // Differential + SE0/SE1: exact (s_dp, s_dn) driven when s_oe==1
                    uio_out_next[p*2]     = s_dp;
                    uio_out_next[p*2 + 1] = s_dn;
                    uio_oe_next[p*2 +: 2] = {s_oe, s_oe};
                end
            endcase
        end
    end

    // -------------------------------------------------------------------------
    // Dedicated Outputs uo_out[6:0]
    // -------------------------------------------------------------------------
    integer o;
    reg [3:0] o_src;
    reg [6:0] uo_proto_out_next;

    always @(*) begin
        uo_proto_out_next = 7'd0;
        for (o = 0; o < 7; o = o + 1) begin
            o_src = uo_src_cfg[o*4 +: 4];
            case (o_src)
                4'd0: uo_proto_out_next[o] = pbe0_tx_dp;
                4'd1: uo_proto_out_next[o] = pbe0_tx_dn;
                4'd2: uo_proto_out_next[o] = pbe1_tx_dp;
                4'd3: uo_proto_out_next[o] = pbe1_tx_dn;
                4'd4: uo_proto_out_next[o] = efpga_pin_out[0];
                4'd5: uo_proto_out_next[o] = efpga_pin_out[1];
                4'd6: uo_proto_out_next[o] = efpga_pin_out[2];
                4'd7: uo_proto_out_next[o] = efpga_pin_out[3];
                4'd8: uo_proto_out_next[o] = gtp_pin_out[0];
                4'd9: uo_proto_out_next[o] = gtp_pin_out[1];
                4'd10: uo_proto_out_next[o] = gtp_pin_out[2];
                4'd11: uo_proto_out_next[o] = gtp_pin_out[3];
                4'd12: uo_proto_out_next[o] = pbe0_tx_oe;
                4'd13: uo_proto_out_next[o] = pbe1_tx_oe;
                default: uo_proto_out_next[o] = 1'b0;
            endcase
        end
    end

    // Reclaimable uo_out[7]: host_miso when cs_n==0, else efpga_pin_out[3] if reclaim_miso==1
    wire uo_out7_next = (!host_cs_n || !reclaim_miso) ? host_miso : efpga_pin_out[3];

    // Output registers (isolates all 24 output/OE pins from internal combinational logic)
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            uo_proto_out <= 7'd0;
            uio_out      <= 8'd0;
            uio_oe       <= 8'd0;
            uo_out7      <= 1'b0;
        end else begin
            uo_proto_out <= uo_proto_out_next;
            uio_out      <= uio_out_next;
            uio_oe       <= uio_oe_next;
            uo_out7      <= uo_out7_next;
        end
    end

endmodule

`default_nettype wire
