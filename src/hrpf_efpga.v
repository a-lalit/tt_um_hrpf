/*
 * Copyright (c) 2027 a-lalit
 * SPDX-License-Identifier: Apache-2.0
 *
 * 4x4 Acyclic-DAG LUT4-FF Embedded FPGA Fabric (eFPGA)
 * - 16 Logic Elements arranged as 4 Columns (C0..C3) x 4 Rows (R0..R3)
 * - Strict left-to-right combinational routing (C0->C1->C2->C3) + global Q[15:0]
 *   -> Formally guaranteed 0 combinational cycles for all 2^684 bitstreams!
 * - Bitstream: 16 x 34b (544b) + 16 x 5b FAB_IN (80b) + 12 x 5b FAB_OUT (60b) = 684 bits
 * - Atomic Column-3 Partial Reconfiguration (PR):
 *   156-bit double-buffered PR_SHADOW (Col 3 LE[12..15] = 136b + FAB_OUT[11:8] = 20b)
 *   Single-cycle atomic PR_COMMIT copies PR_SHADOW -> active Col-3 config + synchronous
 *   clear of Col-3 FFs without perturbing Columns 0..2.
 */

`default_nettype none

module hrpf_efpga (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        efpga_en,
    input  wire        efpga_srst,

    // Full 684-bit serial bitstream loader (shift 1 bit per shift_en when efpga_en==0)
    input  wire        cfg_shift_en,
    input  wire        cfg_shift_bit,

    // 156-bit Column-3 PR shadow loader (usable while efpga_en==1!)
    input  wire        pr_shift_en,
    input  wire        pr_shift_bit,
    input  wire        pr_commit,       // 1-cycle atomic swap pulse (Host or GTP OP=7)
    input  wire        pr_commit_clr,   // 1 = synchronously clear Col-3 FFs on PR_COMMIT

    // 32-signal System Tap Bus
    input  wire [31:0] sys_taps,

    // 12 Fabric Outputs (clamped to 0 when efpga_en==0)
    output wire [3:0]  efpga_cond,      // FAB_OUT[3:0]  -> GTP Condition Matrix
    output wire [3:0]  efpga_pin,       // FAB_OUT[7:4]  -> Global Pin Mux
    output wire [3:0]  efpga_hpd_ctl,   // FAB_OUT[11:8] -> HPD/GTP Control (Col-3 PR!)

    // Live Q[15:0] probe for debug CSR
    output wire [15:0] fab_probe_q
);

    // -------------------------------------------------------------------------
    // Bitstream Storage Layout (684 bits total):
    //   [543:0]   : 16 LEs x 34 bits each (LE i at [i*34 +: 34])
    //               Within each 34b LE slice:
    //                 [15:0]  = LUT4 truth table
    //                 [16]    = FF_BYP (0: registered Q, 1: combinational lut_out)
    //                 [17]    = CE_SEL (0: always enabled, 1: gated by fab_in[15])
    //                 [21:18] = I0_SEL (4b Pool A)
    //                 [25:22] = I1_SEL (4b Pool A)
    //                 [29:26] = I2_SEL (4b Pool B)
    //                 [33:30] = I3_SEL (4b Pool B)
    //               Note: Col 3 = LE[12..15] occupies bits [543:408] (136 bits)
    //   [623:544] : 16 x 5b FAB_IN mux selects (80 bits)
    //   [663:624] : 8 x 5b FAB_OUT[7:0] mux selects (40 bits: [3:0]=LE sel, [4]=en)
    //   [683:664] : 4 x 5b FAB_OUT[11:8] mux selects (20 bits — Col-3 PR!)
    // -------------------------------------------------------------------------

    // Static (Cols 0..2 + FAB_IN + FAB_OUT[7:0]): 528 bits
    reg [407:0] cfg_le_c012;     // LE[0..11] = 12 * 34 = 408 bits
    reg [79:0]  cfg_fab_in;      // 16 * 5 = 80 bits
    reg [39:0]  cfg_fab_out_lo;  // FAB_OUT[7:0] = 8 * 5 = 40 bits

    // Active Col-3 PR region: 156 bits (136b LE[12..15] + 20b FAB_OUT[11:8])
    reg [135:0] cfg_le_c3;
    reg [19:0]  cfg_fab_out_hi;

    // Double-buffered Shadow register for Col-3 PR (156 bits)
    reg [155:0] pr_shadow;

    // Bitstream shifting (MSB-first into full 684b chain when !efpga_en)
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cfg_le_c012    <= 408'd0;
            cfg_fab_in     <= 80'd0;
            cfg_fab_out_lo <= 40'd0;
            cfg_le_c3      <= 136'd0;
            cfg_fab_out_hi <= 20'd0;
            pr_shadow      <= 156'd0;
        end else begin
            // Full bitstream shift (only when fabric disabled)
            if (cfg_shift_en && !efpga_en) begin
                {cfg_fab_out_hi, cfg_fab_out_lo, cfg_fab_in, cfg_le_c3, cfg_le_c012} <=
                    {cfg_fab_out_hi[18:0], cfg_fab_out_lo, cfg_fab_in, cfg_le_c3, cfg_le_c012, cfg_shift_bit};
            end

            // Shadow PR shift (allowed live while efpga_en == 1!)
            if (pr_shift_en) begin
                pr_shadow <= {pr_shadow[154:0], pr_shift_bit};
            end

            // 1-cycle Atomic PR Commit: swaps Col 3 LEs + FAB_OUT[11:8] simultaneously
            if (pr_commit) begin
                cfg_le_c3      <= pr_shadow[135:0];
                cfg_fab_out_hi <= pr_shadow[155:136];
            end
        end
    end

    // -------------------------------------------------------------------------
    // Boundary Input Crossbar: 16 x 32:1 muxes -> fab_in[15:0]
    // -------------------------------------------------------------------------
    wire [15:0] fab_in;
    genvar gi;
    generate
        for (gi = 0; gi < 16; gi = gi + 1) begin : gen_fab_in
            wire [4:0] sel_in = cfg_fab_in[gi*5 +: 5];
            assign fab_in[gi] = sys_taps[sel_in];
        end
    endgenerate

    // -------------------------------------------------------------------------
    // 4x4 Acyclic-DAG Logic Element Array
    // -------------------------------------------------------------------------
    wire [543:0] cfg_le_all = {cfg_le_c3, cfg_le_c012};

    reg  [15:0] ff_q;
    wire [3:0]  c0_comb, c1_comb, c2_comb, c3_comb;
    wire [15:0] le_out;

    // Segmented Dual-Pool Wiring per Column (strictly acyclic per-column wires!)
    wire [15:0] pool_a0 = {ff_q[7:4],   ff_q[3:0],  fab_in[7:0]};
    wire [15:0] pool_b0 = {ff_q[15:12], ff_q[11:8], fab_in[15:8]};

    wire [15:0] pool_a1 = {ff_q[7:4],   c0_comb,    fab_in[7:0]};
    wire [15:0] pool_b1 = {ff_q[15:12], ff_q[11:8], ff_q[3:0], fab_in[11:8]};

    wire [15:0] pool_a2 = {ff_q[11:8],  c1_comb,    c0_comb,   fab_in[3:0]};
    wire [15:0] pool_b2 = {ff_q[15:12], ff_q[7:4],  ff_q[3:0], fab_in[11:8]};

    wire [15:0] pool_a3 = {ff_q[15:12], c2_comb,    c1_comb,   c0_comb};
    wire [15:0] pool_b3 = {ff_q[11:8],  ff_q[7:4],  ff_q[3:0], fab_in[11:8]};

    genvar col, row;
    generate
        for (col = 0; col < 4; col = col + 1) begin : gen_col
            wire [15:0] col_pool_a = (col == 0) ? pool_a0 :
                                     (col == 1) ? pool_a1 :
                                     (col == 2) ? pool_a2 : pool_a3;
            wire [15:0] col_pool_b = (col == 0) ? pool_b0 :
                                     (col == 1) ? pool_b1 :
                                     (col == 2) ? pool_b2 : pool_b3;

            for (row = 0; row < 4; row = row + 1) begin : gen_row
                localparam integer IDX = col * 4 + row;
                wire [33:0] le_cfg = cfg_le_all[IDX*34 +: 34];

                wire [15:0] lut_tt  = le_cfg[15:0];
                wire        ff_byp  = le_cfg[16];
                wire        ce_sel  = le_cfg[17];
                wire [3:0]  sel_i0  = le_cfg[21:18];
                wire [3:0]  sel_i1  = le_cfg[25:22];
                wire [3:0]  sel_i2  = le_cfg[29:26];
                wire [3:0]  sel_i3  = le_cfg[33:30];

                wire in0 = col_pool_a[sel_i0];
                wire in1 = col_pool_a[sel_i1];
                wire in2 = col_pool_b[sel_i2];
                wire in3 = col_pool_b[sel_i3];

                wire lut_y = lut_tt[{in3, in2, in1, in0}];

                if (col == 0) assign c0_comb[row] = lut_y;
                else if (col == 1) assign c1_comb[row] = lut_y;
                else if (col == 2) assign c2_comb[row] = lut_y;
                else assign c3_comb[row] = lut_y;

                assign le_out[IDX] = ff_byp ? lut_y : ff_q[IDX];

                wire le_ce = ce_sel ? fab_in[15] : 1'b1;
                wire col3_clr = (col == 3) && pr_commit && pr_commit_clr;

                always @(posedge clk or negedge rst_n) begin
                    if (!rst_n) begin
                        ff_q[IDX] <= 1'b0;
                    end else if (efpga_srst || !efpga_en || col3_clr) begin
                        ff_q[IDX] <= 1'b0;
                    end else if (le_ce) begin
                        ff_q[IDX] <= lut_y;
                    end
                end
            end
        end
    endgenerate

    assign fab_probe_q = ff_q;

    // -------------------------------------------------------------------------
    // Boundary Output Crossbar: 12 x (16:1 mux + enable)
    // -------------------------------------------------------------------------
    wire [59:0] cfg_fab_out_all = {cfg_fab_out_hi, cfg_fab_out_lo};
    wire [11:0] fab_out_raw;

    genvar go;
    generate
        for (go = 0; go < 12; go = go + 1) begin : gen_fab_out
            wire [4:0] out_cfg = cfg_fab_out_all[go*5 +: 5];
            wire [3:0] le_sel  = out_cfg[3:0];
            wire       out_en  = out_cfg[4];
            assign fab_out_raw[go] = (efpga_en && out_en) ? le_out[le_sel] : 1'b0;
        end
    endgenerate

    assign efpga_cond    = fab_out_raw[3:0];
    assign efpga_pin     = fab_out_raw[7:4];
    assign efpga_hpd_ctl = fab_out_raw[11:8];

endmodule

`default_nettype wire
