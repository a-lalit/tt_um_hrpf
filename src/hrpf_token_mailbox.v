/*
 * Copyright (c) 2027 a-lalit
 * SPDX-License-Identifier: Apache-2.0
 *
 * 8-Slot Associative Token Mailbox (Area & Routing Optimized for IHP CMOS5L)
 * - Each slot: valid (1b), tag[3:0], src[1:0], payload[15:0], bcast_mask[3:0]
 * - Registered non-bypass semantics: produced tokens visible on next posedge clk
 * - Strict priority W0 > W1 > W2 > W3: at most 1 PRODUCE and 1 CONSUME per cycle
 *   (cuts 4x8x4 combinational crossbar muxes by ~85% for clean 4-metal routing)
 * - Mutual exclusion guaranteed: at most one walker consumes a slot per cycle
 * - Stall-on-full: PRODUCE returns prod_gnt=0 when no free slot available
 * - Tag 4'hF Broadcast/Barrier mode: slot clears only when bcast_mask reaches 4'b0000
 */

`default_nettype none

module hrpf_token_mailbox (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        clear,
    input  wire        bcast_en,
    input  wire [3:0]  barrier_mask,

    // 4-Walker Produce Interface
    input  wire [3:0]  prod_req,
    input  wire [15:0] prod_tag_flat,      // 4 x 4b
    input  wire [63:0] prod_payload_flat,  // 4 x 16b
    output reg  [3:0]  prod_gnt,

    // 4-Walker Consume Interface
    input  wire [3:0]  cons_req,
    input  wire [15:0] cons_tag_flat,      // 4 x 4b
    output reg  [3:0]  cons_gnt,
    output wire [63:0] cons_payload_flat,  // 4 x 16b

    // Combinational match status per walker (for GTP condition matrix)
    output reg  [3:0]  tok_match,
    output wire        tok_full,
    output wire [3:0]  tok_count,

    // Debug / CSR view of slot i
    input  wire [2:0]  dbg_slot_sel,
    output wire [31:0] dbg_slot_view
);

    reg        slot_valid   [0:7];
    reg [3:0]  slot_tag     [0:7];
    reg [1:0]  slot_src     [0:7];
    reg [15:0] slot_payload [0:7];
    reg [3:0]  slot_bmask   [0:7];

    wire [7:0] valid_vec = {
        slot_valid[7], slot_valid[6], slot_valid[5], slot_valid[4],
        slot_valid[3], slot_valid[2], slot_valid[1], slot_valid[0]
    };

    assign tok_full  = &valid_vec;
    assign tok_count = {3'd0, slot_valid[0]} + {3'd0, slot_valid[1]} +
                       {3'd0, slot_valid[2]} + {3'd0, slot_valid[3]} +
                       {3'd0, slot_valid[4]} + {3'd0, slot_valid[5]} +
                       {3'd0, slot_valid[6]} + {3'd0, slot_valid[7]};

    assign dbg_slot_view = {
        slot_valid[dbg_slot_sel],
        3'd0,
        slot_bmask[dbg_slot_sel],
        2'd0,
        slot_src[dbg_slot_sel],
        slot_tag[dbg_slot_sel],
        slot_payload[dbg_slot_sel]
    };

    // Per-walker combinational match check (lightweight 1-bit OR over 8 slots)
    integer mw, ms;
    reg [3:0] mw_tag;
    reg       m_bcast;
    always @(*) begin
        tok_match = 4'd0;
        for (mw = 0; mw < 4; mw = mw + 1) begin
            mw_tag = cons_tag_flat[mw*4 +: 4];
            for (ms = 0; ms < 8; ms = ms + 1) begin
                m_bcast = bcast_en && (slot_tag[ms] == 4'hF);
                if (slot_valid[ms] && (slot_tag[ms] == mw_tag) && (!m_bcast || slot_bmask[ms][mw])) begin
                    tok_match[mw] = 1'b1;
                end
            end
        end
    end

    // Single-port strict-priority CONSUME arbiter (W0 > W1 > W2 > W3)
    wire [3:0] cons_elig = cons_req & tok_match;
    reg        cons_en;
    reg [1:0]  cons_w;
    reg [3:0]  cons_w_tag;
    reg [2:0]  cons_slot;
    reg        cons_found;
    integer    cs;

    always @(*) begin
        cons_en    = |cons_elig;
        cons_w     = cons_elig[0] ? 2'd0 :
                     cons_elig[1] ? 2'd1 :
                     cons_elig[2] ? 2'd2 : 2'd3;
        cons_gnt   = 4'd0;
        if (cons_en) cons_gnt[cons_w] = 1'b1;

        cons_w_tag = cons_tag_flat[cons_w*4 +: 4];
        cons_slot  = 3'd0;
        cons_found = 1'b0;
        for (cs = 0; cs < 8; cs = cs + 1) begin
            if (!cons_found && slot_valid[cs] && (slot_tag[cs] == cons_w_tag) &&
                (!(bcast_en && (slot_tag[cs] == 4'hF)) || slot_bmask[cs][cons_w])) begin
                cons_found = 1'b1;
                cons_slot  = cs[2:0];
            end
        end
    end

    // Shared 16-bit payload read port replicated across all 4 walker lanes (only cons_gnt[w] samples it)
    wire [15:0] cons_payload_shared = cons_en ? slot_payload[cons_slot] : 16'd0;
    assign cons_payload_flat = {4{cons_payload_shared}};

    // Single-port strict-priority PRODUCE arbiter (W0 > W1 > W2 > W3) + first free slot
    reg        free_found;
    reg [2:0]  free_slot;
    integer    fs;
    always @(*) begin
        free_found = 1'b0;
        free_slot  = 3'd0;
        for (fs = 0; fs < 8; fs = fs + 1) begin
            if (!free_found && !slot_valid[fs]) begin
                free_found = 1'b1;
                free_slot  = fs[2:0];
            end
        end
    end

    wire       prod_en = (|prod_req) && free_found;
    wire [1:0] prod_w  = prod_req[0] ? 2'd0 :
                         prod_req[1] ? 2'd1 :
                         prod_req[2] ? 2'd2 : 2'd3;
    always @(*) begin
        prod_gnt = 4'd0;
        if (prod_en) prod_gnt[prod_w] = 1'b1;
    end

    wire [3:0]  prod_tag_sel     = prod_tag_flat[prod_w*4 +: 4];
    wire [15:0] prod_payload_sel = prod_payload_flat[prod_w*16 +: 16];
    wire [3:0]  next_bmask_cons  = slot_bmask[cons_slot] & ~(4'd1 << cons_w);

    integer ss;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (ss = 0; ss < 8; ss = ss + 1) begin
                slot_valid[ss]   <= 1'b0;
                slot_tag[ss]     <= 4'd0;
                slot_src[ss]     <= 2'd0;
                slot_payload[ss] <= 16'd0;
                slot_bmask[ss]   <= 4'd0;
            end
        end else if (clear) begin
            for (ss = 0; ss < 8; ss = ss + 1) begin
                slot_valid[ss]   <= 1'b0;
                slot_tag[ss]     <= 4'd0;
                slot_src[ss]     <= 2'd0;
                slot_payload[ss] <= 16'd0;
                slot_bmask[ss]   <= 4'd0;
            end
        end else begin
            // Apply single winning CONSUME (existing valid slot)
            if (cons_en && cons_found) begin
                if (bcast_en && (slot_tag[cons_slot] == 4'hF)) begin
                    slot_bmask[cons_slot] <= next_bmask_cons;
                    if (next_bmask_cons == 4'd0) begin
                        slot_valid[cons_slot] <= 1'b0;
                    end
                end else begin
                    slot_valid[cons_slot] <= 1'b0;
                end
            end

            // Apply single winning PRODUCE (guaranteed disjoint free slot -> non-bypass)
            if (prod_en) begin
                slot_valid[free_slot]   <= 1'b1;
                slot_tag[free_slot]     <= prod_tag_sel;
                slot_src[free_slot]     <= prod_w;
                slot_payload[free_slot] <= prod_payload_sel;
                slot_bmask[free_slot]   <= (barrier_mask == 4'd0) ? 4'hF : barrier_mask;
            end
        end
    end

endmodule

`default_nettype wire
