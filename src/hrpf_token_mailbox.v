/*
 * Copyright (c) 2027 a-lalit
 * SPDX-License-Identifier: Apache-2.0
 *
 * 8-Slot Associative Token Mailbox
 * - Each slot: valid (1b), tag[3:0], src[1:0], payload[15:0], bcast_mask[3:0]
 * - Registered non-bypass semantics: produced tokens visible on next posedge clk
 * - Strict priority W0 > W1 > W2 > W3 for both CONSUME and PRODUCE
 * - Mutual exclusion guaranteed: no two walkers consume the same non-broadcast slot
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
    output reg  [63:0] cons_payload_flat,  // 4 x 16b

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

    // Combinational priority-chained CONSUME and PRODUCE allocation (W0 > W1 > W2 > W3)
    reg [7:0] cons_claimed_mask;
    reg [2:0] cons_slot_idx [0:3];
    reg [7:0] prod_alloc_mask;
    reg [2:0] prod_slot_idx [0:3];

    integer w, s;
    reg [3:0] w_tag;
    reg       found;
    reg       is_bcast;

    always @(*) begin
        cons_claimed_mask = 8'd0;
        prod_alloc_mask   = valid_vec; // Existing valid slots cannot be allocated this cycle (non-bypass)
        cons_gnt          = 4'd0;
        prod_gnt          = 4'd0;
        tok_match         = 4'd0;
        cons_payload_flat = 64'd0;

        for (w = 0; w < 4; w = w + 1) begin
            cons_slot_idx[w] = 3'd0;
            prod_slot_idx[w] = 3'd0;
        end

        // 1. Match & Consume arbitration (W0 > W1 > W2 > W3)
        for (w = 0; w < 4; w = w + 1) begin
            w_tag = cons_tag_flat[w*4 +: 4];
            found = 1'b0;
            for (s = 0; s < 8; s = s + 1) begin
                is_bcast = bcast_en && (slot_tag[s] == 4'hF);
                if (!found && slot_valid[s] && (slot_tag[s] == w_tag)) begin
                    if (is_bcast) begin
                        if (slot_bmask[s][w]) begin
                            tok_match[w] = 1'b1;
                            if (cons_req[w]) begin
                                found            = 1'b1;
                                cons_gnt[w]      = 1'b1;
                                cons_slot_idx[w] = s[2:0];
                                cons_payload_flat[w*16 +: 16] = slot_payload[s];
                            end
                        end
                    end else if (!cons_claimed_mask[s]) begin
                        tok_match[w] = 1'b1;
                        if (cons_req[w]) begin
                            found                = 1'b1;
                            cons_gnt[w]          = 1'b1;
                            cons_slot_idx[w]     = s[2:0];
                            cons_claimed_mask[s] = 1'b1;
                            cons_payload_flat[w*16 +: 16] = slot_payload[s];
                        end
                    end
                end
            end
        end

        // 2. Produce free-slot allocation (W0 > W1 > W2 > W3)
        for (w = 0; w < 4; w = w + 1) begin
            found = 1'b0;
            if (prod_req[w]) begin
                for (s = 0; s < 8; s = s + 1) begin
                    if (!found && !prod_alloc_mask[s]) begin
                        found              = 1'b1;
                        prod_gnt[w]        = 1'b1;
                        prod_slot_idx[w]   = s[2:0];
                        prod_alloc_mask[s] = 1'b1;
                    end
                end
            end
        end
    end

    // Synchronous state update
    reg [3:0] next_bmask;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (s = 0; s < 8; s = s + 1) begin
                slot_valid[s]   <= 1'b0;
                slot_tag[s]     <= 4'd0;
                slot_src[s]     <= 2'd0;
                slot_payload[s] <= 16'd0;
                slot_bmask[s]   <= 4'd0;
            end
        end else if (clear) begin
            for (s = 0; s < 8; s = s + 1) begin
                slot_valid[s]   <= 1'b0;
                slot_tag[s]     <= 4'd0;
                slot_src[s]     <= 2'd0;
                slot_payload[s] <= 16'd0;
                slot_bmask[s]   <= 4'd0;
            end
        end else begin
            // Apply consumptions first
            for (s = 0; s < 8; s = s + 1) begin
                if (slot_valid[s]) begin
                    if (bcast_en && (slot_tag[s] == 4'hF)) begin
                        next_bmask = slot_bmask[s];
                        for (w = 0; w < 4; w = w + 1) begin
                            if (cons_gnt[w] && (cons_slot_idx[w] == s[2:0])) begin
                                next_bmask[w] = 1'b0;
                            end
                        end
                        slot_bmask[s] <= next_bmask;
                        if (next_bmask == 4'd0) begin
                            slot_valid[s] <= 1'b0;
                        end
                    end else if (cons_claimed_mask[s]) begin
                        slot_valid[s] <= 1'b0;
                    end
                end
            end

            // Apply productions to previously-free slots
            for (w = 0; w < 4; w = w + 1) begin
                if (prod_gnt[w]) begin
                    slot_valid[prod_slot_idx[w]]   <= 1'b1;
                    slot_tag[prod_slot_idx[w]]     <= prod_tag_flat[w*4 +: 4];
                    slot_src[prod_slot_idx[w]]     <= w[1:0];
                    slot_payload[prod_slot_idx[w]] <= prod_payload_flat[w*16 +: 16];
                    slot_bmask[prod_slot_idx[w]]   <= (barrier_mask == 4'd0) ? 4'hF : barrier_mask;
                end
            end
        end
    end

endmodule

`default_nettype wire
