`default_nettype none

module hrpf_mailbox_fv (
    input wire        clk,
    input wire        rst_n,
    input wire        bcast_en,
    input wire [3:0]  barrier_mask,
    input wire [3:0]  prod_req,
    input wire [15:0] prod_tag_flat,
    input wire [63:0] prod_payload_flat,
    input wire [3:0]  cons_req,
    input wire [15:0] cons_tag_flat
);

    reg f_past_valid = 1'b0;
    always @(posedge clk) f_past_valid <= 1'b1;

    always @(*) begin
        if (!f_past_valid) assume(!rst_n);
        else               assume(rst_n);
    end

    wire [3:0]  prod_gnt, cons_gnt, tok_match, tok_count;
    wire [63:0] cons_payload_flat;
    wire        tok_full;
    wire [31:0] dbg_view;

    hrpf_token_mailbox u_dut (
        .clk              (clk),
        .rst_n            (rst_n),
        .clear            (1'b0),
        .bcast_en         (bcast_en),
        .barrier_mask     (barrier_mask),
        .prod_req         (prod_req),
        .prod_tag_flat    (prod_tag_flat),
        .prod_payload_flat(prod_payload_flat),
        .prod_gnt         (prod_gnt),
        .cons_req         (cons_req),
        .cons_tag_flat    (cons_tag_flat),
        .cons_gnt         (cons_gnt),
        .cons_payload_flat(cons_payload_flat),
        .tok_match        (tok_match),
        .tok_full         (tok_full),
        .tok_count        (tok_count),
        .dbg_slot_sel     (3'd0),
        .dbg_slot_view    (dbg_view)
    );

    always @(posedge clk) begin
        if (f_past_valid && rst_n) begin
            // 1. Capacity conservation: count always <= 8
            assert(tok_count <= 4'd8);
            assert(tok_full == (tok_count == 4'd8));
            // 2. When full, no produce request can be granted (stall-on-full)
            if (tok_full) begin
                assert(prod_gnt == 4'd0);
            end
            // 3. Grants only issued to requesting walkers
            assert((prod_gnt & ~prod_req) == 4'd0);
            assert((cons_gnt & ~cons_req) == 4'd0);
            // 4. Priority check: if W0 produces and mailbox not full, W0 always gets granted
            if (prod_req[0] && !tok_full) begin
                assert(prod_gnt[0]);
            end
        end
    end

endmodule
`default_nettype wire
