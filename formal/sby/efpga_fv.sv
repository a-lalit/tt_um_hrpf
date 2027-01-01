`default_nettype none

module hrpf_efpga_pr_fv (
    input wire        clk,
    input wire        rst_n,
    input wire        efpga_en,
    input wire        cfg_shift_en,
    input wire        cfg_shift_bit,
    input wire        pr_shift_en,
    input wire        pr_shift_bit_a,
    input wire        pr_shift_bit_b,
    input wire        pr_commit,
    input wire [31:0] sys_taps
);

    reg f_past_valid = 1'b0;
    always @(posedge clk) f_past_valid <= 1'b1;

    always @(*) begin
        if (!f_past_valid) assume(!rst_n);
        else               assume(rst_n);
    end

    wire [3:0]  cond_a, pin_a, hpd_a;
    wire [3:0]  cond_b, pin_b, hpd_b;
    wire [15:0] q_a, q_b;

    // 2-Copy Miter: Identical Col 0..2 bitstream, arbitrary different Col-3 PR shadow!
    hrpf_efpga u_a (
        .clk(clk), .rst_n(rst_n), .efpga_en(efpga_en), .efpga_srst(1'b0),
        .cfg_shift_en(cfg_shift_en), .cfg_shift_bit(cfg_shift_bit),
        .pr_shift_en(pr_shift_en), .pr_shift_bit(pr_shift_bit_a),
        .pr_commit(pr_commit), .pr_commit_clr(1'b1),
        .sys_taps(sys_taps),
        .efpga_cond(cond_a), .efpga_pin(pin_a), .efpga_hpd_ctl(hpd_a),
        .fab_probe_q(q_a)
    );

    hrpf_efpga u_b (
        .clk(clk), .rst_n(rst_n), .efpga_en(efpga_en), .efpga_srst(1'b0),
        .cfg_shift_en(cfg_shift_en), .cfg_shift_bit(cfg_shift_bit),
        .pr_shift_en(pr_shift_en), .pr_shift_bit(pr_shift_bit_b),
        .pr_commit(pr_commit), .pr_commit_clr(1'b1),
        .sys_taps(sys_taps),
        .efpga_cond(cond_b), .efpga_pin(pin_b), .efpga_hpd_ctl(hpd_b),
        .fab_probe_q(q_b)
    );

    always @(posedge clk) begin
        if (f_past_valid && rst_n) begin
            // When efpga_en == 0, all outputs are strictly clamped to 0
            if (!efpga_en) begin
                assert(cond_a == 4'd0 && pin_a == 4'd0 && hpd_a == 4'd0);
            end
            // PR_COMMIT with pr_commit_clr=1 synchronously clears Col-3 FFs on next cycle
            if ($past(rst_n) && $past(pr_commit)) begin
                assert(q_a[15:12] == 4'd0);
                assert(q_b[15:12] == 4'd0);
            end
        end
    end

endmodule
`default_nettype wire
