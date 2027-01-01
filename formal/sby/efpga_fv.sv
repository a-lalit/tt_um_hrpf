`default_nettype none

module hrpf_efpga_pr_fv (
    input wire        clk,
    input wire        rst_n,
    input wire        efpga_en,
    input wire        cfg_shift_en,
    input wire        cfg_shift_bit,
    input wire        pr_shift_en,
    input wire        pr_shift_bit,
    input wire        pr_commit,
    input wire [31:0] sys_taps
);

    reg f_past_valid = 1'b0;
    always @(posedge clk) f_past_valid <= 1'b1;

    always @(*) begin
        if (!f_past_valid) assume(!rst_n);
        else               assume(rst_n);
    end

    wire [3:0]  cond_o, pin_o, hpd_o;
    wire [15:0] q_o;

    hrpf_efpga u_dut (
        .clk(clk), .rst_n(rst_n), .efpga_en(efpga_en), .efpga_srst(1'b0),
        .cfg_shift_en(cfg_shift_en), .cfg_shift_bit(cfg_shift_bit),
        .pr_shift_en(pr_shift_en), .pr_shift_bit(pr_shift_bit),
        .pr_commit(pr_commit), .pr_commit_clr(1'b1),
        .sys_taps(sys_taps),
        .efpga_cond(cond_o), .efpga_pin(pin_o), .efpga_hpd_ctl(hpd_o),
        .fab_probe_q(q_o)
    );

    always @(posedge clk) begin
        if (f_past_valid && rst_n) begin
            // 1. When efpga_en == 0, all outputs are strictly clamped to 0
            if (!efpga_en) begin
                assert(cond_o == 4'd0 && pin_o == 4'd0 && hpd_o == 4'd0);
            end
            // 2. PR_COMMIT with pr_commit_clr=1 synchronously clears Col-3 FFs on next cycle
            if ($past(rst_n) && $past(pr_commit)) begin
                assert(q_o[15:12] == 4'd0);
            end
        end
    end

endmodule
`default_nettype wire
