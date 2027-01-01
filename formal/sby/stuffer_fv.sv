`default_nettype none

module hrpf_stuffer_fv (
    input wire       clk,
    input wire       rst_n,
    input wire       stuff_en,
    input wire [2:0] stuff_len,
    input wire       stuff_both_pol,
    input wire       data_bit_in
);

    reg f_past_valid = 1'b0;
    always @(posedge clk) f_past_valid <= 1'b1;

    always @(*) begin
        if (!f_past_valid) assume(!rst_n);
        else               assume(rst_n);
        assume(stuff_len >= 3'd1 && stuff_len <= 3'd7);
    end

    // Keep config stable during a frame ($past must be inside clocked block)
    always @(posedge clk) begin
        if (f_past_valid && $past(rst_n)) begin
            assume($stable(stuff_en));
            assume($stable(stuff_len));
            assume($stable(stuff_both_pol));
        end
    end

    wire       stall_osr;
    wire       wire_bit;
    wire [2:0] tx_run_cnt;
    wire       tx_run_bit;

    hrpf_tx_stuffer u_tx (
        .clk           (clk),
        .rst_n         (rst_n),
        .clear         (1'b0),
        .stuff_en      (stuff_en),
        .stuff_len     (stuff_len),
        .stuff_both_pol(stuff_both_pol),
        .step_en       (1'b1),
        .data_bit_in   (data_bit_in),
        .stall_osr     (stall_osr),
        .wire_bit_out  (wire_bit),
        .run_cnt       (tx_run_cnt),
        .run_bit       (tx_run_bit)
    );

    wire       rx_drop;
    wire       rx_stuff_err;
    wire       rx_data_out;
    wire [2:0] rx_run_cnt;
    wire       rx_run_bit;

    hrpf_rx_destuffer u_rx (
        .clk           (clk),
        .rst_n         (rst_n),
        .clear         (1'b0),
        .stuff_en      (stuff_en),
        .stuff_len     (stuff_len),
        .stuff_both_pol(stuff_both_pol),
        .step_en       (1'b1),
        .wire_bit_in   (wire_bit),
        .rx_drop       (rx_drop),
        .rx_stuff_err  (rx_stuff_err),
        .data_bit_out  (rx_data_out),
        .run_cnt       (rx_run_cnt),
        .run_bit       (rx_run_bit)
    );

    always @(posedge clk) begin
        if (f_past_valid && rst_n) begin
            // 1. Run count NEVER exceeds stuff_len
            if (stuff_en) begin
                assert(tx_run_cnt <= stuff_len);
            end
            // 2. Destuffer NEVER flags a stuff error on valid TX output
            assert(!rx_stuff_err);
            // 3. Exact round-trip: rx_drop == stall_osr, and when not dropped, rx_data_out == data_bit_in
            assert(rx_drop == stall_osr);
            if (!rx_drop) begin
                assert(rx_data_out == data_bit_in);
            end
            // 4. TX and RX state machines stay lockstep synchronized
            assert(tx_run_cnt == rx_run_cnt);
            assert(tx_run_bit == rx_run_bit);
        end
    end

endmodule
`default_nettype wire
