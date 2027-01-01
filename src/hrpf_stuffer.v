/*
 * Copyright (c) 2027 a-lalit
 * SPDX-License-Identifier: Apache-2.0
 *
 * Polarity-Agnostic Bit Stuffer (TX) & Destuffer (RX)
 * - stuff_len in [1..7] (clamped >= 1 if stuff_en)
 * - stuff_both_pol = 0: ones-only (USB LS: len=6, HDLC: len=5)
 * - stuff_both_pol = 1: both 0s and 1s (CAN 2.0B: len=5; inserted bit counts as run=1)
 */

`default_nettype none

module hrpf_tx_stuffer (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       clear,
    input  wire       stuff_en,
    input  wire [2:0] stuff_len,
    input  wire       stuff_both_pol,
    input  wire       step_en,       // 1-cycle pulse per emitted wire bit
    input  wire       data_bit_in,
    output wire       stall_osr,     // 1 when next emitted bit is a stuff bit
    output wire       wire_bit_out,
    output reg  [2:0] run_cnt,
    output reg        run_bit
);

    wire [2:0] eff_len = (stuff_len == 3'd0) ? 3'd1 : stuff_len;
    wire       trigger = stuff_en && (run_cnt == eff_len) && (stuff_both_pol || (run_bit == 1'b1));

    assign stall_osr    = trigger;
    assign wire_bit_out = trigger ? ~run_bit : data_bit_in;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            run_cnt <= 3'd0;
            run_bit <= 1'b0;
        end else if (clear) begin
            run_cnt <= 3'd0;
            run_bit <= 1'b0;
        end else if (step_en) begin
            if (trigger) begin
                // Emit inverted stuff bit; in CAN (both_pol=1), stuffed bit is run=1 of ~run_bit
                run_bit <= ~run_bit;
                run_cnt <= stuff_both_pol ? 3'd1 : 3'd0;
            end else if (!stuff_en) begin
                run_cnt <= 3'd0;
                run_bit <= data_bit_in;
            end else begin
                if (run_cnt == 3'd0) begin
                    run_bit <= data_bit_in;
                    run_cnt <= (stuff_both_pol || data_bit_in) ? 3'd1 : 3'd0;
                end else if (data_bit_in == run_bit) begin
                    run_cnt <= run_cnt + 3'd1;
                end else begin
                    run_bit <= data_bit_in;
                    run_cnt <= (stuff_both_pol || data_bit_in) ? 3'd1 : 3'd0;
                end
            end
        end
    end

endmodule

module hrpf_rx_destuffer (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       clear,
    input  wire       stuff_en,
    input  wire [2:0] stuff_len,
    input  wire       stuff_both_pol,
    input  wire       step_en,       // 1-cycle pulse per received wire bit
    input  wire       wire_bit_in,
    output wire       rx_drop,       // 1 when wire_bit_in is a valid stuff bit to drop
    output wire       rx_stuff_err,  // 1 when expected stuff bit failed to toggle
    output wire       data_bit_out,
    output reg  [2:0] run_cnt,
    output reg        run_bit
);

    wire [2:0] eff_len = (stuff_len == 3'd0) ? 3'd1 : stuff_len;
    wire       expect_stuff = stuff_en && (run_cnt == eff_len) && (stuff_both_pol || (run_bit == 1'b1));

    assign rx_drop      = expect_stuff && (wire_bit_in == ~run_bit);
    assign rx_stuff_err = expect_stuff && (wire_bit_in == run_bit);
    assign data_bit_out = wire_bit_in;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            run_cnt <= 3'd0;
            run_bit <= 1'b0;
        end else if (clear) begin
            run_cnt <= 3'd0;
            run_bit <= 1'b0;
        end else if (step_en) begin
            if (expect_stuff) begin
                if (wire_bit_in == ~run_bit) begin
                    // Valid stuff bit dropped
                    run_bit <= ~run_bit;
                    run_cnt <= stuff_both_pol ? 3'd1 : 3'd0;
                end else begin
                    // Stuff violation (e.g. HDLC 0x7E flag or CAN error frame)
                    run_cnt <= 3'd0;
                    run_bit <= wire_bit_in;
                end
            end else if (!stuff_en) begin
                run_cnt <= 3'd0;
                run_bit <= wire_bit_in;
            end else begin
                if (run_cnt == 3'd0) begin
                    run_bit <= wire_bit_in;
                    run_cnt <= (stuff_both_pol || wire_bit_in) ? 3'd1 : 3'd0;
                end else if (wire_bit_in == run_bit) begin
                    run_cnt <= run_cnt + 3'd1;
                end else begin
                    run_bit <= wire_bit_in;
                    run_cnt <= (stuff_both_pol || wire_bit_in) ? 3'd1 : 3'd0;
                end
            end
        end
    end

endmodule

`default_nettype wire
