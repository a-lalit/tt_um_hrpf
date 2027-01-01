/*
 * Copyright (c) 2027 a-lalit
 * SPDX-License-Identifier: Apache-2.0
 *
 * 16.16 Fractional DPLL-NCO (Zero-Jitter Integer + Fractional Half-Bit Divider)
 * - Hardware-clamped DIV_INT >= 2 to prevent 0/1-cycle underflow/deadlock.
 * - Mode 0: Free-Run
 * - Mode 1: Hard Center-Lock on rx_edge
 * - Mode 2: Saturating Bang-Bang DPLL (underflow/overflow protected)
 */

`default_nettype none

module hrpf_nco (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        en,
    input  wire [15:0] div_int,
    input  wire [15:0] div_frac,
    input  wire [1:0]  dpll_mode,   // 0: Free-run, 1: Hard center-lock, 2: Bang-bang
    input  wire        rx_edge,
    input  wire        sync_reset,
    output reg         half_bit_tick,
    output reg         bit_tick,
    output reg         phase
);

    wire [15:0] eff_div_int = (div_int < 16'd2) ? 16'd2 : div_int;
    wire [15:0] half_period = {1'b0, eff_div_int[15:1]};

    reg [15:0] cnt;
    reg [15:0] frac_acc;

    wire [16:0] frac_sum   = {1'b0, frac_acc} + {1'b0, div_frac};
    wire        frac_carry = frac_sum[16];
    wire [15:0] reload_val = eff_div_int + {15'd0, frac_carry} - 16'd1;

    // Bang-bang step: 1 cycle (safe for all DIV_INT >= 2)
    wire edge_early = (cnt > half_period);
    wire edge_late  = (cnt < half_period);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cnt           <= 16'd1;
            frac_acc      <= 16'd0;
            phase         <= 1'b0;
            half_bit_tick <= 1'b0;
            bit_tick      <= 1'b0;
        end else if (!en || sync_reset) begin
            cnt           <= eff_div_int - 16'd1;
            frac_acc      <= 16'd0;
            phase         <= 1'b0;
            half_bit_tick <= 1'b0;
            bit_tick      <= 1'b0;
        end else begin
            half_bit_tick <= 1'b0;
            bit_tick      <= 1'b0;

            if (cnt == 16'd0) begin
                // Terminal count takes priority so phase never skips/double-toggles
                half_bit_tick <= 1'b1;
                bit_tick      <= phase;
                phase         <= ~phase;
                frac_acc      <= frac_sum[15:0];
                cnt           <= reload_val;
            end else if (rx_edge && (dpll_mode == 2'd1)) begin
                // Hard Center-Lock: sample dead-center of half-bit
                cnt <= (half_period > 16'd0) ? (half_period - 16'd1) : 16'd0;
            end else if (rx_edge && (dpll_mode == 2'd2) && (eff_div_int >= 16'd4)) begin
                // Saturating Bang-Bang DPLL (protected against underflow/overflow)
                if (edge_early) begin
                    // Edge arrived early -> shorten remaining count by 1 (extra -1)
                    cnt <= (cnt >= 16'd2) ? (cnt - 16'd2) : 16'd0;
                end else if (edge_late) begin
                    // Edge arrived late -> lengthen remaining count by 1 (hold cnt)
                    cnt <= cnt;
                end else begin
                    cnt <= cnt - 16'd1;
                end
            end else begin
                cnt <= cnt - 16'd1;
            end
        end
    end

endmodule

`default_nettype wire
