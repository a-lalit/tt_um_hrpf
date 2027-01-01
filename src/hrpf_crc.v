/*
 * Copyright (c) 2027 a-lalit
 * SPDX-License-Identifier: Apache-2.0
 *
 * Unified Left/Right-Aligned 1-32b Programmable CRC / LFSR Engine
 * - LSB-first reflected mode (crc_lsb = 1): poly & init right-aligned [W-1:0]
 *   e.g. USB CRC-5:  poly=32'h00000014, init=32'h0000001F, residue=32'h00000006
 *        USB CRC-16: poly=32'h0000A001, init=32'h0000FFFF, residue=32'h0000B001
 *        Eth CRC-32: poly=32'hEDB88320, init=32'hFFFFFFFF, residue=32'hDEBB20E3
 * - MSB-first mode (crc_lsb = 0): poly & init left-aligned (poly << (32-W))
 *   e.g. CAN CRC-15: poly=32'h8B320000, init=32'h00000000, residue=32'h00000000
 * - Direct inverted CRC shift-out mode (shift_out_en = 1): freezes polynomial
 *   feedback and shifts out (crc_lsb ? crc_reg[0] : crc_reg[31]) ^ crc_inv_out.
 */

`default_nettype none

module hrpf_crc (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        load_init,
    input  wire        step_en,
    input  wire        shift_out_en,
    input  wire        bit_in,
    input  wire        crc_lsb,
    input  wire        crc_inv_out,
    input  wire [31:0] crc_poly,
    input  wire [31:0] crc_init,
    input  wire [31:0] crc_residue,
    output reg  [31:0] crc_reg,
    output wire        crc_out_bit,
    output wire        crc_match
);

    wire fb_lsb = crc_reg[0]  ^ bit_in;
    wire fb_msb = crc_reg[31] ^ bit_in;

    wire [31:0] next_lsb = {1'b0, crc_reg[31:1]} ^ (fb_lsb ? crc_poly : 32'd0);
    wire [31:0] next_msb = {crc_reg[30:0], 1'b0} ^ (fb_msb ? crc_poly : 32'd0);

    assign crc_out_bit = (crc_lsb ? crc_reg[0] : crc_reg[31]) ^ crc_inv_out;
    assign crc_match   = (crc_reg == crc_residue);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            crc_reg <= 32'd0;
        end else if (load_init) begin
            crc_reg <= crc_init;
        end else if (shift_out_en) begin
            // Pure shift with polynomial feedback frozen during TX_APPEND_CRC
            crc_reg <= crc_lsb ? {1'b0, crc_reg[31:1]} : {crc_reg[30:0], 1'b0};
        end else if (step_en) begin
            crc_reg <= crc_lsb ? next_lsb : next_msb;
        end
    end

endmodule

`default_nettype wire
