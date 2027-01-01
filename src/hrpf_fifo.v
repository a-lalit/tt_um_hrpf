/*
 * Copyright (c) 2027 a-lalit
 * SPDX-License-Identifier: Apache-2.0
 *
 * Parameterizable Synchronous FIFO (Default 16 x 32-bit for HPD TX/RX)
 */

`default_nettype none

module hrpf_fifo #(
    parameter WIDTH = 32,
    parameter DEPTH = 16,
    parameter ADDR_W = 4
) (
    input  wire              clk,
    input  wire              rst_n,
    input  wire              flush,
    input  wire              push,
    input  wire [WIDTH-1:0]  din,
    input  wire              pop,
    output wire [WIDTH-1:0]  dout,
    output wire              full,
    output wire              empty,
    output reg  [ADDR_W:0]   level,
    output wire [ADDR_W:0]   free
);

    reg [WIDTH-1:0] mem [0:DEPTH-1];
    reg [ADDR_W-1:0] wr_ptr;
    reg [ADDR_W-1:0] rd_ptr;

    assign full  = (level == DEPTH[ADDR_W:0]);
    assign empty = (level == {(ADDR_W+1){1'b0}});
    assign free  = DEPTH[ADDR_W:0] - level;
    assign dout  = mem[rd_ptr];

    wire do_push = push && (!full || pop);
    wire do_pop  = pop  && !empty;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wr_ptr <= {ADDR_W{1'b0}};
            rd_ptr <= {ADDR_W{1'b0}};
            level  <= {(ADDR_W+1){1'b0}};
        end else if (flush) begin
            wr_ptr <= {ADDR_W{1'b0}};
            rd_ptr <= {ADDR_W{1'b0}};
            level  <= {(ADDR_W+1){1'b0}};
        end else begin
            if (do_push) begin
                mem[wr_ptr] <= din;
                wr_ptr      <= wr_ptr + {{(ADDR_W-1){1'b0}}, 1'b1};
            end
            if (do_pop) begin
                rd_ptr      <= rd_ptr + {{(ADDR_W-1){1'b0}}, 1'b1};
            end
            case ({do_push, do_pop})
                2'b10:   level <= level + {{ADDR_W{1'b0}}, 1'b1};
                2'b01:   level <= level - {{ADDR_W{1'b0}}, 1'b1};
                default: level <= level;
            endcase
        end
    end

endmodule

`default_nettype wire
