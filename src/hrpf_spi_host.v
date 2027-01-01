/*
 * Copyright (c) 2027 a-lalit
 * SPDX-License-Identifier: Apache-2.0
 *
 * Single-Clock Oversampled SPI Mode-0 Host Interface + Optional 4-Bit FastLoad
 * - Eliminates multi-clock CDC hazards on Tiny Tapeout; sustains 10-15 MHz @ 60 MHz clk
 * - Frame Format:
 *     CMD_WR (0x01): [8b CMD] [16b ADDR] [N x 32b DATA] (auto-increments ADDR by 4)
 *     CMD_RD (0x02): [8b CMD] [16b ADDR] [8b DUMMY] [N x 32b DATA] (auto-increments ADDR by 4)
 *     CMD_EFPGA_LOAD (0x03): [8b CMD] [bitstream bits shifted into eFPGA full chain]
 *     CMD_PR_LOAD    (0x04): [8b CMD] [bitstream bits shifted into eFPGA Col-3 PR shadow]
 * - 4-Bit FastLoad: if fast_load_en==1, shifts 4 bits per rising SCLK from uio_in[3:0]
 *   (MSB-first nibble) for 4x faster configuration (~380 us total).
 */

`default_nettype none
`include "hrpf_defs.vh"

module hrpf_spi_host (
    input  wire        clk,
    input  wire        rst_n,

    // Raw SPI pins (synchronized internally)
    input  wire        spi_cs_n,
    input  wire        spi_sclk,
    input  wire        spi_mosi,
    input  wire [3:0]  fast_nibble_in,  // uio_in[3:0] for 4-bit FastLoad
    input  wire        fast_load_en,
    output reg         spi_miso,

    // Unified 32-bit CSR Bus (addr 0x0000..0x04FF)
    output reg         csr_wr,
    output reg         csr_rd,
    output reg  [15:0] csr_addr,
    output reg  [31:0] csr_wdata,
    input  wire [31:0] csr_rdata,

    // 64-bit SRAM Host Port (addr 0x1000..0x17FF -> rows 0..255, 32-bit masked RW)
    output reg         sram_req,
    output reg         sram_we,
    output reg  [7:0]  sram_addr,
    output reg  [63:0] sram_wdata,
    output reg  [63:0] sram_bmask,
    input  wire        sram_gnt,
    input  wire        sram_rvalid,
    input  wire [63:0] sram_rdata,

    // eFPGA Streaming Bitstream Shift Port
    output reg         efpga_shift_en,
    output reg         efpga_shift_bit,
    output reg         pr_shift_en,
    output reg         pr_shift_bit
);

    // 2-FF Synchronizers for SPI inputs
    reg [2:0] cs_sync;
    reg [2:0] sclk_sync;
    reg [1:0] mosi_sync;
    reg [3:0] nib_sync1, nib_sync2;

    wire cs_active = !cs_sync[2];
    wire sclk_rise = !sclk_sync[2] &&  sclk_sync[1];
    wire sclk_fall =  sclk_sync[2] && !sclk_sync[1];
    wire mosi_bit  = mosi_sync[1];

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cs_sync   <= 3'b111;
            sclk_sync <= 3'b000;
            mosi_sync <= 2'b00;
            nib_sync1 <= 4'd0;
            nib_sync2 <= 4'd0;
        end else begin
            cs_sync   <= {cs_sync[1:0], spi_cs_n};
            sclk_sync <= {sclk_sync[1:0], spi_sclk};
            mosi_sync <= {mosi_sync[0], spi_mosi};
            nib_sync1 <= fast_nibble_in;
            nib_sync2 <= nib_sync1;
        end
    end

    // SPI Frame State Machine
    localparam S_CMD      = 3'd0;
    localparam S_ADDR     = 3'd1;
    localparam S_WR_DATA  = 3'd2;
    localparam S_RD_DUMMY = 3'd3;
    localparam S_RD_DATA  = 3'd4;
    localparam S_EFPGA    = 3'd5;
    localparam S_PR       = 3'd6;

    reg [2:0]  state;
    reg [5:0]  bit_cnt;
    reg [7:0]  cmd_reg;
    reg [15:0] addr_reg;
    reg [31:0] rx_shift;
    reg [31:0] tx_shift;

    // 4-bit FastLoad nibble serializer for eFPGA/PR streaming
    reg [3:0]  nib_buf;
    reg [2:0]  nib_rem;
    reg        nib_is_pr;

    // Pending SRAM read tracking
    reg        sram_rd_pending;
    reg        sram_rd_hi_word;

    wire [31:0] rx_next_1b = {rx_shift[30:0], mosi_bit};
    wire [31:0] rx_next_4b = {rx_shift[27:0], nib_sync2};
    wire [31:0] rx_next    = fast_load_en ? rx_next_4b : rx_next_1b;
    wire [5:0]  step_bits  = fast_load_en ? 6'd4 : 6'd1;

    // Helper: trigger a 32-bit read from CSR or SRAM at `target_addr`
    task automatic start_read(input [15:0] target_addr);
        begin
            if (target_addr[15:12] == 4'h1) begin
                sram_req        <= 1'b1;
                sram_we         <= 1'b0;
                sram_addr       <= target_addr[10:3];
                sram_bmask      <= 64'd0;
                sram_rd_pending <= 1'b1;
                sram_rd_hi_word <= target_addr[2];
            end else begin
                csr_rd   <= 1'b1;
                csr_addr <= target_addr;
                tx_shift <= csr_rdata;
            end
        end
    endtask

    // Capture combinational csr_rdata 1 cycle after csr_rd if needed
    reg csr_rd_d1;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state           <= S_CMD;
            bit_cnt         <= 6'd0;
            cmd_reg         <= 8'd0;
            addr_reg        <= 16'd0;
            rx_shift        <= 32'd0;
            tx_shift        <= 32'd0;
            spi_miso        <= 1'b0;
            csr_wr          <= 1'b0;
            csr_rd          <= 1'b0;
            csr_rd_d1       <= 1'b0;
            csr_addr        <= 16'd0;
            csr_wdata       <= 32'd0;
            sram_req        <= 1'b0;
            sram_we         <= 1'b0;
            sram_addr       <= 8'd0;
            sram_wdata      <= 64'd0;
            sram_bmask      <= 64'd0;
            sram_rd_pending <= 1'b0;
            sram_rd_hi_word <= 1'b0;
            efpga_shift_en  <= 1'b0;
            efpga_shift_bit <= 1'b0;
            pr_shift_en     <= 1'b0;
            pr_shift_bit    <= 1'b0;
            nib_buf         <= 4'd0;
            nib_rem         <= 3'd0;
            nib_is_pr       <= 1'b0;
        end else begin
            csr_wr          <= 1'b0;
            csr_rd          <= 1'b0;
            csr_rd_d1       <= csr_rd;
            efpga_shift_en  <= 1'b0;
            pr_shift_en     <= 1'b0;

            if (sram_req && sram_gnt) begin
                sram_req <= 1'b0;
            end

            if (sram_rvalid && sram_rd_pending) begin
                tx_shift        <= sram_rd_hi_word ? sram_rdata[63:32] : sram_rdata[31:0];
                sram_rd_pending <= 1'b0;
            end

            if (csr_rd_d1) begin
                tx_shift <= csr_rdata;
            end

            // Drain 4-bit FastLoad nibble into 1-bit eFPGA/PR shift chain over 4 core cycles
            if (nib_rem != 3'd0) begin
                if (nib_is_pr) begin
                    pr_shift_en  <= 1'b1;
                    pr_shift_bit <= nib_buf[3];
                end else begin
                    efpga_shift_en  <= 1'b1;
                    efpga_shift_bit <= nib_buf[3];
                end
                nib_buf <= {nib_buf[2:0], 1'b0};
                nib_rem <= nib_rem - 3'd1;
            end

            if (!cs_active) begin
                state           <= S_CMD;
                bit_cnt         <= 6'd0;
                spi_miso        <= 1'b0;
                sram_rd_pending <= 1'b0;
            end else begin
                // Update MISO on falling edge of SCLK (Mode 0)
                if (sclk_fall && (state == S_RD_DATA)) begin
                    spi_miso <= tx_shift[31];
                    tx_shift <= {tx_shift[30:0], 1'b0};
                end

                // Sample MOSI / nibble on rising edge of SCLK
                if (sclk_rise) begin
                    case (state)
                        S_CMD: begin
                            rx_shift <= rx_next;
                            if (bit_cnt + step_bits >= 6'd8) begin
                                cmd_reg <= rx_next[7:0];
                                bit_cnt <= 6'd0;
                                case (rx_next[7:0])
                                    `SPI_CMD_WR, `SPI_CMD_RD: state <= S_ADDR;
                                    `SPI_CMD_EFPGA_LOAD:      state <= S_EFPGA;
                                    `SPI_CMD_PR_LOAD:         state <= S_PR;
                                    default:                  state <= S_CMD;
                                endcase
                            end else begin
                                bit_cnt <= bit_cnt + step_bits;
                            end
                        end

                        S_ADDR: begin
                            rx_shift <= rx_next;
                            if (bit_cnt + step_bits >= 6'd16) begin
                                addr_reg <= rx_next[15:0];
                                bit_cnt  <= 6'd0;
                                if (cmd_reg == `SPI_CMD_WR) begin
                                    state <= S_WR_DATA;
                                end else begin
                                    // Start read immediately; 8 dummy cycles cover SRAM latency
                                    start_read(rx_next[15:0]);
                                    state <= S_RD_DUMMY;
                                end
                            end else begin
                                bit_cnt <= bit_cnt + step_bits;
                            end
                        end

                        S_WR_DATA: begin
                            rx_shift <= rx_next;
                            if (bit_cnt + step_bits >= 6'd32) begin
                                bit_cnt <= 6'd0;
                                if (addr_reg[15:12] == 4'h1) begin
                                    // 32-bit masked write into 64-bit SRAM row
                                    sram_req   <= 1'b1;
                                    sram_we    <= 1'b1;
                                    sram_addr  <= addr_reg[10:3];
                                    sram_wdata <= {rx_next, rx_next};
                                    sram_bmask <= addr_reg[2] ? 64'hFFFF_FFFF_0000_0000 : 64'h0000_0000_FFFF_FFFF;
                                end else begin
                                    csr_wr    <= 1'b1;
                                    csr_addr  <= addr_reg;
                                    csr_wdata <= rx_next;
                                end
                                addr_reg <= addr_reg + 16'd4;
                            end else begin
                                bit_cnt <= bit_cnt + step_bits;
                            end
                        end

                        S_RD_DUMMY: begin
                            if (bit_cnt + step_bits >= 6'd8) begin
                                bit_cnt <= 6'd0;
                                state   <= S_RD_DATA;
                            end else begin
                                bit_cnt <= bit_cnt + step_bits;
                            end
                        end

                        S_RD_DATA: begin
                            if (bit_cnt + 6'd1 >= 6'd32) begin
                                bit_cnt  <= 6'd0;
                                addr_reg <= addr_reg + 16'd4;
                                start_read(addr_reg + 16'd4);
                            end else begin
                                bit_cnt <= bit_cnt + 6'd1;
                            end
                        end

                        S_EFPGA: begin
                            if (fast_load_en) begin
                                nib_buf   <= nib_sync2;
                                nib_rem   <= 3'd4;
                                nib_is_pr <= 1'b0;
                            end else begin
                                efpga_shift_en  <= 1'b1;
                                efpga_shift_bit <= mosi_bit;
                            end
                        end

                        S_PR: begin
                            if (fast_load_en) begin
                                nib_buf   <= nib_sync2;
                                nib_rem   <= 3'd4;
                                nib_is_pr <= 1'b1;
                            end else begin
                                pr_shift_en  <= 1'b1;
                                pr_shift_bit <= mosi_bit;
                            end
                        end

                        default: state <= S_CMD;
                    endcase
                end
            end
        end
    end

endmodule

`default_nettype wire
