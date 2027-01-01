/*
 * Copyright (c) 2027 a-lalit
 * SPDX-License-Identifier: Apache-2.0
 *
 * Shared architectural definitions for tt_um_hrpf
 */

`ifndef HRPF_DEFS_VH
`define HRPF_DEFS_VH

// Chip Identification ("HRPF" ASCII)
`define HRPF_CHIP_ID        32'h4852_5046

// SPI Host Commands
`define SPI_CMD_WR          8'h01
`define SPI_CMD_RD          8'h02
`define SPI_CMD_EFPGA_LOAD  8'h03
`define SPI_CMD_PR_LOAD     8'h04

// Address Region Decoding (addr[15:8])
`define REG_SOC_BASE        8'h00
`define REG_PBE0_BASE       8'h01
`define REG_PBE1_BASE       8'h02
`define REG_GTP_BASE        8'h03
`define REG_EFPGA_BASE      8'h04
// SRAM region: addr[15:12] == 4'h1 -> 0x1000..0x17FF (256 rows x 8 bytes = 2048 bytes)

// PBE Special Physical Symbols
`define SYM_DATA            3'd0
`define SYM_SE0             3'd1
`define SYM_SE1             3'd2
`define SYM_HIZ             3'd3
`define SYM_J               3'd4
`define SYM_K               3'd5

// GTP Format 0 OP_CLASS[3:0]
`define GTP_OP_NOP          4'd0
`define GTP_OP_PBE0_CMD     4'd1
`define GTP_OP_PBE1_CMD     4'd2
`define GTP_OP_PIN_OUT      4'd3
`define GTP_OP_EFPGA_ACT    4'd4
`define GTP_OP_UOP_CALL     4'd5
`define GTP_OP_CSR_WR_IMM   4'd6
`define GTP_OP_PR_COMMIT    4'd7
`define GTP_OP_HALT_IRQ     4'd8

// GTP Token Operations TOK_OP[1:0]
`define TOK_OP_NONE         2'b00
`define TOK_OP_PRODUCE      2'b01
`define TOK_OP_CONSUME_WAIT 2'b10
`define TOK_OP_CONSUME_TRY  2'b11

// Micro-Op Opcodes (4-bit)
`define UOP_NOP             4'd0
`define UOP_PBE_CFG         4'd1
`define UOP_PBE_TX_DMA      4'd2
`define UOP_PBE_RX_DMA      4'd3
`define UOP_PBE_SYM         4'd4
`define UOP_WAIT_PBE        4'd5
`define UOP_DELAY_BITS      4'd6
`define UOP_RET             4'd7

// Pin Drive Modes (2-bit)
`define PIN_MODE_HIZ        2'b00
`define PIN_MODE_PP         2'b01
`define PIN_MODE_OD         2'b10
`define PIN_MODE_DIFF       2'b11

`endif
