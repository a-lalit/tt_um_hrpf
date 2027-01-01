/*
 * Copyright (c) 2027 a-lalit
 * SPDX-License-Identifier: Apache-2.0
 *
 * Graph / Token Control Plane (GTP)
 * - 4 Concurrent Hardware Walkers (W0..W3) over shared 64-bit Graph in SRAM[0..191]
 * - Polymorphic 64-bit Node ISA:
 *     Format 0 (node[63]==0): Action + Token + Timer + 2-Way Branch + Fallthrough
 *     Format 1 (node[63]==1): Quick Act + 4-Way Priority Branch (A > B > C > D)
 * - 32-Entry Condition Matrix
 * - 4-Op Micro-Op Sequence Engine (64-bit row from SRAM[192..255] = 4 x 16b uOps)
 * - Integrated 8-Slot Associative Token Mailbox
 */

`default_nettype none
`include "hrpf_defs.vh"

module hrpf_gtp (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        srst,

    // CSR Interface (0x0300..0x03FF)
    input  wire        csr_wr,
    input  wire [7:0]  csr_addr,
    input  wire [31:0] csr_wdata,
    output reg  [31:0] csr_rdata,

    // SRAM Arbiter Read Interface (4 Walkers)
    output wire [3:0]  sram_req,
    output wire [7:0]  sram_addr0,
    output wire [7:0]  sram_addr1,
    output wire [7:0]  sram_addr2,
    output wire [7:0]  sram_addr3,
    input  wire [3:0]  sram_gnt,
    input  wire [3:0]  sram_rvalid,
    input  wire [63:0] sram_rdata,

    // Status Inputs for 32-Entry Condition Matrix
    input  wire [7:0]  pin_val,
    input  wire        pin_edge_any,
    input  wire [5:0]  pbe0_stat,       // {err, crc_ok, rx_avail, tx_empty, rx_done, tx_done}
    input  wire [5:0]  pbe1_stat,
    input  wire        pbe0_bit_tick,
    input  wire        pbe1_bit_tick,
    input  wire [3:0]  efpga_cond,

    // Action Outputs to Subsystems
    output reg         pbe0_cmd_valid,
    output reg  [3:0]  pbe0_cmd_op,
    output reg  [11:0] pbe0_cmd_arg,
    output reg         pbe1_cmd_valid,
    output reg  [3:0]  pbe1_cmd_op,
    output reg  [11:0] pbe1_cmd_arg,
    output reg  [5:0]  gtp_pin_out,
    output reg  [3:0]  efpga_act,
    output reg         pr_commit_pulse,
    output wire        tok_match_any,
    output reg  [3:0]  walker_irq
);

    // -------------------------------------------------------------------------
    // GTP CSR Registers:
    //   0x00: WALKER_RUN   [3:0]=run, [7:4]=step_pulse, [8]=step_mode,
    //                      [9]=tok_bcast_en, [13:10]=barrier_mask, [14]=tok_clear
    //   0x04: W0_PC        [7:0] RW
    //   0x08: W1_PC        [7:0] RW
    //   0x0C: W2_PC        [7:0] RW
    //   0x10: W3_PC        [7:0] RW
    //   0x14: WALKER_STAT  RO: {W3_st[2:0], W2_st[2:0], W1_st[2:0], W0_st[2:0], tok_count[3:0], walker_irq[3:0]}
    //   0x18: W0_RTOK      RO: [15:0]
    //   0x1C: W1_RTOK      RO: [15:0]
    //   0x20: W2_RTOK      RO: [15:0]
    //   0x24: W3_RTOK      RO: [15:0]
    //   0x28: TOK_DBG_SEL  [2:0] RW
    //   0x2C: TOK_DBG_VIEW RO: 32b slot view
    // -------------------------------------------------------------------------
    reg [3:0]  walker_run;
    reg        step_mode;
    reg [3:0]  step_pulse;
    reg        tok_bcast_en;
    reg [3:0]  barrier_mask;
    reg        tok_clear_pulse;
    reg [2:0]  tok_dbg_sel;

    // Per-Walker State
    localparam ST_IDLE       = 3'd0;
    localparam ST_FETCH_REQ  = 3'd1;
    localparam ST_FETCH_WAIT = 3'd2;
    localparam ST_EXEC_OP    = 3'd3;
    localparam ST_UOP_REQ    = 3'd4;
    localparam ST_UOP_WAIT   = 3'd5;
    localparam ST_EXEC_UOP   = 3'd6;
    localparam ST_EVAL_WAIT  = 3'd7;

    reg [2:0]  w_state     [0:3];
    reg [7:0]  w_pc        [0:3];
    reg [63:0] w_node      [0:3];
    reg [63:0] w_uop_buf   [0:3];
    reg [1:0]  w_uop_idx   [0:3];
    reg [5:0]  w_uop_row   [0:3];
    reg [15:0] w_rtok      [0:3];
    reg [9:0]  w_presc_cnt [0:3];
    reg [5:0]  w_tmr_cnt   [0:3];
    reg [2:0]  w_tmr_psel  [0:3];
    reg        w_tmr_exp   [0:3];
    reg [7:0]  w_uop_delay [0:3];

    // Token Mailbox Signals
    reg  [3:0]  mbx_prod_req;
    reg  [15:0] mbx_prod_tag;
    reg  [63:0] mbx_prod_payload;
    wire [3:0]  mbx_prod_gnt;

    reg  [3:0]  mbx_cons_req;
    reg  [15:0] mbx_cons_tag;
    wire [3:0]  mbx_cons_gnt;
    wire [63:0] mbx_cons_payload;

    wire [3:0]  mbx_tok_match;
    wire        mbx_tok_full;
    wire [3:0]  mbx_tok_count;
    wire [31:0] mbx_dbg_view;

    assign tok_match_any = |mbx_tok_match;

    hrpf_token_mailbox u_mailbox (
        .clk              (clk),
        .rst_n            (rst_n && !srst),
        .clear            (tok_clear_pulse),
        .bcast_en         (tok_bcast_en),
        .barrier_mask     (barrier_mask),
        .prod_req         (mbx_prod_req),
        .prod_tag_flat    (mbx_prod_tag),
        .prod_payload_flat(mbx_prod_payload),
        .prod_gnt         (mbx_prod_gnt),
        .cons_req         (mbx_cons_req),
        .cons_tag_flat    (mbx_cons_tag),
        .cons_gnt         (mbx_cons_gnt),
        .cons_payload_flat(mbx_cons_payload),
        .tok_match        (mbx_tok_match),
        .tok_full         (mbx_tok_full),
        .tok_count        (mbx_tok_count),
        .dbg_slot_sel     (tok_dbg_sel),
        .dbg_slot_view    (mbx_dbg_view)
    );

    // SRAM requests from Walkers
    assign sram_req[0] = (w_state[0] == ST_FETCH_REQ) || (w_state[0] == ST_UOP_REQ);
    assign sram_req[1] = (w_state[1] == ST_FETCH_REQ) || (w_state[1] == ST_UOP_REQ);
    assign sram_req[2] = (w_state[2] == ST_FETCH_REQ) || (w_state[2] == ST_UOP_REQ);
    assign sram_req[3] = (w_state[3] == ST_FETCH_REQ) || (w_state[3] == ST_UOP_REQ);

    assign sram_addr0  = (w_state[0] == ST_UOP_REQ) ? (8'd192 + {2'd0, w_uop_row[0]}) : w_pc[0];
    assign sram_addr1  = (w_state[1] == ST_UOP_REQ) ? (8'd192 + {2'd0, w_uop_row[1]}) : w_pc[1];
    assign sram_addr2  = (w_state[2] == ST_UOP_REQ) ? (8'd192 + {2'd0, w_uop_row[2]}) : w_pc[2];
    assign sram_addr3  = (w_state[3] == ST_UOP_REQ) ? (8'd192 + {2'd0, w_uop_row[3]}) : w_pc[3];

    // -------------------------------------------------------------------------
    // 32-Entry Condition Matrix Evaluation (per walker)
    // -------------------------------------------------------------------------
    wire [31:0] cond_vec [0:3];
    genvar gw;
    generate
        for (gw = 0; gw < 4; gw = gw + 1) begin : gen_cond
            wire other_busy = ((gw != 0) && (w_state[0] != ST_IDLE)) ||
                              ((gw != 1) && (w_state[1] != ST_IDLE)) ||
                              ((gw != 2) && (w_state[2] != ST_IDLE)) ||
                              ((gw != 3) && (w_state[3] != ST_IDLE));
            assign cond_vec[gw] = {
                1'b1,                     // 31: ALWAYS
                pin_edge_any,             // 30: PIN_EDGE_ANY
                efpga_cond[3:0],          // 29..26: EFPGA_COND[3:0]
                other_busy,               // 25: WALKER_BUSY_OTHER
                (w_rtok[gw] == 16'd0),    // 24: TOK_EQ_ZERO
                mbx_tok_full,             // 23: TOK_FULL
                mbx_tok_match[gw],        // 22: TOK_MATCH
                pbe1_stat[5:0],           // 21..16: PBE1 status
                pbe0_stat[5:0],           // 15..10: PBE0 status
                w_tmr_exp[gw],            // 9: TIMER_EXP
                pin_val[7:0],             // 8..1: PIN_VAL[7:0]
                1'b0                      // 0: FALSE
            };
        end
    endgenerate

    // Combinational Token Request Wiring
    integer cw;
    reg       fmt_c;
    reg [1:0] tok_op_c;
    reg [3:0] tok_tag_c;
    reg [2:0] act_s_c;

    always @(*) begin
        mbx_prod_req     = 4'd0;
        mbx_prod_tag     = 16'd0;
        mbx_prod_payload = 64'd0;
        mbx_cons_req     = 4'd0;
        mbx_cons_tag     = 16'd0;

        for (cw = 0; cw < 4; cw = cw + 1) begin
            fmt_c     = w_node[cw][63];
            tok_op_c  = w_node[cw][46:45];
            tok_tag_c = w_node[cw][44:41];
            act_s_c   = w_node[cw][62:60];

            // Default tag for match evaluation
            mbx_cons_tag[cw*4 +: 4] = tok_tag_c;

            if (w_state[cw] == ST_EXEC_OP) begin
                if (!fmt_c) begin
                    if (tok_op_c == `TOK_OP_PRODUCE) begin
                        mbx_prod_req[cw]              = 1'b1;
                        mbx_prod_tag[cw*4 +: 4]       = tok_tag_c;
                        mbx_prod_payload[cw*16 +: 16] = w_node[cw][1] ?
                            {10'd0, pbe0_stat} : {4'd0, w_node[cw][58:47]};
                    end else if (tok_op_c == `TOK_OP_CONSUME_TRY) begin
                        mbx_cons_req[cw] = 1'b1;
                    end
                end else if (act_s_c == 3'd3) begin
                    // Format 1 Quick Op TOK_PROD
                    mbx_prod_req[cw]              = 1'b1;
                    mbx_prod_tag[cw*4 +: 4]       = w_node[cw][35:32];
                    mbx_prod_payload[cw*16 +: 16] = {13'd0, w_node[cw][59:57]};
                end
            end else if ((w_state[cw] == ST_EVAL_WAIT) && !fmt_c && (tok_op_c == `TOK_OP_CONSUME_WAIT)) begin
                mbx_cons_req[cw] = 1'b1;
            end
        end
    end

    // Helper function for timer tick based on prescale
    function automatic tick_en_fn(input [2:0] psel, input [9:0] pcnt, input p0_t, input p1_t);
        begin
            case (psel)
                3'd0: tick_en_fn = 1'b1;
                3'd1: tick_en_fn = (pcnt[1:0] == 2'd3);
                3'd2: tick_en_fn = (pcnt[3:0] == 4'd15);
                3'd3: tick_en_fn = (pcnt[5:0] == 6'd63);
                3'd4: tick_en_fn = (pcnt[7:0] == 8'd255);
                3'd5: tick_en_fn = (pcnt[9:0] == 10'd1023);
                3'd6: tick_en_fn = p0_t;
                3'd7: tick_en_fn = p1_t;
            endcase
        end
    endfunction

    // Main Walker Sequential Logic
    integer i;
    reg       n_fmt;
    reg [3:0] n_op_cls;
    reg [11:0] n_op_arg;
    reg [1:0] n_tok_op;
    reg       c0_val, c1_val, ca_val, cb_val, cc_val, cd_val;
    reg [15:0] cur_uop;
    reg [3:0]  u_op;
    reg [11:0] u_arg;
    reg        tmr_tick;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            walker_run      <= 4'd0;
            step_mode       <= 1'b0;
            step_pulse      <= 4'd0;
            tok_bcast_en    <= 1'b0;
            barrier_mask    <= 4'hF;
            tok_clear_pulse <= 1'b0;
            tok_dbg_sel     <= 3'd0;
            pbe0_cmd_valid  <= 1'b0;
            pbe0_cmd_op     <= 4'd0;
            pbe0_cmd_arg    <= 12'd0;
            pbe1_cmd_valid  <= 1'b0;
            pbe1_cmd_op     <= 4'd0;
            pbe1_cmd_arg    <= 12'd0;
            gtp_pin_out     <= 6'd0;
            efpga_act       <= 4'd0;
            pr_commit_pulse <= 1'b0;
            walker_irq      <= 4'd0;
            for (i = 0; i < 4; i = i + 1) begin
                w_state[i]     <= ST_IDLE;
                w_pc[i]        <= 8'd0;
                w_node[i]      <= 64'd0;
                w_uop_buf[i]   <= 64'd0;
                w_uop_idx[i]   <= 2'd0;
                w_uop_row[i]   <= 6'd0;
                w_rtok[i]      <= 16'd0;
                w_presc_cnt[i] <= 10'd0;
                w_tmr_cnt[i]   <= 6'd0;
                w_tmr_psel[i]  <= 3'd0;
                w_tmr_exp[i]   <= 1'b0;
                w_uop_delay[i] <= 8'd0;
            end
        end else if (srst) begin
            walker_run      <= 4'd0;
            pbe0_cmd_valid  <= 1'b0;
            pbe1_cmd_valid  <= 1'b0;
            efpga_act       <= 4'd0;
            pr_commit_pulse <= 1'b0;
            walker_irq      <= 4'd0;
            for (i = 0; i < 4; i = i + 1) begin
                w_state[i] <= ST_IDLE;
                w_pc[i]    <= 8'd0;
            end
        end else begin
            step_pulse      <= 4'd0;
            tok_clear_pulse <= 1'b0;
            pbe0_cmd_valid  <= 1'b0;
            pbe1_cmd_valid  <= 1'b0;
            efpga_act       <= 4'd0;
            pr_commit_pulse <= 1'b0;

            // CSR Writes
            if (csr_wr) begin
                case (csr_addr)
                    8'h00: begin
                        walker_run      <= csr_wdata[3:0];
                        step_pulse      <= csr_wdata[7:4];
                        step_mode       <= csr_wdata[8];
                        tok_bcast_en    <= csr_wdata[9];
                        barrier_mask    <= csr_wdata[13:10];
                        tok_clear_pulse <= csr_wdata[14];
                        if (csr_wdata[15]) walker_irq <= 4'd0;
                    end
                    8'h04: w_pc[0]     <= csr_wdata[7:0];
                    8'h08: w_pc[1]     <= csr_wdata[7:0];
                    8'h0C: w_pc[2]     <= csr_wdata[7:0];
                    8'h10: w_pc[3]     <= csr_wdata[7:0];
                    8'h28: tok_dbg_sel <= csr_wdata[2:0];
                    default: ;
                endcase
            end

            // Execute all 4 walkers concurrently
            for (i = 0; i < 4; i = i + 1) begin
                n_fmt    = w_node[i][63];
                n_op_cls = w_node[i][62:59];
                n_op_arg = w_node[i][58:47];
                n_tok_op = w_node[i][46:45];

                if (!walker_run[i]) begin
                    w_state[i] <= ST_IDLE;
                end else begin
                    case (w_state[i])
                        ST_IDLE: begin
                            if (!step_mode || step_pulse[i]) begin
                                w_state[i] <= ST_FETCH_REQ;
                            end
                        end

                        ST_FETCH_REQ: begin
                            if (sram_gnt[i]) begin
                                w_state[i] <= ST_FETCH_WAIT;
                            end
                        end

                        ST_FETCH_WAIT: begin
                            if (sram_rvalid[i]) begin
                                w_node[i]  <= sram_rdata;
                                w_state[i] <= ST_EXEC_OP;
                            end
                        end

                        ST_EXEC_OP: begin
                            // Stall if PRODUCE could not allocate a mailbox slot
                            if (mbx_prod_req[i] && !mbx_prod_gnt[i]) begin
                                w_state[i] <= ST_EXEC_OP;
                            end else begin
                                if (mbx_cons_gnt[i]) begin
                                    w_rtok[i] <= mbx_cons_payload[i*16 +: 16];
                                end

                                if (!n_fmt) begin
                                    // Format 0
                                    if (w_node[i][0]) walker_irq[i] <= 1'b1;

                                    // Load timer
                                    w_tmr_psel[i]  <= w_node[i][40:38];
                                    w_tmr_cnt[i]   <= w_node[i][37:32];
                                    w_presc_cnt[i] <= 10'd0;
                                    w_tmr_exp[i]   <= (w_node[i][37:32] == 6'd0);

                                    case (n_op_cls)
                                        `GTP_OP_PBE0_CMD: begin
                                            pbe0_cmd_valid <= 1'b1;
                                            pbe0_cmd_op    <= n_op_arg[11:8];
                                            pbe0_cmd_arg   <= {4'd0, n_op_arg[7:0]};
                                            w_state[i]     <= ST_EVAL_WAIT;
                                        end
                                        `GTP_OP_PBE1_CMD: begin
                                            pbe1_cmd_valid <= 1'b1;
                                            pbe1_cmd_op    <= n_op_arg[11:8];
                                            pbe1_cmd_arg   <= {4'd0, n_op_arg[7:0]};
                                            w_state[i]     <= ST_EVAL_WAIT;
                                        end
                                        `GTP_OP_PIN_OUT: begin
                                            // arg[11:6]=mask, arg[5:0]=val
                                            gtp_pin_out <= (gtp_pin_out & ~n_op_arg[11:6]) | (n_op_arg[5:0] & n_op_arg[11:6]);
                                            w_state[i]  <= ST_EVAL_WAIT;
                                        end
                                        `GTP_OP_EFPGA_ACT: begin
                                            efpga_act[i] <= 1'b1;
                                            w_state[i]   <= ST_EVAL_WAIT;
                                        end
                                        `GTP_OP_UOP_CALL: begin
                                            w_uop_row[i] <= n_op_arg[11:6];
                                            w_uop_idx[i] <= 2'd0;
                                            w_state[i]   <= ST_UOP_REQ;
                                        end
                                        `GTP_OP_PR_COMMIT: begin
                                            pr_commit_pulse <= 1'b1;
                                            w_state[i]      <= ST_EVAL_WAIT;
                                        end
                                        `GTP_OP_HALT_IRQ: begin
                                            walker_irq[i] <= 1'b1;
                                            walker_run[i] <= 1'b0;
                                            w_state[i]    <= ST_IDLE;
                                        end
                                        default: w_state[i] <= ST_EVAL_WAIT;
                                    endcase
                                end else begin
                                    // Format 1 Quick Op
                                    case (w_node[i][62:60])
                                        3'd1: begin pbe0_cmd_valid <= 1'b1; pbe0_cmd_op <= {1'b0, w_node[i][59:57]}; pbe0_cmd_arg <= 12'd0; end
                                        3'd2: begin pbe1_cmd_valid <= 1'b1; pbe1_cmd_op <= {1'b0, w_node[i][59:57]}; pbe1_cmd_arg <= 12'd0; end
                                        3'd4: efpga_act[i] <= 1'b1;
                                        3'd5: gtp_pin_out[w_node[i][59:57] % 6] <= ~gtp_pin_out[w_node[i][59:57] % 6];
                                        3'd6: pr_commit_pulse <= 1'b1;
                                        3'd7: walker_irq[i]   <= 1'b1;
                                        default: ;
                                    endcase
                                    if (w_node[i][62:60] != 3'd3) begin
                                        w_tmr_cnt[i]   <= {1'b0, w_node[i][36:32]};
                                        w_presc_cnt[i] <= 10'd0;
                                        w_tmr_exp[i]   <= (w_node[i][36:32] == 5'd0);
                                    end
                                    w_state[i] <= ST_EVAL_WAIT;
                                end
                            end
                        end

                        ST_UOP_REQ: begin
                            if (sram_gnt[i]) begin
                                w_state[i] <= ST_UOP_WAIT;
                            end
                        end

                        ST_UOP_WAIT: begin
                            if (sram_rvalid[i]) begin
                                w_uop_buf[i] <= sram_rdata;
                                w_uop_idx[i] <= 2'd0;
                                w_state[i]   <= ST_EXEC_UOP;
                            end
                        end

                        ST_EXEC_UOP: begin
                            cur_uop = w_uop_buf[i][w_uop_idx[i]*16 +: 16];
                            u_op    = cur_uop[15:12];
                            u_arg   = cur_uop[11:0];

                            if (w_uop_delay[i] != 8'd0) begin
                                if (pbe0_bit_tick || pbe1_bit_tick) begin
                                    w_uop_delay[i] <= w_uop_delay[i] - 8'd1;
                                end
                            end else begin
                                case (u_op)
                                    `UOP_PBE_CFG: begin
                                        if (!u_arg[11]) begin pbe0_cmd_valid <= 1'b1; pbe0_cmd_op <= 4'd4; pbe0_cmd_arg <= u_arg; end
                                        else            begin pbe1_cmd_valid <= 1'b1; pbe1_cmd_op <= 4'd4; pbe1_cmd_arg <= u_arg; end
                                        if (w_uop_idx[i] == 2'd3) w_state[i] <= ST_EVAL_WAIT;
                                        else w_uop_idx[i] <= w_uop_idx[i] + 2'd1;
                                    end
                                    `UOP_PBE_TX_DMA: begin
                                        if (!u_arg[11]) begin pbe0_cmd_valid <= 1'b1; pbe0_cmd_op <= 4'd5; pbe0_cmd_arg <= u_arg; end
                                        else            begin pbe1_cmd_valid <= 1'b1; pbe1_cmd_op <= 4'd5; pbe1_cmd_arg <= u_arg; end
                                        if (w_uop_idx[i] == 2'd3) w_state[i] <= ST_EVAL_WAIT;
                                        else w_uop_idx[i] <= w_uop_idx[i] + 2'd1;
                                    end
                                    `UOP_PBE_RX_DMA: begin
                                        if (!u_arg[11]) begin pbe0_cmd_valid <= 1'b1; pbe0_cmd_op <= 4'd6; pbe0_cmd_arg <= u_arg; end
                                        else            begin pbe1_cmd_valid <= 1'b1; pbe1_cmd_op <= 4'd6; pbe1_cmd_arg <= u_arg; end
                                        if (w_uop_idx[i] == 2'd3) w_state[i] <= ST_EVAL_WAIT;
                                        else w_uop_idx[i] <= w_uop_idx[i] + 2'd1;
                                    end
                                    `UOP_PBE_SYM: begin
                                        if (!u_arg[11]) begin pbe0_cmd_valid <= 1'b1; pbe0_cmd_op <= 4'd3; pbe0_cmd_arg <= u_arg; end
                                        else            begin pbe1_cmd_valid <= 1'b1; pbe1_cmd_op <= 4'd3; pbe1_cmd_arg <= u_arg; end
                                        if (w_uop_idx[i] == 2'd3) w_state[i] <= ST_EVAL_WAIT;
                                        else w_uop_idx[i] <= w_uop_idx[i] + 2'd1;
                                    end
                                    `UOP_WAIT_PBE: begin
                                        // u_arg[11]=pbe_sel, u_arg[0]=0:tx_done, 1:rx_done
                                        if ((!u_arg[11] && (u_arg[0] ? pbe0_stat[1] : pbe0_stat[0])) ||
                                            ( u_arg[11] && (u_arg[0] ? pbe1_stat[1] : pbe1_stat[0]))) begin
                                            if (w_uop_idx[i] == 2'd3) w_state[i] <= ST_EVAL_WAIT;
                                            else w_uop_idx[i] <= w_uop_idx[i] + 2'd1;
                                        end
                                    end
                                    `UOP_DELAY_BITS: begin
                                        w_uop_delay[i] <= u_arg[7:0];
                                        if (w_uop_idx[i] == 2'd3) w_state[i] <= ST_EVAL_WAIT;
                                        else w_uop_idx[i] <= w_uop_idx[i] + 2'd1;
                                    end
                                    `UOP_RET: begin
                                        w_state[i] <= ST_EVAL_WAIT;
                                    end
                                    default: begin
                                        if (w_uop_idx[i] == 2'd3) w_state[i] <= ST_EVAL_WAIT;
                                        else w_uop_idx[i] <= w_uop_idx[i] + 2'd1;
                                    end
                                endcase
                            end
                        end

                        ST_EVAL_WAIT: begin
                            // Update local walker timer
                            tmr_tick = tick_en_fn(w_tmr_psel[i], w_presc_cnt[i], pbe0_bit_tick, pbe1_bit_tick);
                            w_presc_cnt[i] <= w_presc_cnt[i] + 10'd1;
                            if (!w_tmr_exp[i] && tmr_tick) begin
                                if (w_tmr_cnt[i] <= 6'd1) begin
                                    w_tmr_cnt[i] <= 6'd0;
                                    w_tmr_exp[i] <= 1'b1;
                                end else begin
                                    w_tmr_cnt[i] <= w_tmr_cnt[i] - 6'd1;
                                end
                            end

                            // Consume-Wait gating
                            if (!n_fmt && (n_tok_op == `TOK_OP_CONSUME_WAIT) && !mbx_cons_gnt[i]) begin
                                w_state[i] <= ST_EVAL_WAIT;
                            end else begin
                                if (mbx_cons_gnt[i]) begin
                                    w_rtok[i] <= mbx_cons_payload[i*16 +: 16];
                                end

                                if (!n_fmt) begin
                                    // Format 0: COND0 > COND1 > FALLTHROUGH
                                    c0_val = cond_vec[i][w_node[i][30:26]] ^ w_node[i][31];
                                    c1_val = cond_vec[i][w_node[i][24:20]] ^ w_node[i][25];
                                    if (c0_val) begin
                                        w_pc[i]    <= w_node[i][19:12];
                                        w_state[i] <= step_mode ? ST_IDLE : ST_FETCH_REQ;
                                    end else if (c1_val) begin
                                        w_pc[i]    <= w_node[i][11:4];
                                        w_state[i] <= step_mode ? ST_IDLE : ST_FETCH_REQ;
                                    end else if (!w_node[i][3] || w_node[i][2]) begin
                                        // WAIT_EN==0 or FALLTHROUGH==1 (when not blocked)
                                        if (!w_node[i][3]) begin
                                            w_pc[i]    <= w_node[i][2] ? (w_pc[i] + 8'd1) : w_node[i][11:4];
                                            w_state[i] <= step_mode ? ST_IDLE : ST_FETCH_REQ;
                                        end
                                    end
                                end else begin
                                    // Format 1: 4-Way Priority Branch A > B > C > D
                                    ca_val = cond_vec[i][w_node[i][56:52]];
                                    cb_val = cond_vec[i][w_node[i][51:47]];
                                    cc_val = cond_vec[i][w_node[i][46:42]];
                                    cd_val = cond_vec[i][w_node[i][41:37]];
                                    if (ca_val) begin
                                        w_pc[i]    <= w_node[i][31:24];
                                        w_state[i] <= step_mode ? ST_IDLE : ST_FETCH_REQ;
                                    end else if (cb_val) begin
                                        w_pc[i]    <= w_node[i][23:16];
                                        w_state[i] <= step_mode ? ST_IDLE : ST_FETCH_REQ;
                                    end else if (cc_val) begin
                                        w_pc[i]    <= w_node[i][15:8];
                                        w_state[i] <= step_mode ? ST_IDLE : ST_FETCH_REQ;
                                    end else if (cd_val) begin
                                        w_pc[i]    <= w_node[i][7:0];
                                        w_state[i] <= step_mode ? ST_IDLE : ST_FETCH_REQ;
                                    end
                                end
                            end
                        end

                        default: w_state[i] <= ST_IDLE;
                    endcase
                end
            end
        end
    end

    // CSR Readback
    always @(*) begin
        case (csr_addr)
            8'h00: csr_rdata = {17'd0, 1'b0, barrier_mask, tok_bcast_en, step_mode, 4'd0, walker_run};
            8'h04: csr_rdata = {24'd0, w_pc[0]};
            8'h08: csr_rdata = {24'd0, w_pc[1]};
            8'h0C: csr_rdata = {24'd0, w_pc[2]};
            8'h10: csr_rdata = {24'd0, w_pc[3]};
            8'h14: csr_rdata = {12'd0, w_state[3], w_state[2], w_state[1], w_state[0], mbx_tok_count, walker_irq};
            8'h18: csr_rdata = {16'd0, w_rtok[0]};
            8'h1C: csr_rdata = {16'd0, w_rtok[1]};
            8'h20: csr_rdata = {16'd0, w_rtok[2]};
            8'h24: csr_rdata = {16'd0, w_rtok[3]};
            8'h28: csr_rdata = {29'd0, tok_dbg_sel};
            8'h2C: csr_rdata = mbx_dbg_view;
            default: csr_rdata = 32'd0;
        endcase
    end

endmodule

`default_nettype wire
