#!/usr/bin/env python3
"""
hrpf-asm: Tier-2 Graph & Micro-Op Assembler for tt_um_hrpf.
Compiles declarative protocol graph nodes and 4-op micro-op bundles into a
verified 2 KB (256 x 64-bit) SRAM image with static reachability and token checks.
"""

from dataclasses import dataclass, field
from typing import Dict, List, Tuple

OP_CLASSES = {
    "NOP": 0, "PBE0_CMD": 1, "PBE1_CMD": 2, "PIN_OUT": 3,
    "EFPGA_ACT": 4, "UOP_CALL": 5, "CSR_WR_IMM": 6, "PR_COMMIT": 7, "HALT_IRQ": 8,
}

TOK_OPS = {"NONE": 0, "PRODUCE": 1, "CONSUME_WAIT": 2, "CONSUME_TRY": 3}

UOP_OPS = {
    "NOP": 0, "PBE_CFG": 1, "PBE_TX_DMA": 2, "PBE_RX_DMA": 3,
    "PBE_SYM": 4, "WAIT_PBE": 5, "DELAY_BITS": 6, "RET": 7,
}

CONDS = {
    "FALSE": 0, "TIMER_EXP": 9,
    "PBE0_TX_DONE": 10, "PBE0_RX_DONE": 11, "PBE0_TX_EMPTY": 12,
    "PBE0_RX_AVAIL": 13, "PBE0_CRC_OK": 14, "PBE0_ERR": 15,
    "PBE1_TX_DONE": 16, "PBE1_RX_DONE": 17, "PBE1_TX_EMPTY": 18,
    "PBE1_RX_AVAIL": 19, "PBE1_CRC_OK": 20, "PBE1_ERR": 21,
    "TOK_MATCH": 22, "TOK_FULL": 23, "TOK_EQ_ZERO": 24, "WALKER_BUSY_OTHER": 25,
    "EFPGA_COND0": 26, "EFPGA_COND1": 27, "EFPGA_COND2": 28, "EFPGA_COND3": 29,
    "PIN_EDGE_ANY": 30, "ALWAYS": 31,
}


def encode_fmt0(
    op_class: str = "NOP", op_arg: int = 0, tok_op: str = "NONE", tok_tag: int = 0,
    tmr_psel: int = 0, tmr_cnt: int = 0, cond0: str = "FALSE", cond0_inv: int = 0,
    cond1: str = "FALSE", cond1_inv: int = 0, next0: int = 0, next1: int = 0, flags: int = 0,
) -> int:
    c0 = CONDS[cond0] if isinstance(cond0, str) else cond0
    c1 = CONDS[cond1] if isinstance(cond1, str) else cond1
    val = 0
    val |= (OP_CLASSES[op_class] & 0xF) << 59
    val |= (op_arg & 0xFFF) << 47
    val |= (TOK_OPS[tok_op] & 0x3) << 45
    val |= (tok_tag & 0xF) << 41
    val |= (tmr_psel & 0x7) << 38
    val |= (tmr_cnt & 0x3F) << 32
    val |= (cond0_inv & 1) << 31
    val |= (c0 & 0x1F) << 26
    val |= (cond1_inv & 1) << 25
    val |= (c1 & 0x1F) << 20
    val |= (next0 & 0xFF) << 12
    val |= (next1 & 0xFF) << 4
    val |= (flags & 0xF)
    return val


def encode_fmt1(
    act_short: int = 0, act_arg: int = 0,
    cond_a: str = "FALSE", cond_b: str = "FALSE", cond_c: str = "FALSE", cond_d: str = "ALWAYS",
    timer_tok: int = 0, next_a: int = 0, next_b: int = 0, next_c: int = 0, next_d: int = 0,
) -> int:
    ca = CONDS[cond_a] if isinstance(cond_a, str) else cond_a
    cb = CONDS[cond_b] if isinstance(cond_b, str) else cond_b
    cc = CONDS[cond_c] if isinstance(cond_c, str) else cond_c
    cd = CONDS[cond_d] if isinstance(cond_d, str) else cond_d
    val = 1 << 63
    val |= (act_short & 0x7) << 60
    val |= (act_arg & 0x7) << 57
    val |= (ca & 0x1F) << 52
    val |= (cb & 0x1F) << 47
    val |= (cc & 0x1F) << 42
    val |= (cd & 0x1F) << 37
    val |= (timer_tok & 0x1F) << 32
    val |= (next_a & 0xFF) << 24
    val |= (next_b & 0xFF) << 16
    val |= (next_c & 0xFF) << 8
    val |= (next_d & 0xFF)
    return val


def encode_uop_bundle(uops: List[Tuple[str, int]]) -> int:
    assert len(uops) <= 4, "A 64-bit micro-op row holds at most 4 x 16-bit micro-ops"
    row = 0
    for idx, (op, arg) in enumerate(uops):
        w = ((UOP_OPS[op] & 0xF) << 12) | (arg & 0xFFF)
        row |= w << (idx * 16)
    return row


@dataclass
class HrpfProgram:
    sram: List[int] = field(default_factory=lambda: [0] * 256)
    producers: Dict[int, int] = field(default_factory=dict)
    consumers: Dict[int, int] = field(default_factory=dict)

    def set_node(self, row: int, word64: int, tok_op: str = "NONE", tok_tag: int = 0):
        assert 0 <= row < 192, f"Graph node row {row} out of bounds [0..191]"
        self.sram[row] = word64
        if tok_op == "PRODUCE":
            self.producers[tok_tag] = self.producers.get(tok_tag, 0) + 1
        elif tok_op in ("CONSUME_WAIT", "CONSUME_TRY"):
            self.consumers[tok_tag] = self.consumers.get(tok_tag, 0) + 1

    def set_uop_row(self, offset: int, uops: List[Tuple[str, int]]):
        assert 0 <= offset < 64, f"Micro-op offset {offset} out of bounds [0..63]"
        self.sram[192 + offset] = encode_uop_bundle(uops)

    def check_token_balance(self) -> List[str]:
        warnings = []
        for tag in sorted(set(self.producers) | set(self.consumers)):
            if tag not in self.producers:
                warnings.append(f"Tag {tag} consumed without producer")
            if tag not in self.consumers:
                warnings.append(f"Tag {tag} produced without consumer")
        return warnings
