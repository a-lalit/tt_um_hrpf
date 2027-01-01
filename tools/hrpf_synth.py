#!/usr/bin/env python3
"""
hrpf-synth: Tier-3 eFPGA Bitstream Compiler & Col-3 PR Patch Generator for tt_um_hrpf.
Targets the 4x4 Acyclic-DAG LUT4-FF fabric (684-bit full bitstream = 86 bytes,
156-bit Column-3 PR patch = 20 bytes).
"""

from dataclasses import dataclass
from typing import Dict, List


@dataclass
class LogicElementCfg:
    lut4: int = 0x0000
    ff_byp: int = 0
    ce_sel: int = 0
    sel_i0: int = 0
    sel_i1: int = 0
    sel_i2: int = 0
    sel_i3: int = 0

    def pack34(self) -> int:
        val = self.lut4 & 0xFFFF
        val |= (self.ff_byp & 1) << 16
        val |= (self.ce_sel & 1) << 17
        val |= (self.sel_i0 & 0xF) << 18
        val |= (self.sel_i1 & 0xF) << 22
        val |= (self.sel_i2 & 0xF) << 26
        val |= (self.sel_i3 & 0xF) << 30
        return val


class EfpgaBitstreamBuilder:
    """Packs 684-bit full bitstream and 156-bit Col-3 PR patch matching hrpf_efpga.v."""

    def __init__(self):
        self.les: List[LogicElementCfg] = [LogicElementCfg() for _ in range(16)]
        self.fab_in: List[int] = [0] * 16          # 16 x 5b
        self.fab_out: List[int] = [0] * 12         # 12 x 5b ({en[4], le_sel[3:0]})

    def set_le(self, col: int, row: int, cfg: LogicElementCfg):
        assert 0 <= col < 4 and 0 <= row < 4
        self.les[col * 4 + row] = cfg

    def set_fab_in(self, idx: int, sys_tap: int):
        assert 0 <= idx < 16 and 0 <= sys_tap < 32
        self.fab_in[idx] = sys_tap

    def set_fab_out(self, idx: int, le_idx: int, enable: bool = True):
        assert 0 <= idx < 12 and 0 <= le_idx < 16
        self.fab_out[idx] = ((1 if enable else 0) << 4) | (le_idx & 0xF)

    def pack_full_684(self) -> int:
        bits = 0
        for i, le in enumerate(self.les):
            bits |= le.pack34() << (i * 34)
        for i, sel in enumerate(self.fab_in):
            bits |= (sel & 0x1F) << (544 + i * 5)
        for i, cfg in enumerate(self.fab_out):
            bits |= (cfg & 0x1F) << (624 + i * 5)
        return bits

    def pack_full_bytes(self) -> bytes:
        return self.pack_full_684().to_bytes(86, byteorder="big")

    def pack_col3_pr_156(self) -> int:
        bits = 0
        for row in range(4):
            bits |= self.les[12 + row].pack34() << (row * 34)
        for i in range(4):
            bits |= (self.fab_out[8 + i] & 0x1F) << (136 + i * 5)
        return bits

    def pack_col3_pr_bytes(self) -> bytes:
        return self.pack_col3_pr_156().to_bytes(20, byteorder="big")
