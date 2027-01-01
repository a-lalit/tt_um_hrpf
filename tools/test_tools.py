#!/usr/bin/env python3
"""
Golden Reference & Pytest Verification Suite for tt_um_hrpf Toolchain & Lockstep Model.
"""

from hrpf_asm import HrpfProgram, encode_fmt0, encode_fmt1
from hrpf_synth import EfpgaBitstreamBuilder, LogicElementCfg


def ref_crc_lsb(bits, poly, init):
    reg = init
    for b in bits:
        fb = (reg & 1) ^ b
        reg = (reg >> 1) ^ (poly if fb else 0)
    return reg


def ref_crc_msb(bits, poly, init):
    reg = init
    for b in bits:
        fb = ((reg >> 31) & 1) ^ b
        reg = ((reg << 1) & 0xFFFFFFFF) ^ (poly if fb else 0)
    return reg


def ref_stuff(bits, stuff_len, both_pol):
    out = []
    run_cnt = 0
    run_bit = 0
    for b in bits:
        out.append(b)
        if run_cnt == 0:
            run_bit = b
            run_cnt = 1 if (both_pol or b == 1) else 0
        elif b == run_bit:
            run_cnt += 1
        else:
            run_bit = b
            run_cnt = 1 if (both_pol or b == 1) else 0

        if run_cnt == stuff_len and (both_pol or run_bit == 1):
            out.append(1 - run_bit)
            run_bit = 1 - run_bit
            run_cnt = 1 if both_pol else 0
    return out


def ref_destuff(bits, stuff_len, both_pol):
    out = []
    run_cnt = 0
    run_bit = 0
    expect = False
    for b in bits:
        if expect:
            assert b == 1 - run_bit, "Stuff violation!"
            run_bit = 1 - run_bit
            run_cnt = 1 if both_pol else 0
            expect = False
            continue
        out.append(b)
        if run_cnt == 0:
            run_bit = b
            run_cnt = 1 if (both_pol or b == 1) else 0
        elif b == run_bit:
            run_cnt += 1
        else:
            run_bit = b
            run_cnt = 1 if (both_pol or b == 1) else 0
        if run_cnt == stuff_len and (both_pol or run_bit == 1):
            expect = True
    return out


def test_goldfish_crc_residues():
    # USB CRC-5: verified residue = 0x06
    payload = [(0x710 >> i) & 1 for i in range(11)]
    tx = ref_crc_lsb(payload, 0x14, 0x1F)
    fcs = [((tx ^ 0x1F) >> i) & 1 for i in range(5)]
    assert ref_crc_lsb(payload + fcs, 0x14, 0x1F) == 0x06

    # USB CRC-16: residue = 0xB001
    p16 = [(0xA55A >> i) & 1 for i in range(16)]
    tx16 = ref_crc_lsb(p16, 0xA001, 0xFFFF)
    fcs16 = [((tx16 ^ 0xFFFF) >> i) & 1 for i in range(16)]
    assert ref_crc_lsb(p16 + fcs16, 0xA001, 0xFFFF) == 0xB001

    # Ethernet CRC-32: residue = 0xDEBB20E3
    p32 = [(0x34333231 >> i) & 1 for i in range(32)]
    tx32 = ref_crc_lsb(p32, 0xEDB88320, 0xFFFFFFFF)
    fcs32 = [((tx32 ^ 0xFFFFFFFF) >> i) & 1 for i in range(32)]
    assert ref_crc_lsb(p32 + fcs32, 0xEDB88320, 0xFFFFFFFF) == 0xDEBB20E3

    # CAN CRC-15 (MSB-first left-aligned): residue = 0x00000000
    p15 = [(0x1234 >> (15 - i)) & 1 for i in range(16)]
    tx15 = ref_crc_msb(p15, 0x8B320000, 0)
    fcs15 = [((tx15 >> 17) >> (14 - i)) & 1 for i in range(15)]
    assert ref_crc_msb(p15 + fcs15, 0x8B320000, 0) == 0


def test_bitstuff_usb_and_can_roundtrip():
    import random
    rng = random.Random(42)
    for stuff_len in range(1, 8):
        for both_pol in (False, True):
            bits = [rng.randint(0, 1) for _ in range(200)]
            stuffed = ref_stuff(bits, stuff_len, both_pol)
            assert ref_destuff(stuffed, stuff_len, both_pol) == bits


def test_assembler_and_efpga_builder():
    prog = HrpfProgram()
    prog.set_node(0, encode_fmt0(op_class="NOP", tok_op="PRODUCE", tok_tag=4, cond0="ALWAYS", next0=1), "PRODUCE", 4)
    prog.set_node(1, encode_fmt0(op_class="HALT_IRQ", tok_op="CONSUME_WAIT", tok_tag=4, cond0="ALWAYS", next0=1), "CONSUME_WAIT", 4)
    prog.set_uop_row(0, [("PBE_TX_DMA", 0x010), ("WAIT_PBE", 0x000), ("PBE_SYM", 0x102), ("RET", 0)])
    assert prog.check_token_balance() == []
    assert encode_fmt1(cond_d="ALWAYS", next_d=5) >> 63 == 1

    eb = EfpgaBitstreamBuilder()
    eb.set_le(0, 0, LogicElementCfg(lut4=0x5555, ff_byp=0, sel_i0=8))
    eb.set_le(3, 0, LogicElementCfg(lut4=0xFFFF, ff_byp=1))
    eb.set_fab_out(8, 12, True)
    assert len(eb.pack_full_bytes()) == 86
    assert len(eb.pack_col3_pr_bytes()) == 20
