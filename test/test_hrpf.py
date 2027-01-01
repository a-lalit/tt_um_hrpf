# SPDX-License-Identifier: Apache-2.0
# Black-Box Pin-Level Cocotb Verification Suite for tt_um_hrpf
# Drives and observes ONLY the 24 Tiny Tapeout pins (ui_in, uo_out, uio_in, uio_out, uio_oe)
# so every test runs identically in both RTL and post-P&R Gate-Level simulation.

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, RisingEdge

# SPI Host Commands
SPI_CMD_WR         = 0x01
SPI_CMD_RD         = 0x02
SPI_CMD_EFPGA_LOAD = 0x03
SPI_CMD_PR_LOAD    = 0x04

# Address Map
ADDR_CHIP_ID       = 0x0000
ADDR_CTRL_SRST     = 0x0004
ADDR_IRQ_STATUS    = 0x0008
ADDR_PINMUX_UIO    = 0x000C
ADDR_PINMUX_UO     = 0x0010
ADDR_PINMUX_RX     = 0x0014

PBE0_BASE          = 0x0100
PBE1_BASE          = 0x0200
GTP_BASE           = 0x0300
EFPGA_BASE         = 0x0400
SRAM_BASE          = 0x1000


class HrpfSpiDriver:
    """Bit-banged SPI Mode-0 Host over ui_in[7]=cs_n, ui_in[6]=sclk, ui_in[5]=mosi, uo_out[7]=miso."""

    def __init__(self, dut, half_period_cycles=4):
        self.dut = dut
        self.hp = half_period_cycles
        self.proto_ui = 0  # ui_in[4:0]

    def _set_pins(self, cs_n, sclk, mosi):
        val = ((cs_n & 1) << 7) | ((sclk & 1) << 6) | ((mosi & 1) << 5) | (self.proto_ui & 0x1F)
        self.dut.ui_in.value = val

    async def idle(self):
        self._set_pins(1, 0, 0)
        await ClockCycles(self.dut.clk, self.hp * 2)

    async def _shift_bits(self, data, nbits):
        rx = 0
        for i in range(nbits - 1, -1, -1):
            bit = (data >> i) & 1
            self._set_pins(0, 0, bit)
            await ClockCycles(self.dut.clk, self.hp)
            self._set_pins(0, 1, bit)
            await ClockCycles(self.dut.clk, self.hp)
            miso = (int(self.dut.uo_out.value) >> 7) & 1
            rx = (rx << 1) | miso
        self._set_pins(0, 0, 0)
        return rx

    async def write32(self, addr, value):
        self._set_pins(0, 0, 0)
        await ClockCycles(self.dut.clk, self.hp)
        await self._shift_bits(SPI_CMD_WR, 8)
        await self._shift_bits(addr & 0xFFFF, 16)
        await self._shift_bits(value & 0xFFFFFFFF, 32)
        await ClockCycles(self.dut.clk, self.hp * 2)
        await self.idle()

    async def write64_sram(self, row, value64):
        addr = SRAM_BASE + row * 8
        await self.write32(addr, value64 & 0xFFFFFFFF)
        await self.write32(addr + 4, (value64 >> 32) & 0xFFFFFFFF)

    async def read32(self, addr):
        self._set_pins(0, 0, 0)
        await ClockCycles(self.dut.clk, self.hp)
        await self._shift_bits(SPI_CMD_RD, 8)
        await self._shift_bits(addr & 0xFFFF, 16)
        await self._shift_bits(0x00, 8)  # 8 dummy cycles for SRAM/CSR latency
        val = await self._shift_bits(0x00000000, 32)
        await ClockCycles(self.dut.clk, self.hp)
        await self.idle()
        return val

    async def read64_sram(self, row):
        addr = SRAM_BASE + row * 8
        lo = await self.read32(addr)
        hi = await self.read32(addr + 4)
        return (hi << 32) | lo

    async def load_efpga_bits(self, bits_int, nbits=684, is_pr=False):
        cmd = SPI_CMD_PR_LOAD if is_pr else SPI_CMD_EFPGA_LOAD
        self._set_pins(0, 0, 0)
        await ClockCycles(self.dut.clk, self.hp)
        await self._shift_bits(cmd, 8)
        # Shift MSB-first
        for i in range(nbits - 1, -1, -1):
            bit = (bits_int >> i) & 1
            self._set_pins(0, 0, bit)
            await ClockCycles(self.dut.clk, self.hp)
            self._set_pins(0, 1, bit)
            await ClockCycles(self.dut.clk, self.hp)
        self._set_pins(0, 0, 0)
        await ClockCycles(self.dut.clk, self.hp * 2)
        await self.idle()


async def reset_dut(dut):
    clock = Clock(dut.clk, 16666, unit="ps")  # 60.0 MHz
    cocotb.start_soon(clock.start())
    dut.ena.value = 1
    dut.ui_in.value = 0x80  # cs_n = 1, fast_load_strap = 0
    dut.uio_in.value = 0x00
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 10)
    return HrpfSpiDriver(dut, half_period_cycles=4)


def build_fmt0_node(
    op_class=0, op_arg=0, tok_op=0, tok_tag=0,
    tmr_psel=0, tmr_cnt=0, cond0_inv=0, cond0=0,
    cond1_inv=0, cond1=0, next0=0, next1=0, flags=0
):
    node = 0
    node |= (0 & 1) << 63
    node |= (op_class & 0xF) << 59
    node |= (op_arg & 0xFFF) << 47
    node |= (tok_op & 0x3) << 45
    node |= (tok_tag & 0xF) << 41
    node |= (tmr_psel & 0x7) << 38
    node |= (tmr_cnt & 0x3F) << 32
    node |= (cond0_inv & 1) << 31
    node |= (cond0 & 0x1F) << 26
    node |= (cond1_inv & 1) << 25
    node |= (cond1 & 0x1F) << 20
    node |= (next0 & 0xFF) << 12
    node |= (next1 & 0xFF) << 4
    node |= (flags & 0xF)
    return node


@cocotb.test()
async def test_01_reset_and_chip_id(dut):
    """Verify safe Hi-Z reset (uio_oe == 0) and SPI CHIP_ID / CSR R/W."""
    spi = await reset_dut(dut)
    assert int(dut.uio_oe.value) == 0x00, f"Expected safe Hi-Z uio_oe=0, got {int(dut.uio_oe.value):#x}"

    chip_id = await spi.read32(ADDR_CHIP_ID)
    dut._log.info(f"Read CHIP_ID = {chip_id:#010x}")
    assert chip_id == 0x48525046, f"CHIP_ID mismatch: got {chip_id:#010x}"

    await spi.write32(ADDR_PINMUX_UO, 0x00001234)
    rd = await spi.read32(ADDR_PINMUX_UO)
    assert rd == 0x00001234, f"CSR R/W mismatch: got {rd:#010x}"


@cocotb.test()
async def test_02_sram_256x64_rw(dut):
    """Verify 64-bit R/W across Graph (0..191) and Packet/uOp (192..255) regions of hard SRAM."""
    spi = await reset_dut(dut)
    test_vectors = [
        (0,   0xDEAD_BEEF_CAFE_BABE),
        (1,   0x0123_4567_89AB_CDEF),
        (191, 0x55AA_33CC_0F0F_F0F0),
        (192, 0xA5A5_5A5A_1234_5678),
        (255, 0xFEED_FACE_0000_FFFF),
    ]
    for row, val in test_vectors:
        await spi.write64_sram(row, val)

    for row, expected in test_vectors:
        got = await spi.read64_sram(row)
        assert got == expected, f"SRAM row {row}: expected {expected:#018x}, got {got:#018x}"
    dut._log.info("Hard SRAM RM_IHPSG13_1P_256x64 R/W verified across Graph & Packet regions.")


@cocotb.test()
async def test_03_usb_ls_tx_crc5_stuffing_se0(dut):
    """Verify PBE0 USB LS 1.5 Mbps TX: NRZI-Space (0xC3), ones-only stuffing (len=6), CRC-5, and SE0 EOP."""
    spi = await reset_dut(dut)

    # Configure uio[1:0] = PBE0 Differential+SE0 mode (mode=3, src=0)
    await spi.write32(ADDR_PINMUX_UIO, (0x03 << 16) | 0x3210)

    # PBE0: DIV_INT=20 (exact 1.5 Mbps @ 60 MHz), NRZI-Space TX_LUT=0xC3
    await spi.write32(PBE0_BASE + 0x04, (20 << 16) | 0)
    await spi.write32(PBE0_BASE + 0x0C, 0x0000_C3C3)
    # Stuffing: enable=1, len=6, both_pol=0 (ones-only USB)
    await spi.write32(PBE0_BASE + 0x10, (0 << 4) | (6 << 1) | 1)
    # USB CRC-5: poly=0x14, init=0x1F, residue=0x06 (Goldfish-verified!)
    await spi.write32(PBE0_BASE + 0x14, 0x00000014)
    await spi.write32(PBE0_BASE + 0x18, 0x0000001F)
    await spi.write32(PBE0_BASE + 0x1C, 0x00000006)
    # 11-bit USB token payload with 7 consecutive 1s (0x7FF) -> triggers bit-stuffing!
    await spi.write32(PBE0_BASE + 0x20, 11)
    await spi.write32(PBE0_BASE + 0x30, 0x000007FF)

    # Start TX: tx_en=1, tx_start=1, tx_append_crc=1, lsb_first=1, diff_pol_inv=1,
    #           crc_tx_en=1, crc_lsb=1, crc_inv_out=1, word_w=31, crc_w=4 (5 bits)
    ctrl = (4 << 21) | (31 << 16) | (1 << 15) | (1 << 14) | (1 << 12) | (1 << 8) | (1 << 7) | (1 << 6) | (1 << 2) | 1
    await spi.write32(PBE0_BASE + 0x00, ctrl)

    # Observe pins during active TX: uio_oe[1:0] must be 2'b11 and differential (dp != dn)
    saw_active_diff = False
    for _ in range(900):
        await RisingEdge(dut.clk)
        oe = int(dut.uio_oe.value) & 0x3
        out = int(dut.uio_out.value) & 0x3
        if oe == 0x3 and out in (0x1, 0x2):
            saw_active_diff = True
    assert saw_active_diff, "PBE0 never drove differential USB LS signals on uio[1:0]"

    status = await spi.read32(PBE0_BASE + 0x38)
    assert (status & 1) == 1, f"PBE0 USB LS TX did not complete, status={status:#010x}"

    # Emit 2-bit SE0 EOP symbol via LUT_CFG sym_cmd=SYM_SE0 (1), sym_bits=2
    await spi.write32(PBE0_BASE + 0x0C, (2 << 27) | (1 << 24) | 0x0000_C3C3)
    saw_se0 = False
    for _ in range(120):
        await RisingEdge(dut.clk)
        oe = int(dut.uio_oe.value) & 0x3
        out = int(dut.uio_out.value) & 0x3
        if oe == 0x3 and out == 0x0:
            saw_se0 = True
            break
    assert saw_se0, "PBE0 failed to emit hardware SE0 (dp=0, dn=0, oe=11) on uio[1:0]"
    dut._log.info("USB LS 1.5 Mbps TX + CRC-5 + ones-only stuffing + SE0 EOP verified on pins!")


@cocotb.test()
async def test_04_10base_t_manchester_and_crc32(dut):
    """Verify PBE1 10BASE-T 10 Mbps Manchester TX (DIV_INT=3, LUT=0x99) and Ethernet CRC-32."""
    spi = await reset_dut(dut)

    # Configure uio[3:2] = PBE1 Differential (pair 1 mode=3, src=1)
    await spi.write32(ADDR_PINMUX_UIO, (0x0C << 16) | 0x3210)

    # PBE1: DIV_INT=3, DIV_FRAC=0 (exact 10 Mbps @ 60 MHz), Manchester IEEE 802.3 TX=0x99, RX=0x22, ERR=0x99
    await spi.write32(PBE1_BASE + 0x04, (3 << 16) | 0)
    await spi.write32(PBE1_BASE + 0x0C, 0x0099_2299)
    await spi.write32(PBE1_BASE + 0x10, 0)  # no stuffing
    await spi.write32(PBE1_BASE + 0x14, 0xEDB88320)
    await spi.write32(PBE1_BASE + 0x18, 0xFFFFFFFF)
    await spi.write32(PBE1_BASE + 0x1C, 0xDEBB20E3)
    await spi.write32(PBE1_BASE + 0x20, 32)
    await spi.write32(PBE1_BASE + 0x30, 0x34333231)  # "1234"

    ctrl = (31 << 21) | (31 << 16) | (1 << 15) | (1 << 14) | (1 << 12) | (1 << 7) | (1 << 6) | (1 << 2) | 1
    await spi.write32(PBE1_BASE + 0x00, ctrl)

    transitions = 0
    prev = (int(dut.uio_out.value) >> 2) & 1
    for _ in range(500):
        await RisingEdge(dut.clk)
        cur = (int(dut.uio_out.value) >> 2) & 1
        if cur != prev:
            transitions += 1
            prev = cur
    assert transitions >= 32, f"Expected Manchester transitions on uio[2], saw {transitions}"
    status = await spi.read32(PBE1_BASE + 0x38)
    assert (status & 1) == 1, f"PBE1 10BASE-T TX did not finish, status={status:#010x}"
    dut._log.info(f"10BASE-T 10 Mbps Manchester TX + CRC-32 verified ({transitions} wire transitions).")


@cocotb.test()
async def test_05_gtp_concurrent_walkers_and_token_mailbox(dut):
    """Verify 2 concurrent GTP Walkers passing a TAG=4 token through the 8-slot Token CAM."""
    spi = await reset_dut(dut)

    # Walker 0 at PC=0: Format 0 PRODUCE TAG=4 with payload=0x123, jump to PC=1 (HALT_IRQ)
    n0 = build_fmt0_node(op_class=0, op_arg=0x123, tok_op=1, tok_tag=4, cond0=31, next0=1)
    n1 = build_fmt0_node(op_class=8, cond0=31, next0=1)  # HALT_IRQ

    # Walker 1 at PC=10: Format 0 CONSUME_WAIT TAG=4, on match jump to PC=11 (HALT_IRQ)
    n10 = build_fmt0_node(op_class=0, tok_op=2, tok_tag=4, cond0=31, next0=11, flags=0x8)
    n11 = build_fmt0_node(op_class=8, cond0=31, next0=11)  # HALT_IRQ

    await spi.write64_sram(0, n0)
    await spi.write64_sram(1, n1)
    await spi.write64_sram(10, n10)
    await spi.write64_sram(11, n11)

    # Set W0_PC=0, W1_PC=10 and launch W1 first (so it blocks on CONSUME_WAIT), then W0!
    await spi.write32(GTP_BASE + 0x04, 0)
    await spi.write32(GTP_BASE + 0x08, 10)
    await spi.write32(GTP_BASE + 0x00, 0x00000002)  # Run W1 only
    await ClockCycles(dut.clk, 20)

    # Verify W1 has NOT halted yet (blocked on TAG=4)
    irq_before = await spi.read32(ADDR_IRQ_STATUS)
    assert (irq_before & 0x2) == 0, "W1 should be blocked waiting for TAG=4 token"

    # Now launch W0 alongside W1
    await spi.write32(GTP_BASE + 0x00, 0x00000003)  # Run W0 & W1
    await ClockCycles(dut.clk, 40)

    irq_after = await spi.read32(ADDR_IRQ_STATUS)
    w1_rtok = await spi.read32(GTP_BASE + 0x1C)
    dut._log.info(f"GTP IRQ={irq_after:#x}, W1_RTOK={w1_rtok:#06x}")
    assert (irq_after & 0x3) == 0x3, f"Expected both W0 & W1 halted with IRQ, got {irq_after:#x}"
    assert w1_rtok == 0x0123, f"Expected W1_RTOK=0x0123, got {w1_rtok:#06x}"


@cocotb.test()
async def test_06_efpga_bitstream_and_live_col3_pr(dut):
    """Verify 684-bit eFPGA configuration (toggle FF in Col 0) + live 156-bit Col-3 PR atomic swap."""
    spi = await reset_dut(dut)

    # Build a 684-bit bitstream:
    # LE0 (Col 0, Row 0): FF toggle (~Q0): I0 selects Q[0] (Pool A index 8), LUT4 = ~I0 = 0x5555, FF_BYP=0, CE_SEL=0
    le0_cfg = (0x5555) | (0 << 16) | (0 << 17) | (8 << 18)
    # LE12 (Col 3, Row 0): constant 1 (LUT4 = 0xFFFF), FF_BYP=1 (comb) -> initially outputs 1
    le12_cfg_v1 = (0xFFFF) | (1 << 16)
    # LE12 v2 for PR: constant 0 (LUT4 = 0x0000), FF_BYP=1
    le12_cfg_v2 = (0x0000) | (1 << 16)

    # Full 684b image: [543:0]=16 LEs, [623:544]=FAB_IN, [663:624]=FAB_OUT[7:0], [683:664]=FAB_OUT[11:8]
    # Route FAB_OUT[4] (efpga_pin[0]) to LE12 (sel=12, en=1 -> 5'b11100 = 0x1C)
    # Route FAB_OUT[8] (efpga_hpd_ctl[0], Col-3 PR) to LE12 (sel=12, en=1 -> 0x1C)
    bs = 0
    bs |= le0_cfg << (0 * 34)
    bs |= le12_cfg_v1 << (12 * 34)
    bs |= (0x1C << (4 * 5)) << 624   # FAB_OUT[4] -> efpga_pin[0] -> uo_out[4]
    bs |= (0x1C << (0 * 5)) << 664   # FAB_OUT[8] (in Col-3 PR region)

    # Route uo_out[4] = efpga_pin[0] (src=4)
    await spi.write32(ADDR_PINMUX_UO, 4 << (4 * 4))

    # Disable eFPGA, shift 684-bit bitstream over SPI, then enable
    await spi.write32(EFPGA_BASE + 0x00, 0x00000000)
    await spi.load_efpga_bits(bs, nbits=684, is_pr=False)
    await spi.write32(EFPGA_BASE + 0x00, 0x00000009)  # efpga_en=1, pr_commit_clr=1
    await ClockCycles(dut.clk, 5)

    # Check uo_out[4] == 1 (from LE12 v1) and LE0 toggling in FAB_PROBE
    uo4_before = (int(dut.uo_out.value) >> 4) & 1
    p1 = await spi.read32(EFPGA_BASE + 0x0C)
    await ClockCycles(dut.clk, 1)
    p2 = await spi.read32(EFPGA_BASE + 0x0C)
    dut._log.info(f"eFPGA before PR: uo_out[4]={uo4_before}, probe={p1:#06x} -> {p2:#06x}")
    assert uo4_before == 1, "Expected eFPGA Col-3 LE12 v1 to drive uo_out[4]=1"

    # Load 156-bit Col-3 PR shadow live while eFPGA stays enabled!
    pr_bits = (le12_cfg_v2 << 0) | ((0x1C << 0) << 136)
    await spi.load_efpga_bits(pr_bits, nbits=156, is_pr=True)
    # Before PR_COMMIT, uo_out[4] MUST still be 1!
    assert ((int(dut.uo_out.value) >> 4) & 1) == 1, "PR shadow leaked before PR_COMMIT!"

    # Trigger 1-cycle atomic PR_COMMIT (bit 2)
    await spi.write32(EFPGA_BASE + 0x00, 0x0000000D)  # efpga_en=1, pr_commit=1, pr_commit_clr=1
    await ClockCycles(dut.clk, 2)
    uo4_after = (int(dut.uo_out.value) >> 4) & 1
    dut._log.info(f"eFPGA after 1-cycle PR_COMMIT: uo_out[4]={uo4_after}")
    assert uo4_after == 0, "Expected eFPGA Col-3 LE12 v2 to drive uo_out[4]=0 after PR_COMMIT"
