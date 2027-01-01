# Elephant-Goldfish Model (EGM) Pre-RTL Audit Report — `tt_um_hrpf`

Before writing a single line of RTL, the `tt_um_hrpf` architecture specification underwent three independent stateless **Goldfish** antagonistic reviews (IHP SG13G2 Physical Integration, HPD/eFPGA Mathematical Audit, and GTP/Formal Architecture). Every critical defect caught was patched into the RTL, Lean 4 proofs, and LibreLane configuration:

1. **[CRITICAL — FIXED] USB CRC-5 Reflected Residue Mismatch (`0x0C` → `0x06`)**:
   - The original spec listed `0x0C` (the MSB-first non-reflected USB 2.0 residual). In LSB-first reflected mode (`poly = 0x14`, `init = 0x1F`), the true hardware residue is **`0x06`** (`bitrev5(0x0C)`). Proven formally in `formal/lean/Hrpf/CRC.lean` (`usb_crc5_residue_is_0x06`).
2. **[CRITICAL — FIXED] IHP SG13G2 `RM_IHPSG13_1P_256x64_c2_bm_bist` Hard Macro Constraints**:
   - Confirmed exact `8x4` IHP SG13G2 tile die size (`1724.16 µm × 710.64 µm = 1,225,257 µm²`) and macro footprint (`784.48 µm × 118.78 µm = 93,181 µm²`).
   - Tied `A_DLY = 1'b1` (mandatory to avoid PDK `$stop`), `A_BIST_EN = 1'b0`, `A_REN = A_MEN & ~A_WEN`.
   - Added 1-cycle registered `A_DOUT` capture (`sram_rdata_q`) at the SRAM boundary to isolate the 5.46 ns slow-corner `A_CLK → A_DOUT` path and `0.064 pF` max load for 60 MHz timing closure.
   - Aligned macro placement (`location: [3.36, 3.78], orientation: "FS"`) and Metal4 PDN stripes (`PDN_VPITCH: 44.96, PDN_VWIDTH: 2.1, PDN_VSPACING: 3.52, PDN_VOFFSET: 6.15`) to the verified `11.24 µm` Metal4 power rail pitch of `RM_IHPSG13_1P_256x64_c2_bm_bist.lef` using `Project.ExtendPowerStripes`.
3. **[HIGH — FIXED] DPLL-NCO Underflow & Clamp Protection**:
   - Hardware-clamped `DIV_INT >= 2` and added saturating bang-bang DPLL step logic so `cnt` can never underflow or skip a phase toggle. Proven in `formal/lean/Hrpf/NCO.lean`.
4. **[HIGH — FIXED] Bit-Stuffer Trailing CRC Stuff Bit & CAN `run_cnt = 1` Rule**:
   - Added `TX_TRAIL` state in `hrpf_pbe.v` so a final CRC bit triggering a stuff bit emits the stuffed bit before `TX_DONE` / SE0 EOP. Enforced `run_cnt <= stuff_both_pol ? 1 : 0` for CAN 2.0B compliance. Proven in `formal/lean/Hrpf/BitStuff.lean` and `formal/sby/stuffer.sby`.
5. **[HIGH — FIXED] Non-Bypass Token Mailbox & Synchronous Col-3 PR Clear**:
   - Enforced registered non-bypass token visibility (eliminating combinational loops) and stall-on-full semantics (`formal/lean/Hrpf/TokenMailbox.lean`, `formal/sby/mailbox.sby`).
   - Enforced synchronous Col-3 FF clear on `pr_commit && pr_commit_clr` and per-column combinational wires (`c0_comb..c3_comb`) for zero-warning Verilator lint and Yosys `scc -expect 0`.
