# `tt_um_hrpf` — Hybrid Reconfigurable Protocol Fabric

**IHP 130 nm SG13G2 · Tiny Tapeout 8×4 Tiles (`1724.16 µm × 710.64 µm`) · 60 MHz**

`tt_um_hrpf` is a tapeout-ready hybrid ASIC combining dual hard protocol bit engines (HPD), a 4-walker 64-bit Graph/Token control plane (GTP), a 4×4 acyclic-DAG LUT4-FF eFPGA with 1-cycle atomic Column-3 Partial Reconfiguration, and an IHP `RM_IHPSG13_1P_256x64_c2_bm_bist` 2 KB hard SRAM macro.

## Repository Layout
- `src/` — Synthesizable Verilog-2005 RTL (Verilator zero-warning, Yosys `scc -expect 0`), LibreLane `config.json`, `pdn_cfg.tcl`, and `sram_bb.v`
- `formal/lean/` — **Lean 4** zero-`sorry` formal proofs (`NCO`, `BitStuff`, `CRC`, `EfpgaDag`, `TokenMailbox`, `SramArbiter`)
- `formal/sby/` — **SymbiYosys + SVA** formal harnesses for RTL modules
- `test/` — Black-box pin-level **Cocotb** suite (RTL & Gate-Level compatible) + IHP 256×64 SRAM behavioral models
- `tools/` — 3-tier host toolchain (`hrpf_asm.py`, `hrpf_synth.py`, golden pytest suite)
- `docs/` — Tiny Tapeout datasheet (`info.md`) and Elephant-Goldfish pre-RTL audit report (`GOLDFISH_AUDIT.md`)
- `.github/workflows/` — Automated CI/CD for RTL simulation (`test.yaml`), Lean 4 + SymbiYosys formal verification (`formal.yaml`), and IHP SG13G2 LibreLane GDSII + Precheck + GL Test (`gds.yaml`)
