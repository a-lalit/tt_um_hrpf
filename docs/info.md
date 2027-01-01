<!---
This file is used to generate your project datasheet. Please fill in the information below and delete any unused
sections.
-->

## How it works

`tt_um_hrpf` (**Hybrid Reconfigurable Protocol Fabric**) is a mixed hard/reconfigurable protocol processor implemented on **IHP 130 nm CMOS5L (`ihp-sg13cmos5l`)** in an **8×4 Tiny Tapeout tile** (1724.16 µm × 710.64 µm) for the Jane Street Protocol Emulator ASIC Competition (`ttihp27a`, March 2027 shuttle). It combines:

1. **Hard Protocol Datapath (HPD — `PBE0` & `PBE1`)**: Dual independent Protocol Bit Engines with 16.16 integer+fractional DPLL-NCOs (exact 0.000 ppm half-bit timing at 60 MHz for 1.5 Mbps USB LS, 10 Mbps 10BASE-T, 1 Mbps CAN 2.0B, and 400 kbps I²C), 8-entry TX/RX line-coder LUTs (NRZ, NRZI, Manchester, Diff-Manchester, BMC), hardware 2-bit differential + SE0/SE1/Hi-Z symbol path, polarity-agnostic bit stuffer/destuffer, unified 1–32b LSB/MSB CRC engines, dual 16×32-bit FIFOs, and 64-bit Auto-DMA.
2. **Graph / Token Control Plane (GTP)**: 4 concurrent hardware walkers (`W0..W3`) executing a polymorphic 64-bit Node ISA (Format 0 Action/Token/Timer/2-Way Branch and Format 1 4-Way Multi-Branch) with a 4-op Micro-Op Engine and an 8-slot associative Token Mailbox.
3. **4×4 Acyclic-DAG LUT4-FF eFPGA Fabric**: 16 Logic Elements arranged as a strictly feed-forward 4-column DAG with global registered `Q[15:0]` feedback (formally proven 0 combinational loops for all $2^{684}$ bitstreams), 684-bit bitstream configuration, and 1-cycle atomic Column-3 Partial Reconfiguration (156-bit double-buffered shadow register).
4. **Hard SRAM Macro (`RM_IHPSG13_1P_256x64_c2_bm_bist`)**: Single-cycle 64-bit node/DMA fetch with a deterministic `PBE_DMA > GTP_RR > Host_SPI` arbiter and registered output capture.
5. **Single-Clock Oversampled SPI Host & 24-Pin Programmable Pin Mux**: Eliminates multi-clock CDC hazards while supporting optional 4-bit FastLoad and per-pair Hi-Z / Push-Pull / Open-Drain / Differential+SE0 pin modes.

## How to test

1. Reset the chip (`rst_n = 0` for ≥10 cycles); verify all bidirectional pins default to safe Hi-Z (`uio_oe == 0x00`).
2. Issue SPI Mode-0 reads (`CMD = 0x02`) over `ui_in[7:5]` / `uo_out[7]` to read `CHIP_ID` at `0x0000` (`0x48525046`, `"HRPF"`).
3. Load protocol graphs into SRAM (`0x1000..0x15FF`), packet/micro-op bundles into `0x1600..0x17FF`, configure `PBE0`/`PBE1` CSRs (`0x0100`/`0x0200`), or stream a 684-bit eFPGA bitstream (`CMD = 0x03`) and 156-bit Col-3 PR patch (`CMD = 0x04`).

## External hardware

Optional external USB Low-Speed transceiver/pull-up resistors, 10BASE-T magnetics, CAN transceiver, or SPI host microcontroller (RP2350 / RP2040 / Raspberry Pi / FT2232H on Pmod).
