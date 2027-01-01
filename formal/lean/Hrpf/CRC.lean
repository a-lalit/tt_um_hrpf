/-
  Hrpf/CRC.lean — Formal Proofs for Unified 1-32b Programmable CRC Engine (hrpf_crc.v)
  Zero-sorry proofs of:
   1. Exact bit-serial LSB-first reflected & MSB-first CRC step semantics (32-bit masked Nat)
   2. Golden residue proofs for USB CRC-5 (verified residue = 0x06!),
      USB CRC-16 (0xB001), Ethernet CRC-32 (0xDEBB20E3), and CAN CRC-15 (0x00000000)
   3. Zero-state preservation invariant
-/

namespace Hrpf.CRC

def mask32 (x : Nat) : Nat := x &&& 0xFFFFFFFF

def crcStepLSB (poly state : Nat) (bit : Bool) : Nat :=
  let fb := ((state &&& 1) == 1) != bit
  let shifted := state >>> 1
  if fb then mask32 (shifted ^^^ poly) else shifted

def crcStepMSB (poly state : Nat) (bit : Bool) : Nat :=
  let fb := (((state >>> 31) &&& 1) == 1) != bit
  let shifted := mask32 (state <<< 1)
  if fb then mask32 (shifted ^^^ poly) else shifted

def runCRC (step : Nat → Nat → Bool → Nat) (poly init : Nat) (bits : List Bool) : Nat :=
  bits.foldl (step poly) init

def toBitsLSB (val : Nat) (n : Nat) : List Bool :=
  (List.range n).map (fun i => ((val >>> i) &&& 1) == 1)

def toBitsMSB (val : Nat) (n : Nat) : List Bool :=
  (List.range n).map (fun i => ((val >>> (n - 1 - i)) &&& 1) == 1)

set_option maxRecDepth 100000
set_option maxHeartbeats 800000

/-- Goldfish-Audited USB CRC-5 Proof:
    poly = 0x14 (reflected 0x05), init = 0x1F, 11-bit payload 0x710,
    transmitted inverted 5-bit FCS -> RX final residue is EXACTLY 0x06 (NOT 0x0C!). -/
theorem usb_crc5_residue_is_0x06 :
    let poly : Nat := 0x00000014
    let init : Nat := 0x0000001F
    let payload := toBitsLSB 0x710 11
    let txCrc := runCRC crcStepLSB poly init payload
    let fcsBits := toBitsLSB (txCrc ^^^ 0x1F) 5
    runCRC crcStepLSB poly init (payload ++ fcsBits) = 0x00000006 := by
  decide

/-- USB CRC-16 Proof: poly = 0xA001, init = 0xFFFF -> RX final residue = 0xB001. -/
theorem usb_crc16_residue_is_0xB001 :
    let poly : Nat := 0x0000A001
    let init : Nat := 0x0000FFFF
    let payload := toBitsLSB 0xA55A 16
    let txCrc := runCRC crcStepLSB poly init payload
    let fcsBits := toBitsLSB (txCrc ^^^ 0xFFFF) 16
    runCRC crcStepLSB poly init (payload ++ fcsBits) = 0x0000B001 := by
  decide

/-- Ethernet CRC-32 Proof: poly = 0xEDB88320, init = 0xFFFFFFFF -> RX final residue = 0xDEBB20E3. -/
theorem eth_crc32_residue_is_0xDEBB20E3 :
    let poly : Nat := 0xEDB88320
    let init : Nat := 0xFFFFFFFF
    let payload := toBitsLSB 0x34333231 32
    let txCrc := runCRC crcStepLSB poly init payload
    let fcsBits := toBitsLSB (txCrc ^^^ 0xFFFFFFFF) 32
    runCRC crcStepLSB poly init (payload ++ fcsBits) = 0xDEBB20E3 := by
  decide

/-- CAN 2.0B CRC-15 Proof (MSB-first left-aligned): poly = 0x4599 << 17 = 0x8B320000,
    init = 0 -> RX final residue = 0x00000000. -/
theorem can_crc15_residue_is_zero :
    let poly : Nat := 0x8B320000
    let init : Nat := 0x00000000
    let payload := toBitsMSB 0x1234 16
    let txCrc := runCRC crcStepMSB poly init payload
    let fcsBits := toBitsMSB (txCrc >>> 17) 15
    runCRC crcStepMSB poly init (payload ++ fcsBits) = 0x00000000 := by
  decide

/-- Zero-input preserves zero-state in both LSB and MSB modes. -/
theorem crc_zero_preserves_zero (poly : Nat) :
    crcStepLSB poly 0 false = 0 ∧ crcStepMSB poly 0 false = 0 := by
  constructor <;> simp [crcStepLSB, crcStepMSB, mask32]

end Hrpf.CRC
