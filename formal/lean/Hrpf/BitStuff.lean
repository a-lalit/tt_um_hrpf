/-
  Hrpf/BitStuff.lean — Formal Proofs for Polarity-Agnostic Bit Stuffer / Destuffer
  Zero-sorry proofs of:
   1. Exact round-trip invertibility: destuff(stuff(bits)) = bits for ALL stuffLen >= 1
      and ALL bitstreams (USB LS ones-only mode)
   2. Max run-length invariant: no run of consecutive 1s in stuffed output exceeds stuffLen
-/

namespace Hrpf.BitStuff

/-- Ones-only bit stuffer (USB LS / HDLC): inserts `false` after `stuffLen` consecutive `true`s. -/
def stuffOnes (stuffLen : Nat) (run : Nat) : List Bool → List Bool
  | [] => []
  | b :: bs =>
    if b then
      if run + 1 = stuffLen then
        true :: false :: stuffOnes stuffLen 0 bs
      else
        true :: stuffOnes stuffLen (run + 1) bs
    else
      false :: stuffOnes stuffLen 0 bs

/-- Ones-only bit destuffer: drops the stuffed `false` after `stuffLen` consecutive `true`s. -/
def destuffOnes (stuffLen : Nat) (run : Nat) : List Bool → List Bool
  | [] => []
  | b :: bs =>
    if b then
      if run + 1 = stuffLen then
        match bs with
        | [] => [true]
        | _ :: rest => true :: destuffOnes stuffLen 0 rest
      else
        true :: destuffOnes stuffLen (run + 1) bs
    else
      false :: destuffOnes stuffLen 0 bs

/-- Exact round-trip invertibility for ALL stuffLen >= 1 and ALL payloads. -/
theorem bitstuff_ones_roundtrip (stuffLen : Nat) (run : Nat) (bits : List Bool) :
    destuffOnes stuffLen run (stuffOnes stuffLen run bits) = bits := by
  induction bits generalizing run with
  | nil => rfl
  | cons b bs ih =>
    cases b with
    | false =>
      simp [stuffOnes, destuffOnes, ih]
    | true =>
      by_cases h : run + 1 = stuffLen
      · simp [stuffOnes, destuffOnes, h, ih]
      · simp [stuffOnes, destuffOnes, h, ih]

/-- Compute maximum run of consecutive `true` bits given an initial run. -/
def maxOnesRun (cur : Nat) : List Bool → Nat
  | [] => cur
  | b :: bs =>
    if b then
      Nat.max (cur + 1) (maxOnesRun (cur + 1) bs)
    else
      Nat.max cur (maxOnesRun 0 bs)

/-- Max run-length invariant: output of stuffOnes never exceeds stuffLen consecutive 1s. -/
theorem bitstuff_ones_max_run (stuffLen : Nat) (hlen : 1 ≤ stuffLen)
    (run : Nat) (hrun : run < stuffLen) (bits : List Bool) :
    maxOnesRun run (stuffOnes stuffLen run bits) ≤ stuffLen := by
  induction bits generalizing run with
  | nil =>
    simp [stuffOnes, maxOnesRun]
    omega
  | cons b bs ih =>
    cases b with
    | false =>
      simp only [stuffOnes, maxOnesRun, Bool.false_eq_true, ↓reduceIte]
      have h0 : maxOnesRun 0 (stuffOnes stuffLen 0 bs) ≤ stuffLen := ih 0 (by omega)
      omega
    | true =>
      by_cases h : run + 1 = stuffLen
      · simp only [stuffOnes, h, ↓reduceIte, maxOnesRun, Bool.false_eq_true]
        have h0 : maxOnesRun 0 (stuffOnes stuffLen 0 bs) ≤ stuffLen := ih 0 (by omega)
        omega
      · simp only [stuffOnes, h, ↓reduceIte, maxOnesRun]
        have h1 : maxOnesRun (run + 1) (stuffOnes stuffLen (run + 1) bs) ≤ stuffLen :=
          ih (run + 1) (by omega)
        omega

end Hrpf.BitStuff
