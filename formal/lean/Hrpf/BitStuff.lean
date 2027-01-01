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

/-- Ones-only bit destuffer (structurally recursive, mirrors RTL `expect_stuff` state):
    drops the stuffed `false` bit immediately following `stuffLen` consecutive `true`s. -/
def destuffOnesAux (stuffLen : Nat) (run : Nat) (skip : Bool) : List Bool → List Bool
  | [] => []
  | b :: bs =>
    if skip then
      destuffOnesAux stuffLen 0 false bs
    else if b then
      if run + 1 = stuffLen then
        true :: destuffOnesAux stuffLen 0 true bs
      else
        true :: destuffOnesAux stuffLen (run + 1) false bs
    else
      false :: destuffOnesAux stuffLen 0 false bs

def destuffOnes (stuffLen : Nat) (run : Nat) (bits : List Bool) : List Bool :=
  destuffOnesAux stuffLen run false bits

/-- Exact round-trip invertibility for ALL stuffLen >= 1 and ALL payloads. -/
theorem bitstuff_ones_roundtrip (stuffLen : Nat) (run : Nat) (bits : List Bool) :
    destuffOnes stuffLen run (stuffOnes stuffLen run bits) = bits := by
  unfold destuffOnes
  induction bits generalizing run with
  | nil => rfl
  | cons b bs ih =>
    cases b with
    | false =>
      simp only [stuffOnes, destuffOnesAux, Bool.false_eq_true, ↓reduceIte]
      exact congrArg (List.cons false) (ih 0)
    | true =>
      by_cases h : run + 1 = stuffLen
      · simp only [stuffOnes, destuffOnesAux, h, ↓reduceIte, Bool.false_eq_true]
        exact congrArg (List.cons true) (ih 0)
      · simp only [stuffOnes, destuffOnesAux, h, ↓reduceIte, Bool.false_eq_true]
        exact congrArg (List.cons true) (ih (run + 1))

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
    simp only [stuffOnes, maxOnesRun]
    omega
  | cons b bs ih =>
    cases b with
    | false =>
      simp only [stuffOnes, maxOnesRun, Bool.false_eq_true, ↓reduceIte]
      exact Nat.max_le.mpr ⟨by omega, ih 0 (by omega)⟩
    | true =>
      by_cases h : run + 1 = stuffLen
      · simp only [stuffOnes, h, ↓reduceIte, maxOnesRun, Bool.false_eq_true]
        exact Nat.max_le.mpr ⟨by omega, Nat.max_le.mpr ⟨by omega, ih 0 (by omega)⟩⟩
      · simp only [stuffOnes, h, ↓reduceIte, maxOnesRun]
        exact Nat.max_le.mpr ⟨by omega, ih (run + 1) (by omega)⟩

end Hrpf.BitStuff
