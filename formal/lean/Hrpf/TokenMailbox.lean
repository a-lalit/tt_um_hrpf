/-
  Hrpf/TokenMailbox.lean — Formal Proofs for 8-Slot Associative Token Mailbox
  Zero-sorry proofs of:
   1. Capacity conservation invariant: active token count <= 8 always
   2. Strict mutual exclusion: under W0 > W1 > W2 > W3 chained claiming,
      no two distinct walkers can consume the same non-broadcast slot in the same cycle
-/

namespace Hrpf.TokenMailbox

def fin8List : List (Fin 8) := [0, 1, 2, 3, 4, 5, 6, 7]

/-- Count valid slots in an 8-element boolean validity vector. -/
def countValid (v : Fin 8 → Bool) : Nat :=
  fin8List.foldl (fun acc i => if v i then acc + 1 else acc) 0

/-- Helper: folding conditional +1 over any list of length n yields <= n. -/
theorem foldl_count_le {α : Type} (p : α → Bool) (l : List α) (acc : Nat) :
    l.foldl (fun a x => if p x then a + 1 else a) acc ≤ acc + l.length := by
  induction l generalizing acc with
  | nil => simp
  | cons x xs ih =>
    simp only [List.foldl_cons, List.length_cons]
    cases p x
    · simp only [Bool.false_eq_true, ↓reduceIte]
      have h := ih acc
      omega
    · simp only [↓reduceIte]
      have h := ih (acc + 1)
      omega

/-- Capacity Conservation Theorem: Any 8-slot mailbox state has at most 8 valid tokens. -/
theorem mailbox_capacity_le_8 (v : Fin 8 → Bool) : countValid v ≤ 8 := by
  unfold countValid
  have h := foldl_count_le v fin8List 0
  simp [fin8List] at h
  exact h

/-- Priority-chained consumption claim: walker w may only claim a slot `s`
    that is NOT in the set of slots already claimed by lower-index walkers. -/
def ValidClaims (claim : Fin 4 → Option (Fin 8)) : Prop :=
  ∀ w1 w2 : Fin 4, ∀ s : Fin 8,
    w1.val < w2.val → claim w1 = some s → claim w2 ≠ some s

/-- Mutual Exclusion Theorem: Under priority-chained W0 > W1 > W2 > W3 claiming,
    no two distinct walkers can consume the same non-broadcast slot in the same cycle. -/
theorem mailbox_consume_mutex (claim : Fin 4 → Option (Fin 8)) (hValid : ValidClaims claim)
    (w1 w2 : Fin 4) (s1 s2 : Fin 8)
    (hne : w1 ≠ w2) (h1 : claim w1 = some s1) (h2 : claim w2 = some s2) :
    s1 ≠ s2 := by
  intro heq
  subst heq
  have hlt_or_gt : w1.val < w2.val ∨ w2.val < w1.val := by
    have hvne : w1.val ≠ w2.val := fun h => hne (Fin.ext h)
    omega
  rcases hlt_or_gt with hlt | hgt
  · exact hValid w1 w2 s1 hlt h1 h2
  · exact hValid w2 w1 s1 hgt h2 h1

end Hrpf.TokenMailbox
