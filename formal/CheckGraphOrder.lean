-- Check the orders and directed cycles emitted by ke_tests, without imposing a tie-break.
import GraphOrder

namespace Kinetica

def checkOrder (e : Edges) (vs xs : List Nat) : Bool :=
  decide (xs.Perm vs ∧ ∀ a ∈ vs, ∀ b ∈ vs, e a b = true → position a xs < position b xs)

theorem checkOrder_sound {e : Edges} {vs xs : List Nat}
    (h : checkOrder e vs xs = true) : Valid e vs xs := by
  unfold checkOrder at h
  obtain ⟨perm, forward⟩ := of_decide_eq_true h
  exact ⟨perm, fun a b edge => forward a edge.1 b edge.2.1 edge.2.2⟩

private def follows (e : Edges) (vs : List Nat) (target a : Nat) : List Nat → Bool
  | [] => false
  | b :: rest =>
    decide (a ∈ vs ∧ b ∈ vs ∧ e a b = true) &&
      (if rest.isEmpty then b == target else follows e vs target b rest)

private theorem follows_sound {e : Edges} {vs xs : List Nat} {target a : Nat}
    (h : follows e vs target a xs = true) : Relation.TransGen (Active e vs) a target := by
  induction xs generalizing a with
  | nil => contradiction
  | cons b rest ih =>
    rw [follows, Bool.and_eq_true] at h
    have edge : a ∈ vs ∧ b ∈ vs ∧ e a b = true := of_decide_eq_true h.1
    cases rest with
    | nil =>
      have eq : b = target := by simpa using h.2
      subst b
      exact .single edge
    | cons c cs => exact (ih h.2).head edge

def checkCycle (e : Edges) (vs : List Nat) : List Nat → Bool
  | [] => false
  | a :: xs => follows e vs a a xs

theorem checkCycle_sound {e : Edges} {vs xs : List Nat}
    (h : checkCycle e vs xs = true) : Cyclic e vs := by
  cases xs with
  | nil => contradiction
  | cons a rest => exact ⟨a, follows_sound (xs := rest) h⟩

#print axioms schedule_valid
#print axioms schedule_once
#print axioms schedule_none_iff_cycle
#print axioms schedule_exists_iff
#print axioms checkOrder_sound
#print axioms checkCycle_sound

-- Validate the case sequence too: a missing, duplicated or reordered row must fail.
private def checkLine (n mask : Nat) (line : String) : Bool := Id.run do
  let ns := List.range n
  let edge : Edges := fun a b => mask.testBit (a * n + b)
  let size :: bits :: kind :: data := line.trim.splitOn " " | return false
  if size.toNat? != some n || bits.toNat? != some mask then return false
  let some witness := data.mapM String.toNat? | return false
  match schedule edge ns with
  | some _ => return kind == "order" && checkOrder edge ns witness
  | none => return kind == "cycle" && checkCycle edge ns witness

#guard checkLine 2 2 "2 2 order 0 1"
#guard !checkLine 2 2 "2 2 order 1 0"
#guard checkLine 2 6 "2 6 cycle 0 1 0"
#guard !checkLine 2 6 "2 6 cycle 0 1"
#guard !checkLine 2 6 "2 6 cycle 0 0"

def verifyFile (file : System.FilePath) : IO Unit :=
  IO.FS.withFile file .read fun stream => do
    let mut count := 0
    for n in [1:5] do
      for mask in [0:2^(n*n)] do
        let line ← stream.getLine
        unless checkLine n mask line do
          throw (IO.userError s!"Invalid graph witness for n={n}, mask={mask}: {line.trim}")
        count := count + 1
    unless (← stream.getLine).isEmpty do throw (IO.userError "Unexpected extra graph witnesses")
    IO.println s!"Verified {count} C++ graph witnesses."

end Kinetica

def main (args : List String) : IO Unit := do
  let [path] := args | throw (IO.userError "Expected the ke_tests witness file")
  Kinetica.verifyFile path
