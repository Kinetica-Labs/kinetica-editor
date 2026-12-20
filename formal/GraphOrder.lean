-- Kinetica G4: one tick of a finite dependency graph, without external devices.
import Mathlib.Logic.Relation

namespace Kinetica

abbrev Edges := Nat → Nat → Bool

-- Multiple wires between the same vertices impose one precedence constraint.
def Active (e : Edges) (vs : List Nat) (a b : Nat) : Prop :=
  a ∈ vs ∧ b ∈ vs ∧ e a b = true

-- Transitive closure requires at least one edge. The empty path is not a cycle.
open Relation (TransGen)

def Cyclic (e : Edges) (vs : List Nat) : Prop :=
  ∃ a, TransGen (Active e vs) a a

def position (a : Nat) : List Nat → Nat
  | [] => 0
  | x :: xs => if a = x then 0 else (position a xs).succ

def Valid (e : Edges) (vs order : List Nat) : Prop :=
  order.Perm vs ∧ ∀ a b, Active e vs a b → position a order < position b order

-- Executable reference. Source ties follow list order, not the C++ queue policy.
def ready (e : Edges) (vs : List Nat) (x : Nat) : Bool :=
  vs.all fun y => !(e y x)

private def run (e : Edges) : Nat → List Nat → Option (List Nat)
  | _, [] => some []
  | 0, _ :: _ => none
  | fuel + 1, v :: vs =>
    match (v :: vs).find? (ready e (v :: vs)) with
    | none => none
    | some x => (run e fuel ((v :: vs).erase x)).map (x :: ·)

def schedule (e : Edges) (vs : List Nat) : Option (List Nat) :=
  run e vs.length vs

variable {e : Edges} {vs order : List Nat}

theorem valid_excludes_cycle (h : Valid e vs order) : ¬ Cyclic e vs := by
  have increases : ∀ {a b}, TransGen (Active e vs) a b → position a order < position b order := by
    intro a b path
    induction path using TransGen.trans_induction_on with
    | base edge => exact h.2 _ _ edge
    | ih _ _ left right => exact Nat.lt_trans left right
  rintro ⟨a, loop⟩
  exact Nat.lt_irrefl _ (increases loop)

private theorem prepend {x : Nat} (hx : x ∈ vs) (free : ready e vs x = true)
    (rest : Valid e (vs.erase x) order) : Valid e vs (x :: order) := by
  refine ⟨(List.Perm.cons x rest.1).trans (List.perm_cons_erase hx).symm, ?_⟩
  rintro a b ⟨ha, hb, hab⟩
  have bx : b ≠ x := by
    intro eq
    subst b
    have blocked := List.all_eq_true.mp free a ha
    simp [hab] at blocked
  by_cases ax : a = x
  · simp [position, ax, bx]
  · have earlier := rest.2 a b
      ⟨(List.mem_erase_of_ne ax).mpr ha, (List.mem_erase_of_ne bx).mpr hb, hab⟩
    simpa [position, ax, bx] using Nat.succ_lt_succ earlier

private theorem run_valid {fuel : Nat} (h : run e fuel vs = some order) :
    Valid e vs order := by
  induction fuel generalizing vs order with
  | zero =>
    cases vs with
    | nil => simp [run] at h; subst order; simp [Valid, Active]
    | cons => simp [run] at h
  | succ fuel ih =>
    cases vs with
    | nil => simp [run] at h; subst order; simp [Valid, Active]
    | cons v tail =>
      rw [run] at h
      split at h
      · contradiction
      · rename_i x found
        cases rest : run e fuel ((v :: tail).erase x) with
        | none => simp [rest] at h
        | some xs =>
          simp [rest] at h
          subst order
          exact prepend (List.mem_of_find?_eq_some found) (List.find?_some found) (ih rest)

-- A minimal element of the nonempty subset under strict reachability.
private theorem minimal {r : Nat → Nat → Prop} (acyclic : ∀ a, ¬ TransGen r a a)
    (v : Nat) (tail : List Nat) :
    ∃ x ∈ v :: tail, ∀ y ∈ v :: tail, ¬ TransGen r y x := by
  induction tail generalizing v with
  | nil =>
    refine ⟨v, by simp, ?_⟩
    simpa using acyclic v
  | cons w rest ih =>
    obtain ⟨x, hx, first⟩ := ih w
    by_cases vx : TransGen r v x
    · refine ⟨v, by simp, ?_⟩
      intro y hy yv
      rcases List.mem_cons.mp hy with eq | mem
      · subst y; exact acyclic v yv
      · exact first y mem (yv.trans vx)
    · refine ⟨x, List.mem_cons.mpr (.inr hx), ?_⟩
      intro y hy
      rcases List.mem_cons.mp hy with eq | mem
      · subst y; exact vx
      · exact first y mem

-- Removing a ready vertex keeps the remaining vertices inside the original DAG.
private theorem run_complete (acyclic : ¬ Cyclic e vs) (fuel : Nat) (todo : List Nat)
    (sub : todo ⊆ vs) (bound : todo.length ≤ fuel) :
    ∃ xs, run e fuel todo = some xs := by
  induction fuel generalizing todo with
  | zero =>
    cases todo with
    | nil => exact ⟨[], rfl⟩
    | cons => simp at bound
  | succ fuel ih =>
    cases todo with
    | nil => exact ⟨[], rfl⟩
    | cons v tail =>
      rw [run]
      split
      · rename_i noSource
        obtain ⟨x, hx, first⟩ := minimal (r := Active e vs)
          (fun a path => acyclic ⟨a, path⟩) v tail
        apply False.elim
        apply List.find?_eq_none.mp noSource x hx
        apply List.all_eq_true.mpr
        intro y hy
        have absent : ¬ e y x = true := fun edge =>
          first y hy (.single ⟨sub hy, sub hx, edge⟩)
        simp [absent]
      · rename_i x found
        have smaller : ((v :: tail).erase x).length ≤ fuel := by
          rw [List.length_erase_of_mem (List.mem_of_find?_eq_some found)]
          exact Nat.le_of_succ_le_succ bound
        obtain ⟨xs, done⟩ := ih _ (List.Subset.trans (List.erase_subset x _) sub) smaller
        exact ⟨x :: xs, by simp [done]⟩

theorem schedule_valid (h : schedule e vs = some order) : Valid e vs order :=
  run_valid h

theorem schedule_once (unique : vs.Nodup) (h : schedule e vs = some order) :
    order.Nodup := (schedule_valid h).1.symm.nodup unique

theorem schedule_none_iff_cycle : schedule e vs = none ↔ Cyclic e vs := by
  constructor
  · intro rejected
    apply Classical.byContradiction
    intro acyclic
    obtain ⟨xs, done⟩ := run_complete acyclic vs.length vs (List.Subset.refl vs) (Nat.le_refl _)
    unfold schedule at rejected
    rw [done] at rejected
    contradiction
  · intro cycle
    cases h : schedule e vs with
    | none => rfl
    | some xs => exact False.elim (valid_excludes_cycle (schedule_valid h) cycle)

theorem schedule_exists_iff : (∃ order, Valid e vs order) ↔ ¬ Cyclic e vs := by
  constructor
  · rintro ⟨xs, valid⟩
    exact valid_excludes_cycle valid
  · intro acyclic
    obtain ⟨xs, h⟩ := run_complete acyclic vs.length vs (List.Subset.refl vs) (Nat.le_refl _)
    exact ⟨xs, schedule_valid h⟩

-- Reuse the same vertex IDs as the SDK/editor rejection tests.
private def exampleEdges (edges : List (Nat × Nat)) : Edges :=
  fun a b => edges.contains (a, b)

example : schedule (exampleEdges []) [] = some [] := by decide
example : schedule (exampleEdges [(7, 7)]) [7] = none := by decide
example : schedule (exampleEdges [(7, 1), (7, 11), (11, 17), (17, 7)]) [1, 7, 11, 17] = none := by decide
example : schedule (exampleEdges [(2, 3), (1, 2), (1, 2), (3, 4)]) [3, 2, 1] = some [1, 2, 3] := by decide

end Kinetica
