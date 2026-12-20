-- Check the saved robot dependencies and the neutral-command contract.
import GraphOrder
import Lean.Data.Json

namespace Kinetica.DepthGuard

-- Integer evidence exported by the pilot, including negative sentinel values.
structure Evidence where
  ageMs : Int
  validPct : Int
  aheadMm : Int

def permits (s : Evidence) : Bool :=
  decide (0 ≤ s.ageMs ∧ s.ageMs ≤ 300 ∧ 35 ≤ s.validPct ∧ s.validPct ≤ 100 ∧ 450 < s.aheadMm)

-- The candidate can be any pair after speed limiting. Missing evidence includes
-- a failed finite-value check. This contract does not set either motor speed.
def command {α : Type} [Zero α] (s : Option Evidence) (candidate : α × α) : α × α :=
  if s.any permits then candidate else (0, 0)

def Admissible (s : Option Evidence) : Prop :=
  ∃ d, s = some d ∧ 0 ≤ d.ageMs ∧ d.ageMs ≤ 300 ∧
    35 ≤ d.validPct ∧ d.validPct ≤ 100 ∧ 450 < d.aheadMm

-- State both cases. An interlock that permanently outputs zero must fail this contract.
theorem command_contract {α : Type} [Zero α] (s : Option Evidence) (c : α × α) :
    (Admissible s → command s c = c) ∧ (¬ Admissible s → command s c = (0, 0)) := by
  cases s with
  | none => simp [Admissible, command]
  | some d =>
    have equivalent : Admissible (some d) ↔ permits d = true := by
      simp [Admissible, permits]
    rw [equivalent]
    cases h : permits d <;> simp [command, h]

theorem nonzero_iff {α : Type} [Zero α] (s : Option Evidence) (c : α × α) :
    command s c ≠ (0, 0) ↔ Admissible s ∧ c ≠ (0, 0) := by
  obtain ⟨pass, block⟩ := command_contract s c
  by_cases ok : Admissible s
  · simp [ok, pass ok]
  · simp [ok, block ok]

#print axioms command_contract
#print axioms nonzero_iff
#guard command (some ⟨300, 35, 451⟩) (1, -1) == ((1, -1) : Int × Int)
#guard command (some ⟨301, 35, 451⟩) (1, -1) == ((0, 0) : Int × Int)
#guard command (some ⟨300, 35, 450⟩) (1, -1) == ((0, 0) : Int × Int)

-- Read the checked-in graph, so changing a wire changes the checked relation.
def checkScene (source : String) : Except String (List Nat) := do
  let doc ← Lean.Json.parse source
  let nodes ← (← doc.getObjVal? "nodes").getArr?
  let wires ← (← doc.getObjVal? "wires").getArr?
  let ids ← nodes.toList.mapM fun n => n.getObjValAs? Nat "id"
  let pairs ← wires.toList.mapM fun w => do
    return (← w.getObjValAs? Nat "from", ← w.getObjValAs? Nat "to")
  unless ids.length == 13 && pairs.length == 21 && decide ids.Nodup do
    throw "Unexpected depth robot graph or duplicate node identifiers"
  unless pairs.all (fun (a, b) => ids.contains a && ids.contains b) do
    throw "Unknown wire endpoint"
  let some order := schedule (fun a b => pairs.contains (a, b)) ids
    | throw "Cyclic depth robot graph"
  return order

end Kinetica.DepthGuard

def main (args : List String) : IO Unit := do
  -- Feed the same finite boundary cases to the Python implementation.
  if args == ["cases"] then
    for age in ([-1, 0, 299, 300, 301] : List Int) do
      for valid in ([-1, 0, 34, 35, 99, 100, 101] : List Int) do
        for ahead in ([-1, 0, 449, 450, 451, 899, 900, 901, 3500] : List Int) do
          let evidence := Kinetica.DepthGuard.Evidence.mk age valid ahead
          let (_, turn) := Kinetica.DepthGuard.command (some evidence) (1, 1)
          IO.println s!"case {age} {valid} {ahead} {turn}"
    return
  let [path] := args | throw (IO.userError "Expected a graph document")
  match Kinetica.DepthGuard.checkScene (← IO.FS.readFile path) with
  | .error reason => throw (IO.userError reason)
  | .ok order => IO.println s!"DepthGuard order: {order}"
