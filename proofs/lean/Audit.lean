-- RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
-- SPDX-FileCopyrightText: 2021 Jorrit Rouwe
-- SPDX-FileCopyrightText: 2026 kuzar
-- SPDX-License-Identifier: MIT

import Lean

/-!
`#audit` fails if something in an imported module, except those of Lean itself, uses an axiom that is not one of the three of Lean. `sorry` and
`native_decide` are such axioms too.
-/

open Lean Elab Command

elab "#audit" : command => do
  let env ← getEnv
  let ours (name : Name) : Bool := match env.getModuleIdxFor? name with
    | none => true
    | some i => !["Init", "Std", "Lean", "Lake"].contains (toString env.header.moduleNames[i.toNat]!.getRoot)
  let names := env.constants.fold (fun names name _ => if ours name then names.push name else names) #[]
  for name in names do
    for ax in ← collectAxioms name do
      unless [``propext, ``Quot.sound, ``Classical.choice].contains ax do
        throwError "audit: {name} uses the axiom {ax}"
  logInfo m!"audit: {names.size} declarations use no other axiom"

/-- Fails if a line `name = "..."` of the file is not the name of a theorem. -/
elab "#coverage " path:str : command => do
  let mut count := 0
  for line in (← IO.FS.readFile path.getString).splitOn "\n" do
    if line.startsWith "name = " then
      let name := ((line.splitOn "\"")[1]!).toName
      match (← getEnv).find? name with
      | some (.thmInfo _) => count := count + 1
      | _ => throwError "coverage: {name} is not a theorem"
  if count = 0 then throwError "coverage: no theorems"
  logInfo m!"coverage: {count} theorems exist"
