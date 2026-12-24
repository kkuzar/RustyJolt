-- RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
-- SPDX-FileCopyrightText: 2021 Jorrit Rouwe
-- SPDX-FileCopyrightText: 2026 kuzar
-- SPDX-License-Identifier: MIT

import LargeIslandSplitter

/-!
Prints `proofs/vectors/large_island_splitter.txt`. Each case has the lines
* `case <batch size> <number of contacts> <items of a larger island before this one, or 0>`
* `items`: the bodies of all contacts, then of all constraints; `-` is no dynamic body, `!` is the non-parallel split
* `splits`: the result of `SplitMasks` for each item
* `batch <number> | <constraints> | <contacts>` for each batch of an iteration
-/

open LargeIslandSplitter

/-- The next number of a linear congruential generator, and 16 of its bits. -/
def next (state : Nat) : Nat × Nat :=
  let state := (state * 1664525 + 1013904223) % 2 ^ 32
  (state, state / 2 ^ 16)

/-- `n` items between random bodies. Some have only one dynamic body, and some constraints use the non-parallel split. -/
def randomItems (numBodies numContacts : Nat) : Nat → Nat → Nat → List Item
  | 0, _, _ => []
  | n + 1, index, state =>
    let (state, r1) := next state
    let (state, r2) := next state
    let (state, r3) := next state
    let a := r1 % numBodies
    let b := r2 % numBodies
    let nonParallel := numContacts ≤ index && r3 % 16 = 0
    let item : Item := if nonParallel || a = b || r3 % 8 = 1 then ⟨index, some a, none, nonParallel⟩
      else if r3 % 8 = 2 then ⟨index, none, some b, false⟩ else ⟨index, some a, some b, false⟩
    item :: randomItems numBodies numContacts n (index + 1) state

/-- Item `i` has the bodies of pair `i % numPairs`, so each split has `numPairs` items. -/
def pairs (numPairs n : Nat) : List Item :=
  (List.range n).map fun i => ⟨i, some (2 * (i % numPairs)), some (2 * (i % numPairs) + 1), false⟩

/-- All items have body 0. -/
def hub (n : Nat) : List Item := (List.range n).map fun i => ⟨i, some 0, some (i + 1), false⟩

/-- Splits of 31, 62 and 62 items: the first is too small, so the others get a new number. -/
def smallFirst : List Item :=
  pairs 31 31 ++ (List.range 124).map fun i =>
    ⟨31 + i, some (i % 62), some (if i < 62 then 62 + i else 138 + i), false⟩

/-- The batch size, the number of contacts, the items of the island before this one, and the items. -/
def cases : List (Nat × Nat × Nat × List Item) := (withoutIsland.map fun (b, n, items) => (b, n, 0, items)) ++ [
  (16, 50, 0, smallFirst), (32, 500, 0, pairs 32 1056), (16, 75, 300, randomItems 200 75 200 0 9)]
where withoutIsland : List (Nat × Nat × List Item) := [
  (16, 128, pairs 32 128), (16, 64, pairs 31 128), (32, 40, pairs 33 150), (16, 70, pairs 32 140), (1, 90, pairs 64 130),
  (16, 60, hub 128),
  (16, 160, randomItems 400 160 160 0 1), (16, 0, randomItems 300 0 150 0 2), (16, 75, randomItems 200 75 200 0 3),
  (32, 200, randomItems 150 200 300 0 4), (7, 60, randomItems 80 60 180 0 5), (32, 100, randomItems 3 100 130 0 6),
  (1000, 100, randomItems 250 100 220 0 7), (16, 128, randomItems 1000 128 256 0 8)]

def bodyText (body : Option Nat) : String := (body.map toString).getD "-"

def itemText (item : Item) : String :=
  s!"{bodyText item.body1},{bodyText item.body2}{if item.nonParallel then "!" else ""}"

def indexText (item : Option Item) : String := (item.map (toString ·.index)).getD "none"

def main : IO Unit := do
  for (batchSize, numContacts, before, items) in cases do
    let (contacts, constraints) := items.splitAt numContacts
    IO.println s!"case {batchSize} {numContacts} {before}"
    IO.println s!"items {" ".intercalate (items.map itemText)}"
    IO.println s!"splits {" ".intercalate ((assign contacts constraints).map (toString ·.split))}"
    -- As in `LargeIslandSplitter::new`
    let firstBatch := if before = 0 then 0 else before / batchSize + before / combineThreshold + 2
    for b in iteration contacts constraints batchSize before firstBatch do
      let words := [toString b.batch, "|"] ++ b.constraints.map indexText ++ ["|"] ++ b.contacts.map indexText
      IO.println s!"batch {" ".intercalate words}"
