-- RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
-- SPDX-FileCopyrightText: 2021 Jorrit Rouwe
-- SPDX-FileCopyrightText: 2026 kuzar
-- SPDX-License-Identifier: MIT

import FreeList
import HashTable
import LargeIslandSplitter
import Sorting
import UnionFind

/-! `Vectors.lean <name>` prints the file with this name in `proofs/vectors`, for the tests `lean_vectors.rs`. -/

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

/-- Each case has the lines
* `case <batch size> <number of contacts> <items of a larger island before this one, or 0>`
* `items`: the bodies of all contacts, then of all constraints; `-` is no dynamic body, `!` is the non-parallel split
* `splits`: the result of `SplitMasks` for each item
* `batch <number> | <constraints> | <contacts>` for each batch of an iteration -/
def batches : IO Unit := do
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

/-- The next random numbers below `n`. -/
def randoms (n : Nat) : Nat → Nat → List Nat
  | 0, _ => []
  | count + 1, state => let (state, r) := next state; r % n :: randoms n count state

/-- Calculates the first `n` elements now. Without this, each step makes the next one slower. -/
def array (f : Nat → α) (n : Nat) : Array α := (List.range n).toArray.map f

def words (l : List Nat) : String := " ".intercalate (l.map toString)

def printLine (name : String) (values : List String) : IO Unit := IO.println (" ".intercalate (name :: values))

/-- `case <bodies>`, `links` (the calls of `link_bodies`) and `islands` (the bodies of each root). -/
def islands : IO Unit := do
  for (n, numCalls, seed) in [(1, 0, 0), (10, 5, 1), (10, 40, 2), (60, 30, 3), (60, 45, 4), (200, 150, 5), (200, 190, 6)] do
    let numbers := randoms (n + 1) (2 * numCalls) seed
    let calls := (List.range numCalls).map fun i => (numbers.getD (2 * i) 0, numbers.getD (2 * i + 1) 0)
    let links := calls.foldl (init := array id n) fun (a : Array Nat) call =>
      array (UnionFind.link n (fun i => a.getD i 0) call.1 call.2) n
    let roots := (List.range n).map (UnionFind.root fun i => links.getD i 0)
    let island := fun r => words ((List.range n).filter fun i => roots.getD i 0 = r)
    IO.println s!"case {n}"
    printLine "links" (calls.map fun (a, b) => s!"{a},{b}")
    IO.println s!"islands {"|".intercalate (((List.range n).filter fun i => roots.getD i 0 = i).map island)}"

/-- `keys`, then the numbers of the elements after each algorithm. `less` compares only the keys. -/
def sorts : IO Unit := do
  let sizes := [0, 1, 2, 3, 10, 32, 33, 34, 65, 100, 200, 300]
  let random := sizes.flatMap fun n => [randoms 3 n n, randoms 65536 n (n + 1)]
  let special := [33, 150].flatMap fun n => [List.replicate n 0, List.range n, (List.range n).reverse]
  for keys in random ++ special do
    let n := keys.length
    let elements := keys.zipIdx
    let less := fun (a b : Nat × Nat) => decide (a.1 < b.1)
    let pushed := (List.range n).foldl (init := elements.toArray) fun (a : Array (Nat × Nat)) i =>
      array (Sorting.push less (fun k => a.getD k (0, 0)) (i + 1)) n
    let popped := (List.range n).foldl (init := pushed) fun (a : Array (Nat × Nat)) i =>
      array (Sorting.pop less (fun k => a.getD k (0, 0)) (n - i)) n
    printLine "keys" (keys.map toString)
    printLine "insertion" ((Sorting.insertionSort less elements).map (toString ·.2))
    printLine "quick" ((Sorting.quickSort less n elements).map (toString ·.2))
    printLine "push" (pushed.toList.map (toString ·.2))
    printLine "pop" (popped.toList.map (toString ·.2))

/-- `case <buckets>`, then `+ <key> <value> <hash>`, `- <key> <hash>` and `? <key> <hash> <value or ->`. The line `=` has
the keys in the order of the buckets. -/
def hashTables : IO Unit := do
  -- The second hash has long searches: few first buckets and few tags
  let hashes : List (Nat → Nat) := [fun k => k * 2654435769 % 2 ^ 32, fun k => k % 3 * 128 + k % 2]
  let random := [(1, 12, 80, 1), (1, 20, 60, 2), (2, 30, 150, 3), (4, 60, 250, 4)].flatMap
    fun (groups, numKeys, numSteps, seed) =>
      let numbers := (randoms 65536 (2 * numSteps) seed).toArray
      let steps := (List.range numSteps).map fun i => (numbers.getD (2 * i) 0 % numKeys, numbers.getD (2 * i + 1) 0 % 8)
      hashes.map fun hash => (groups, hash, steps)
  -- Erases one of `n` buckets in a row: from 16 on it stays marked, so the last key goes there and not to bucket 31
  let rows := [14, 15, 16, 17].map fun n =>
    (2, (fun k : Nat => k * 129), (List.range n).map (fun k => (k, 0)) ++ [(5, 4), (31, 0)])
  let cases : List (Nat × (Nat → Nat) × List (Nat × Nat)) := random ++ rows
  for (groups, hash, steps) in cases do
    let mut s : HashTable.Table Nat Nat := HashTable.new groups
    IO.println s!"case {s.buckets}"
    for ((key, action), step) in steps.zipIdx do
      if action < 4 then
        if 0 < s.loadLeft then
          s := HashTable.tryEmplace hash s key step
          IO.println s!"+ {key} {step} {hash key}"
      else if action < 7 then
        s := HashTable.erase hash s key
        IO.println s!"- {key} {hash key}"
      else
        IO.println s!"? {key} {hash key} {bodyText (HashTable.find hash s key)}"
      let control := array s.control s.buckets
      let data := array s.data s.buckets
      s := { s with control := fun i => control.getD i .empty, data := fun i => data.getD i none }
      if step % 10 = 9 || step + 1 = steps.length then
        printLine "=" ((List.range s.buckets).filterMap fun i => (s.data i).map (toString ·.1))

/-- `case <objects>`, then `+ <index or ->` for `construct_object` and `- <index>` for `destruct_object`. -/
def freeLists : IO Unit := do
  for (capacity, numSteps, seed) in [(1, 10, 1), (8, 100, 2), (50, 200, 3)] do
    IO.println s!"case {capacity}"
    let mut p := FreeList.new capacity
    let mut used : List Nat := []
    let mut state := seed
    for _ in List.range numSteps do
      let (state1, r1) := next state
      let (state2, r2) := next state1
      state := state2
      if r1 % 5 < 3 || used.isEmpty then
        let (index, p1) := FreeList.construct p
        p := p1
        used := used ++ index.toList
        IO.println s!"+ {bodyText index}"
      else
        let index := used.getD (r2 % used.length) 0
        p := FreeList.destruct p index
        used := used.erase index
        IO.println s!"- {index}"

def main : List String → IO Unit
  | ["large_island_splitter"] => batches
  | ["islands"] => islands
  | ["sorts"] => sorts
  | ["hash_table"] => hashTables
  | ["free_list"] => freeLists
  | _ => throw (.userError "usage: Vectors.lean <name of a file in proofs/vectors>")
