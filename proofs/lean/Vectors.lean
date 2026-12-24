-- RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
-- SPDX-FileCopyrightText: 2021 Jorrit Rouwe
-- SPDX-FileCopyrightText: 2026 kuzar
-- SPDX-License-Identifier: MIT

import Constraints
import FreeList
import HashTable
import LargeIslandSplitter
import Limits
import QuadTree
import Sorting
import TriangleTree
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

def boxText (b : QuadTree.Box) : String := s!"{b.x0},{b.y0},{b.z0},{b.x1},{b.y1},{b.z1}"

/-- The 4 children of a node with their boxes, `*` for a changed node and `-` for no child. -/
def treeText : QuadTree.Tree → String
  | .empty => "-"
  | .body id => toString id
  | .node changed box child =>
    let children := QuadTree.order.reverse.map fun i =>
      let text := treeText (child i)
      if text = "-" ∧ box i = QuadTree.nothing then text else s!"{boxText (box i)}:{text}"
    s!"({if changed then "*" else ""}{" ".intercalate children})"

/-- Boxes anywhere, with only few different centers, or in a row in which each distance is twice the one before. -/
def randomBox (style : Nat) (r : Nat → Nat) : QuadTree.Box :=
  let (x, y, z) := match style with
    | 0 => (r 0 % 200, r 1 % 200, r 2 % 200)
    | 1 => (r 0 % 3 * 10, r 1 % 2 * 10, 0)
    | _ => (2 ^ (r 0 % 20), 0, 0)
  let size := fun i => (r i % 9 : Int)
  ⟨x - 100 - size 3, y - 100 - size 4, z - 100 - size 5, x - 100 + size 3, y - 100 + size 4, z - 100 + size 5⟩

def opText : QuadTree.Op → String
  | .add bodies => " ".intercalate ("+" :: bodies.map bodyBox)
  | .move id box => s!"> {bodyBox (id, box)}"
  | .remove id => s!"- {id}"
  | .update full => s!"u {if full then 0 else 1}"
where bodyBox := fun (id, box) => s!"{id}:{boxText box}"

/-- 8 bodies in a tree of two levels. Then one leaves its own box but not that of its node, which must be marked. -/
def movesInside : List QuadTree.Op :=
  let box := fun x : Int => ⟨x, 0, 0, x + 1, 1, 1⟩
  [.add ((List.range 8).map fun i => (i, box (10 * i))), .move 0 (box 5), .update false]

/-- `case <bodies>`, then `+ <body>:<box> ...`, `> <body>:<box>` (a move), `- <body>`, `u <0 for a full rebuild>`,
`? <box> <bodies that the query finds>` and `= <tree>`. -/
def quadTrees : IO Unit := do
  for (n, numSteps, style, seed) in [(3, 30, 0, 1), (12, 50, 1, 2), (40, 60, 0, 3), (40, 40, 2, 4), (70, 30, 1, 5)] do
    IO.println s!"case {n}"
    let numbers := (randoms 65536 (30 * numSteps + 6 * n * numSteps) seed).toArray
    let mut w := QuadTree.new
    for step in List.range numSteps do
      let r := fun i => numbers.getD ((30 + 6 * n) * step + i) 0
      let bodies := (List.range n).map fun i => (i + r 0) % n
      let (inside, outside) := bodies.partition fun id => (w.boxOf id).isSome
      let box := fun i => randomBox style fun k => r (30 + 6 * i + k)
      let mut op : Option QuadTree.Op := none
      if step = 0 ∨ r 1 % 8 < 3 then
        let added := (outside.take (1 + r 2 % (n / 2))).map fun id => (id, box id)
        if !added.isEmpty then op := some (.add added)
      else if r 1 % 8 < 6 then
        if let id :: _ := inside then op := some (if r 1 % 8 = 3 then .remove id else .move id (box id))
      else
        op := some (.update (r 2 % 2 = 0))
      if let some operation := op then
        IO.println (opText operation)
        let next := QuadTree.step w operation
        let boxes := array next.boxOf n
        w := ⟨next.root, fun id => boxes.getD id none⟩
      let q := box 0
      let q := { q with x0 := q.x0 - r 3 % 200, y1 := q.y1 + r 4 % 200, z0 := q.z0 - r 5 % 200 }
      printLine "?" (boxText q :: (QuadTree.query (fun b => decide (q.overlaps b)) w.root).map toString)
      if step % 6 = 5 then IO.println s!"= {treeText w.root}"
  IO.println "case 8"
  let mut w := QuadTree.new
  for op in movesInside do
    w := QuadTree.step w op
    IO.println s!"{opText op}\n= {treeText w.root}"

open Constraints in
/-- * `steps <defaults> | <overrides of each object> = <solver steps>`, always for the velocity and the position
* `axis <bodies> <r1> <r2> <axis> <dt> <bias> <c> <stiffness> <damping>`, with `r1` and `r2` in world space
* `point <bodies> <r1> <r2>`, in the space of the bodies
* `warm <ratio> = <total> <v1> <w1> <v2> <w2>` and `solve <limits of an axis> = <the same>`
All but the steps are billionths. The bodies: the inverse mass, the diagonal of the inverse inertia, and both velocities
for each. Body 1 is turned by the quaternion (3/5, 0, 0, 4/5), body 2 by (0, 0, 5/13, 12/13). An inverse mass of 0 is a
static body, or a kinematic one if it moves. -/
def constraints : IO Unit := do
  for seed in List.range 12 do
    let (velocity, position) := (seed % 5 * 3, (seed + 2) % 4)
    let overrides := ((randoms 12 (seed % 7) seed).map (· - 2)).zip ((randoms 9 (seed % 7) (seed + 50)).map (· - 3))
    let steps := [solverSteps velocity (overrides.map (·.1)), solverSteps position (overrides.map (·.2))]
    IO.println s!"steps {velocity} {position} | {words (overrides.flatMap fun (v, p) => [v, p])} = {words steps}"
  let numbers := fun l : List Rat => " ".intercalate (l.map fun x => toString (x * 10 ^ 9).floor)
  let vector := fun a : V3 => [a.x, a.y, a.z]
  let velocities := fun v : Velocities => vector v.v1 ++ vector v.w1 ++ vector v.v2 ++ vector v.w2
  let turn1 : M3 := ⟨⟨1, 0, 0⟩, ⟨0, 7 / 25, 24 / 25⟩, ⟨0, -24 / 25, 7 / 25⟩⟩
  let turn2 : M3 := ⟨⟨119 / 169, 120 / 169, 0⟩, ⟨-120 / 169, 119 / 169, 0⟩, ⟨0, 0, 1⟩⟩
  for i in List.range 24 do
    let random := (randoms 65536 64 (100 + i)).toArray
    let small := fun k => ((random.getD k 0 % 65 : Nat) : Rat) / 16 - 2
    let positive := fun k => ((random.getD k 0 % 8 + 1 : Nat) : Rat) / 8
    let v3 := fun k => (⟨small k, small (k + 1), small (k + 2)⟩ : V3)
    let zero : V3 := ⟨0, 0, 0⟩
    let (static1, static2) := (i % 8 == 5, i % 8 == 3)
    let (fixed1, fixed2) := (static1 || i % 8 == 7, static2 || i % 8 == 6)
    let m1 := if fixed1 then 0 else positive 0
    let m2 := if fixed2 then 0 else positive 1
    let d1 : V3 := if fixed1 then zero else ⟨positive 2, positive 3, positive 4⟩
    let d2 : V3 := if fixed2 then zero else ⟨positive 5, positive 6, positive 7⟩
    let start : Velocities :=
      ⟨if static1 then zero else v3 8, if static1 then zero else v3 11,
        if static2 then zero else v3 14, if static2 then zero else v3 17⟩
    let (r1, r2) := (v3 20, v3 23)
    let b1 : Body := ⟨m1, (turn1.mul (diagonal d1)).mul turn1.transposed⟩
    let b2 : Body := ⟨m2, (turn2.mul (diagonal d2)).mul turn2.transposed⟩
    let bodies := [m1, m2] ++ vector d1 ++ vector d2 ++ velocities start
    let axis : V3 := [⟨0, 1, 0⟩, ⟨3 / 5, 4 / 5, 0⟩, ⟨2 / 3, -1 / 3, 2 / 3⟩].getD (i % 3) zero
    let (dt, bias, c) := ((1 : Rat) / 64, small 26, small 27 / 8)
    let (stiffness, damping) := ((if i % 4 = 2 then 100 * positive 28 else 0), (if 2 ≤ i % 4 then positive 29 else 0))
    let part := axisPart b1 b2 r1 r2 axis (if i % 4 < 2 then hard bias else soft dt bias c stiffness damping)
    IO.println s!"axis {numbers (bodies ++ vector r1 ++ vector r2 ++ vector axis ++ [dt, bias, c, stiffness, damping])}"
    let mut state : State := ⟨0, start⟩
    for k in List.range 6 do
      if k = 3 then
        state := part.warmStart state (3 / 4)
        IO.println s!"warm {numbers [3 / 4]} = {numbers (state.total :: velocities state.velocities)}"
      else
        let limits := if (i + k) % 3 = 0 then (0, positive (30 + k)) else if (i + k) % 3 = 1 then (-1 / 2, 1 / 4)
          else (-1000, 1000)
        state := part.solve state limits
        IO.println s!"solve {numbers [limits.1, limits.2]} = {numbers (state.total :: velocities state.velocities)}"
    IO.println s!"point {numbers (bodies ++ vector r1 ++ vector r2)}"
    let part := pointPart b1 b2 (turn1.transform r1) (turn2.transform r2)
    let mut point : PointState := ⟨zero, start⟩
    for k in List.range 3 do
      point := if k = 1 then part.warmStart point (3 / 4) else part.solve point
      let name := if k = 1 then s!"warm {numbers [3 / 4]}" else "solve"
      IO.println s!"{name} = {numbers (vector point.total ++ velocities point.velocities)}"

/-- The corners of a triangle: anywhere, all the same, far away, or in a row in which each distance is twice the one before. -/
def corners (style i : Nat) (r : Nat → Nat) : List (Int × Int × Int) :=
  let small := fun k => (r k % 19 : Int)
  match style with
  | 0 => [0, 3, 6].map fun k => (r 9 % 200 - 100 + small k, r 10 % 200 - 100 + small (k + 1), r 11 % 200 - 100 + small (k + 2))
  | 1 => [(5, -1, 0), (8, 1, 0), (8, 0, 0)] -- f32 rounds the mean of 13 such centroids up, so all go to the left
  | 2 => [0, 3, 6].map fun k => (r k % 60000 - 30000, r (k + 1) % 60000 - 30000, r (k + 2) % 60000 - 30000)
  | _ => [(2 ^ i, 0, 0), (2 ^ i, 1, 0), (2 ^ i, 0, 1)]

/-- `find_split_mean`. `sum` gives 3 times the centroid of a triangle. -/
def meanSplit (sum : Nat → Fin 3 → Int) (l : List Nat) : Option (Nat → Bool) :=
  let n : Int := l.length
  let total := fun d => (l.map (sum · d)).sum
  let deviation := fun d => n * (l.map fun i => sum i d ^ 2).sum - total d ^ 2
  let (x, y, z) := (deviation 0, deviation 1, deviation 2)
  let d : Fin 3 := if x > y then if z > x then 2 else 0 else if z > y then 2 else 1
  let total := total d
  some fun i => decide (n * sum i d < total)

/-- All visits of a walk that skips nothing: a node with its place on the stack and the boxes of its children, or a leaf. -/
def visitTexts (place : Nat) : TriangleTree.Quad → List String
  | .absent => []
  | .leaf l => [words l]
  | .node box child =>
    s!"{place}: {" ".intercalate (TriangleTree.kids.map fun k => boxText (box k))}" ::
      TriangleTree.kids.reverse.flatMap fun k => visitTexts (place + k.val) (child k)

/-- `case <triangles per leaf> <the 9 coordinates of each triangle>`, then `= <visits>` and
`? <box> <triangles of each leaf that the query visits>`. If only some centroids were on the mean, the rounding of f32
would decide where they go: no list here has that. -/
def triangleTrees : IO Unit := do
  for (most, n, style, seed) in
      [(1, 1, 0, 1), (1, 5, 0, 2), (4, 60, 0, 3), (1, 45, 0, 4), (8, 130, 0, 5), (2, 13, 1, 6), (3, 50, 2, 7), (1, 16, 3, 8)] do
    let numbers := (randoms 65536 (12 * n + 60) seed).toArray
    let triangles := (List.range n).toArray.map fun i => corners style i fun k => numbers.getD (12 * i + k) 0
    let axis := fun (d : Fin 3) (v : Int × Int × Int) => [v.1, v.2.1, v.2.2].getD d.val 0
    let values := fun i d => (triangles.getD i []).map (axis d)
    let boxes := (List.range n).toArray.map fun i =>
      let low := fun d => (values i d).foldl min 1000000
      let high := fun d => (values i d).foldl max (-1000000)
      (⟨low 0, low 1, low 2, high 0, high 1, high 2⟩ : QuadTree.Box)
    let boxOf := fun i => boxes.getD i TriangleTree.nothing
    let texts := triangles.toList.map fun t => ",".intercalate (t.map fun v => s!"{v.1},{v.2.1},{v.2.2}")
    printLine "case" (toString most :: texts)
    let some tree := TriangleTree.tree (meanSplit fun i d => (values i d).sum) most boxOf TriangleTree.packHalf n
      | throw (.userError "too deep")
    IO.println s!"= {"|".intercalate (visitTexts 0 tree)}"
    for q in List.range 10 do
      let r := fun k => (numbers.getD (12 * n + 6 * q + k) 0 : Int)
      let scale : Int := if style < 2 then 1 else 200
      let q : QuadTree.Box := ⟨(r 0 % 200 - 120) * scale, (r 1 % 200 - 150) * scale, (r 2 % 200 - 150) * scale,
        (r 0 % 200 - 120 + r 3 % 90) * scale, (r 1 % 200 - 150 + r 4 % 200) * scale, (r 2 % 200 - 150 + r 5 % 200) * scale⟩
      let found := TriangleTree.walk (TriangleTree.hits fun b => decide (q.overlaps b)) tree
      IO.println s!"? {boxText q} {"|".intercalate (found.map words)}"

open Constraints Limits in
/-- * `clamp <limits of the twist, the swing around Y and around Z> <x and w of the twist> <y, z and w of the swing> =
  <bits> <twist> <swing>`, with the sine and cosine of half of each minimum and maximum
* `<part> <inverse masses> <diagonals of the inverse inertia> <r1> <r2> <n1> <n2> <ratio> <c> <baumgarte> =
  <move and turn of body 1 and of body 2>`: a position step. The point part has the separation `r2 - r1`, and `rotation`
  the error `r1`. The bodies are turned as in `constraints`.
All but the bits are billionths. -/
def limits : IO Unit := do
  let numbers := fun l : List Rat => " ".intercalate (l.map fun x => toString (x * 10 ^ 9).floor)
  let vector := fun a : V3 => [a.x, a.y, a.z]
  let root := fun x : Rat => (List.range 40).foldl (init := (1 : Rat)) fun r _ =>
    (((r + x / r) / 2 * 10 ^ 12).floor : Rat) / 10 ^ 12
  for i in List.range 70 do
    let random := (randoms 65536 12 (300 + i)).toArray
    let r := fun k => random.getD k 0
    -- From the tangents of a quarter of the angles, in eighths
    let range := fun (state : AxisState) (low high : Int) =>
      let sin := fun t : Rat => 2 * t / (1 + t * t)
      let cos := fun t : Rat => (1 - t * t) / (1 + t * t)
      (⟨state, sin (low / 8), cos (low / 8), sin (high / 8), cos (high / 8)⟩ : AxisLimits)
    let (locked, free) := (range .locked 0 0, range .free (-8) 8)
    let limited := fun k =>
      let low : Int := (r k % 15 : Nat) - 8
      range .limited low (low + 1 + (r (k + 1) % (7 - low).toNat : Nat))
    let cone := fun k =>
      let high : Int := (r k % 7 + 1 : Nat)
      range .limited (-high) high
    let twist := [locked, free, limited 0, limited 0].getD (i % 4) free
    let (ly, lz) := [(locked, locked), (locked, limited 2), (limited 2, locked), (locked, free), (free, cone 2),
      (cone 2, cone 4), (cone 2, cone 4)].getD (i % 7) (free, free)
    let tangent := fun k => (((r k % 41 : Nat) : Rat) - 20) / 17
    let (a, b, c) := (tangent 6, tangent 7, tangent 8)
    let s := 1 + a * a + b * b
    let swing : Q4 := ⟨0, 2 * a / s, 2 * b / s, (2 - s) / s⟩
    let t : Q4 := ⟨2 * c / (1 + c * c), 0, 0, (1 - c * c) / (1 + c * c)⟩
    let (t', twistBits) := signed (clampTwist twist) t
    let (swing', swingBits) := signed (clampSwing root ly lz) swing
    let all := [twist, ly, lz].flatMap fun l => [l.sinMin, l.cosMin, l.sinMax, l.cosMax]
    IO.println (s!"clamp {numbers (all ++ [t.x, t.w, swing.y, swing.z, swing.w])} = {twistBits + 4 * swingBits} " ++
      numbers [t'.x, t'.w, swing'.y, swing'.z, swing'.w])
  let turn1 : M3 := ⟨⟨1, 0, 0⟩, ⟨0, 7 / 25, 24 / 25⟩, ⟨0, -24 / 25, 7 / 25⟩⟩
  let turn2 : M3 := ⟨⟨119 / 169, 120 / 169, 0⟩, ⟨-120 / 169, 119 / 169, 0⟩, ⟨0, 0, 1⟩⟩
  for i in List.range 42 do
    let random := (randoms 65536 24 (400 + i)).toArray
    let small := fun k => (((random.getD k 0 % 17 : Nat) : Rat) - 8) / 16
    let positive := fun k => ((random.getD k 0 % 8 + 1 : Nat) : Rat) / 8
    let v3 := fun k => (⟨small k, small (k + 1), small (k + 2)⟩ : V3)
    let part := ["axis", "angle", "point", "rotation", "independent", "gear", "rack"].getD (i % 7) ""
    -- The gear and the rack need two dynamic bodies
    let fixed := if i % 7 < 5 then i / 7 % 3 else 0
    let inertia := fun k => (⟨positive k, positive (k + 1), positive (k + 2)⟩ : V3)
    let (m1, d1) := if fixed = 1 then (0, zero) else (positive 0, inertia 2)
    let (m2, d2) := if fixed = 2 then (0, zero) else (positive 1, inertia 5)
    let b1 : Body := ⟨m1, (turn1.mul (diagonal d1)).mul turn1.transposed⟩
    let b2 : Body := ⟨m2, (turn2.mul (diagonal d2)).mul turn2.transposed⟩
    let axes : List V3 := [⟨0, 1, 0⟩, ⟨3 / 5, 4 / 5, 0⟩, ⟨2 / 3, -1 / 3, 2 / 3⟩]
    let (r1, r2, n1, n2) := (v3 8, v3 11, axes.getD (i % 3) zero, axes.getD (i / 3 % 3) zero)
    let (ratio, c, baumgarte) := (2 * positive 14, small 15, positive 16 / 2)
    let row := fun j : Row => j.correct b1 b2 c baumgarte
    let step := match part with
      | "axis" => row (axisRow r1 r2 n1)
      | "angle" => row (angleRow n1)
      | "point" => pointCorrect b1 b2 r1 r2 (sub r2 r1) baumgarte
      | "rotation" => rotationCorrect b1 b2 r1 baumgarte
      | "independent" => row (independentRow r1 n1 r2 n2 ratio)
      | "gear" => row (gearRow n1 n2 ratio)
      | _ => row (rackRow n1 n2 ratio)
    let input := [m1, m2] ++ [d1, d2, r1, r2, n1, n2].flatMap vector ++ [ratio, c, baumgarte]
    IO.println s!"{part} {numbers input} = {numbers ([step.v1, step.w1, step.v2, step.w2].flatMap vector)}"

def main : List String → IO Unit
  | ["large_island_splitter"] => batches
  | ["islands"] => islands
  | ["quad_tree"] => quadTrees
  | ["constraints"] => constraints
  | ["limits"] => limits
  | ["sorts"] => sorts
  | ["hash_table"] => hashTables
  | ["free_list"] => freeLists
  | ["triangle_tree"] => triangleTrees
  | _ => throw (.userError "usage: Vectors.lean <name of a file in proofs/vectors>")
