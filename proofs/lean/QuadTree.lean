-- RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
-- SPDX-FileCopyrightText: 2021 Jorrit Rouwe
-- SPDX-FileCopyrightText: 2026 kuzar
-- SPDX-License-Identifier: MIT

import Arrays

/-!
A model of `crates/rustyjolt-physics/src/broad_phase/quad_tree.rs` for one thread. A coordinate is a whole number, so
there is no NaN and no rounding. A node contains its children, where Rust has their indices and links to the parents.
-/

namespace QuadTree
open Arrays

structure Box where
  (x0 y0 z0 x1 y1 z1 : Int)
deriving DecidableEq

def Box.contains (a b : Box) : Prop :=
  a.x0 ≤ b.x0 ∧ a.y0 ≤ b.y0 ∧ a.z0 ≤ b.z0 ∧ b.x1 ≤ a.x1 ∧ b.y1 ≤ a.y1 ∧ b.z1 ≤ a.z1

instance (a b : Box) : Decidable (a.contains b) := by
  unfold Box.contains
  infer_instance

/-- `aabox4_vs_box` -/
def Box.overlaps (a b : Box) : Prop :=
  a.x0 ≤ b.x1 ∧ a.y0 ≤ b.y1 ∧ a.z0 ≤ b.z1 ∧ b.x0 ≤ a.x1 ∧ b.y0 ≤ a.y1 ∧ b.z0 ≤ a.z1

instance (a b : Box) : Decidable (a.overlaps b) := by
  unfold Box.overlaps
  infer_instance

/-- `encapsulate_box` -/
def union (a b : Box) : Box :=
  ⟨min a.x0 b.x0, min a.y0 b.y0, min a.z0 b.z0, max a.x1 b.x1, max a.y1 b.y1, max a.z1 b.z1⟩

/-- `LARGE_FLOAT` -/
def large : Int := 999999986991104

/-- `EMPTY` -/
def nothing : Box := ⟨large, large, large, -large, -large, -large⟩

/-- `EVERYTHING` -/
def everything : Box := ⟨-large, -large, -large, large, large, large⟩

/-- A child of a node. -/
inductive Tree
  | empty
  | body (id : Nat)
  | node (changed : Bool) (box : Fin 4 → Box) (child : Fin 4 → Tree)

/-- Four results, which the program calculates only once. -/
structure Four (α : Type) where
  (a b c d : α)

def Four.get (s : Four α) : Fin 4 → α
  | 0 => s.a
  | 1 => s.b
  | 2 => s.c
  | 3 => s.d

def each (f : Fin 4 → α) : Four α := ⟨f 0, f 1, f 2, f 3⟩

def Four.any (s : Four Bool) : Bool := s.a || s.b || s.c || s.d

/-- A box and what is in it. -/
abbrev Item := Box × Tree

def noItem : Item := (nothing, .empty)

def isEmpty : Tree → Bool
  | .empty => true
  | _ => false

/-- `get_node_bounds` -/
def around (box : Fin 4 → Box) : Box := union (union (union (box 0) (box 1)) (box 2)) (box 3)

/-- The last child that a query puts on its stack is the first that it takes. -/
def order : List (Fin 4) := [3, 2, 1, 0]

/-- `collide` without a filter: the bodies in the order in which they are found. -/
def query (test : Box → Bool) : Tree → List Nat
  | .empty => []
  | .body id => [id]
  | .node _ box child => order.flatMap fun i => if test (box i) = true then query test (child i) else []

/-- If the box of a child must grow. -/
def grows (r : Tree × Bool × Bool) (old new : Box) : Bool := r.2.2 && !decide (old.contains new)

/-- `notify_bodies_aabb_changed` for one body. Also tells if a node was marked as changed, and if a box grew, so that
the one above must be looked at. -/
def notify (id : Nat) (new : Box) : Tree → Tree × Bool × Bool
  | .empty => (.empty, false, false)
  | .body j => (.body j, false, j == id)
  | .node changed box child =>
    let r := each fun i => notify id new (child i)
    let grown := each fun i => grows (r.get i) (box i) new
    let marked := grown.any || (each fun i => (r.get i).2.1).any
    (.node (changed || marked) (each fun i => if grown.get i = true then union (box i) new else box i).get
      (each fun i => (r.get i).1).get, marked, grown.any)

/-- `remove_bodies` for one body. Also tells if it was there. -/
def remove (id : Nat) : Tree → Tree × Bool
  | .empty => (.empty, false)
  | .body j => if j = id then (.empty, true) else (.body j, false)
  | .node changed box child =>
    let r := each fun i => remove id (child i)
    let marked := (each fun i => (r.get i).2).any
    (.node (changed || marked) (each fun i => if isEmpty (r.get i).1 = true then nothing else box i).get
      (each fun i => (r.get i).1).get, marked)

/-- The loop of `partition`: those with `p` go to the first list. -/
def part (p : α → Bool) : Nat → List α → List α × List α
  | 0, l => ([], l)
  | _ + 1, [] => ([], [])
  | fuel + 1, a :: rest =>
    if p a = true then (a :: (part p fuel rest).1, (part p fuel rest).2)
    else match rest.reverse.dropWhile fun x => !p x with
      | [] => ([], a :: rest)
      | b :: middle =>
        let r := part p fuel middle.reverse
        (b :: r.1, r.2 ++ a :: (rest.reverse.takeWhile fun x => !p x).reverse)

/-- Twice the center of a box. -/
def center (b : Box) : Fin 3 → Int
  | 0 => b.x0 + b.x1
  | 1 => b.y0 + b.y1
  | 2 => b.z0 + b.z1

/-- On which side of the split an item is. All numbers are 4 times those in Rust, so they are whole. -/
def isLow (l : List Item) : Item → Bool :=
  let low := fun d => l.foldl (fun v x => min v (center x.1 d)) (2 * large)
  let high := fun d => l.foldl (fun v x => max v (center x.1 d)) (-2 * large)
  let size := fun d => high d - low d
  let d : Fin 3 := if size 1 < size 0 then if size 0 < size 2 then 2 else 0 else if size 1 < size 2 then 2 else 1
  let split := low d + high d
  fun x => decide (2 * center x.1 d < split)

/-- `partition` -/
def halves (l : List Item) : List Item × List Item :=
  if l.length ≤ 4 then l.splitAt (l.length / 2)
  else
    let r := part (isLow l) l.length l
    (r.1 ++ r.2).splitAt (if 0 < r.1.length ∧ r.1.length < l.length then r.1.length else l.length / 2)

/-- `partition4` -/
def groups (l : List Item) : Four (List Item) :=
  let h := halves l
  let first := halves h.1
  let second := halves h.2
  ⟨first.1, first.2, second.1, second.2⟩

/-- `build_node`. `fuel` is not less than the number of items. -/
def build (maxDepthMarkChanged : Nat) : Nat → Nat → List Item → Item
  | 0, _, _ => noItem
  | fuel + 1, depth, l =>
    if l.length < 2 then l.headD noItem
    else
      let g := groups l
      let r := each fun i => build maxDepthMarkChanged fuel (depth + 1) (g.get i)
      let box := each fun i => (r.get i).1
      (around box.get, .node (decide (depth < maxDepthMarkChanged)) box.get (each fun i => (r.get i).2).get)

/-- `try_create_new_root` -/
def newRoot (old : Tree) (leaf : Item) : Tree :=
  .node true (Four.mk everything leaf.1 nothing nothing).get (Four.mk old leaf.2 .empty .empty).get

/-- `add_bodies_finalize`: `try_insert_leaf` looks only at the root. -/
def insert (leaf : Item) : Tree → Tree
  | .node changed box child =>
    match [0, 1, 2, 3].find? fun i => isEmpty (child i) with
    | some i => .node true (upd box i leaf.1) (upd child i leaf.2)
    | none => newRoot (.node changed box child) leaf
  | old => newRoot old leaf

/-- The bodies and the nodes that did not change. -/
def collect (boxOf : Nat → Option Box) (full : Bool) : Tree → List Item
  | .empty => []
  | .body id => [((boxOf id).getD nothing, .body id)]
  | .node changed box child =>
    if (full || changed) = true then order.flatMap fun i => collect boxOf full (child i)
    else [(around box, .node changed box child)]

/-- The root must be a node. -/
def asRoot : Item → Tree
  | (_, .node changed box child) => .node changed box child
  | (box, t) => .node false (Four.mk box nothing nothing nothing).get (Four.mk t .empty .empty .empty).get

structure World where
  root : Tree
  /-- The box that a body has now, `none` when it is not added. -/
  boxOf : Nat → Option Box

def new : World := ⟨.node false (fun _ => nothing) (fun _ => .empty), fun _ => none⟩

inductive Op
  | add (bodies : List (Nat × Box))
  /-- A new box for the body and `notify_bodies_aabb_changed` -/
  | move (id : Nat) (box : Box)
  | remove (id : Nat)
  /-- `update_prepare` and `update_finalize` -/
  | update (full : Bool)

def step (w : World) : Op → World
  | .add bodies =>
    let boxOf := bodies.foldl (fun f x => upd f x.1 (some x.2)) w.boxOf
    let items := bodies.map fun x => ((boxOf x.1).getD nothing, .body x.1)
    ⟨insert (build 0 items.length 0 items) w.root, boxOf⟩
  | .move id box => ⟨(notify id box w.root).1, upd w.boxOf id (some box)⟩
  | .remove id => ⟨(remove id w.root).1, upd w.boxOf id none⟩
  | .update full =>
    let items := collect w.boxOf full w.root
    ⟨asRoot (build 5 items.length 0 items), w.boxOf⟩

/-- What the caller must do: add only bodies that are not there, move only those that are, and no box beyond `large`. -/
def Allowed (w : World) : Op → Prop
  | .add bodies => ∀ x ∈ bodies, w.boxOf x.1 = none ∧ everything.contains x.2
  | .move id box => w.boxOf id ≠ none ∧ everything.contains box
  | _ => True

/-- The states after any such operations. -/
inductive Reachable : World → Prop
  | new : Reachable new
  | step {w : World} (op : Op) : Reachable w → Allowed w op → Reachable (step w op)

/-- The body is in the tree. -/
def Has (id : Nat) : Tree → Prop
  | .empty => False
  | .body j => j = id
  | .node _ _ child => ∃ i, Has id (child i)

/-- The box contains the box of the body now, or those of all children of the node. -/
def Covers (boxOf : Nat → Option Box) (b : Box) : Tree → Prop
  | .empty => True
  | .body id => ∀ c, boxOf id = some c → b.contains c
  | .node _ box child => ∀ i, child i ≠ .empty → b.contains (box i)

/-- This is so for each child in the tree. -/
def Good (boxOf : Nat → Option Box) : Tree → Prop
  | .node _ box child => ∀ i, everything.contains (box i) ∧ Covers boxOf (box i) (child i) ∧ Good boxOf (child i)
  | _ => True

def GoodItem (boxOf : Nat → Option Box) (x : Item) : Prop :=
  everything.contains x.1 ∧ Covers boxOf x.1 x.2 ∧ Good boxOf x.2

/-! Boxes -/

theorem contains_refl (a : Box) : a.contains a := by
  simp only [Box.contains]
  omega

theorem contains_trans {a b c : Box} (h1 : a.contains b) (h2 : b.contains c) : a.contains c := by
  simp only [Box.contains] at *
  omega

theorem union_left (a b : Box) : (union a b).contains a := by
  simp only [Box.contains, union]
  omega

theorem union_right (a b : Box) : (union a b).contains b := by
  simp only [Box.contains, union]
  omega

theorem union_least {a b c : Box} (h1 : c.contains a) (h2 : c.contains b) : c.contains (union a b) := by
  simp only [Box.contains, union] at *
  omega

theorem everything_nothing : everything.contains nothing := by decide

theorem all4 {p : Fin 4 → Prop} (h0 : p 0) (h1 : p 1) (h2 : p 2) (h3 : p 3) (i : Fin 4) : p i :=
  match i with
  | 0 => h0
  | 1 => h1
  | 2 => h2
  | 3 => h3

theorem get_each (f : Fin 4 → α) : (each f).get = f :=
  funext (all4 (p := fun i => (each f).get i = f i) rfl rfl rfl rfl)

theorem any_false {f : Fin 4 → Bool} (h : (each f).any = false) (i : Fin 4) : f i = false := by
  simp only [each, Four.any, Bool.or_eq_false_iff] at h
  exact all4 (p := fun i => f i = false) h.1.1.1 h.1.1.2 h.1.2 h.2 i

theorem around_contains (box : Fin 4 → Box) (i : Fin 4) : (around box).contains (box i) :=
  all4 (p := fun i => (around box).contains (box i))
    (contains_trans (union_left _ _) (contains_trans (union_left _ _) (union_left _ _)))
    (contains_trans (union_left _ _) (contains_trans (union_left _ _) (union_right _ _)))
    (contains_trans (union_left _ _) (union_right _ _)) (union_right _ _) i

theorem mem_order (i : Fin 4) : i ∈ order := by
  revert i
  decide

/-! Queries -/

theorem Covers.mono {f : Nat → Option Box} {a b : Box} (h : a.contains b) {t : Tree} (c : Covers f b t) :
    Covers f a t := by
  cases t with
  | empty => trivial
  | body j => exact fun x hx => contains_trans h (c x hx)
  | node _ _ _ => exact fun i hi => contains_trans h (c i hi)

theorem ne_empty {id : Nat} {t : Tree} (h : Has id t) : t ≠ .empty := fun e => by
  rw [e] at h
  exact h

/-- A box contains the boxes of all bodies below it. -/
theorem covers_body {f : Nat → Option Box} {id : Nat} {c : Box} (hc : f id = some c) (t : Tree) :
    ∀ b, Good f t → Covers f b t → Has id t → b.contains c := by
  induction t with
  | empty => exact fun _ _ _ h => h.elim
  | body j => exact fun b _ cov h => cov c ((show j = id from h) ▸ hc)
  | node _ box child ih =>
    rintro b good cov ⟨i, h⟩
    exact contains_trans (cov i (ne_empty h)) (ih i (box i) (good i).2.2 (good i).2.1 h)

theorem query_has {f : Nat → Option Box} {touches : Box → Prop}
    (mono : ∀ a b, a.contains b → touches b → touches a) {test : Box → Bool} (never_misses : ∀ b, touches b → test b = true) {id : Nat} {c : Box} (hc : f id = some c)
    (hit : touches c) (t : Tree) : Good f t → Has id t → id ∈ query test t := by
  induction t with
  | empty => exact fun _ h => h.elim
  | body j => exact fun _ h => List.mem_singleton.mpr (show j = id from h).symm
  | node _ box child ih =>
    rintro good ⟨i, h⟩
    refine List.mem_flatMap.mpr ⟨i, mem_order i, ?_⟩
    have found := never_misses _ (mono _ _ (covers_body hc (child i) (box i) (good i).2.2 (good i).2.1 h) hit)
    rw [ite_eq_left found]
    exact ih i (good i).2.2 h

/-! Moving and removing a body -/

theorem notify_node (id : Nat) (new : Box) (changed : Bool) (box : Fin 4 → Box) (child : Fin 4 → Tree) :
    ∃ marked, notify id new (.node changed box child) =
      (.node (changed || marked)
        (fun i => if grows (notify id new (child i)) (box i) new = true then union (box i) new else box i)
        (fun i => (notify id new (child i)).1),
      marked, (each fun i => grows (notify id new (child i)) (box i) new).any) := by
  simp only [notify, get_each]
  exact ⟨_, rfl⟩

theorem notify_empty {id : Nat} {new : Box} {t : Tree} (h : (notify id new t).1 ≠ .empty) : t ≠ .empty :=
  fun e => h (by rw [e]; rfl)

theorem notify_has (id k : Nat) (new : Box) (t : Tree) : Has k (notify id new t).1 ↔ Has k t := by
  induction t with
  | empty => exact Iff.rfl
  | body j => exact Iff.rfl
  | node changed box child ih =>
    obtain ⟨_, e⟩ := notify_node id new changed box child
    rw [e]
    exact exists_congr ih

theorem notify_good {f : Nat → Option Box} {id : Nat} {new : Box} (hn : everything.contains new) (t : Tree) :
    Good f t → Good (upd f id (some new)) (notify id new t).1 ∧ ∀ b, Covers f b t →
      Covers (upd f id (some new)) (if (notify id new t).2.2 = true then union b new else b) (notify id new t).1 := by
  induction t with
  | empty => exact fun _ => ⟨trivial, fun _ _ => trivial⟩
  | body j =>
    refine fun _ => ⟨trivial, fun b cov c hc => ?_⟩
    by_cases e : j = id
    · rw [e, upd_self] at hc
      rw [show (notify id new (.body j)).2.2 = true from beq_iff_eq.mpr e, ite_eq_left rfl, ← Option.some.inj hc]
      exact union_right _ _
    · rw [upd_ne e] at hc
      refine contains_trans ?_ (cov c hc)
      split
      · exact union_left _ _
      · exact contains_refl _
  | node changed box child ih =>
    intro good
    obtain ⟨_, e⟩ := notify_node id new changed box child
    rw [e]
    refine ⟨fun i => ⟨?_, ?_, (ih i (good i).2.2).1⟩, fun b cov i hi => ?_⟩
    · show everything.contains (if _ then _ else _)
      split
      · exact union_least (good i).1 hn
      · exact (good i).1
    · refine Covers.mono ?_ ((ih i (good i).2.2).2 (box i) (good i).2.1)
      by_cases h : (notify id new (child i)).2.2 = true <;> by_cases h' : (box i).contains new
      · simpa [grows, h, h'] using union_least (contains_refl _) h'
      · simpa [grows, h, h'] using contains_refl _
      · simpa [grows, h, h'] using contains_refl _
      · simpa [grows, h, h'] using contains_refl _
    · have old := cov i (notify_empty hi)
      show Box.contains (if (each fun i => grows (notify id new (child i)) (box i) new).any = true then _ else _)
        (if grows (notify id new (child i)) (box i) new = true then _ else _)
      cases h : (each fun i => grows (notify id new (child i)) (box i) new).any with
      | false =>
        rw [any_false h i]
        exact old
      | true =>
        rw [ite_eq_left rfl]
        split
        · exact union_least (contains_trans (union_left _ _) old) (union_right _ _)
        · exact contains_trans (union_left _ _) old

theorem remove_node (id : Nat) (changed : Bool) (box : Fin 4 → Box) (child : Fin 4 → Tree) :
    ∃ marked, remove id (.node changed box child) =
      (.node (changed || marked) (fun i => if isEmpty (remove id (child i)).1 = true then nothing else box i)
        (fun i => (remove id (child i)).1), marked) := by
  simp only [remove, get_each]
  exact ⟨_, rfl⟩

theorem remove_has (id k : Nat) (t : Tree) : Has k (remove id t).1 ↔ Has k t ∧ k ≠ id := by
  induction t with
  | empty => exact ⟨False.elim, fun h => h.1.elim⟩
  | body j =>
    unfold remove
    split
    · next e => exact ⟨False.elim, fun h => h.2 ((show j = k from h.1).symm.trans e)⟩
    · next e => exact ⟨fun h => ⟨h, fun e' => e ((show j = k from h).trans e')⟩, fun h => h.1⟩
  | node changed box child ih =>
    obtain ⟨_, e⟩ := remove_node id changed box child
    rw [e]
    exact ⟨fun ⟨i, h⟩ => ⟨⟨i, ((ih i).mp h).1⟩, ((ih i).mp h).2⟩, fun ⟨⟨i, h⟩, ne⟩ => ⟨i, (ih i).mpr ⟨h, ne⟩⟩⟩

theorem remove_good {f : Nat → Option Box} {id : Nat} (t : Tree) :
    Good f t → Good (upd f id none) (remove id t).1 ∧
      ∀ b, Covers f b t → Covers (upd f id none) b (remove id t).1 := by
  induction t with
  | empty => exact fun _ => ⟨trivial, fun _ _ => trivial⟩
  | body j =>
    intro _
    unfold remove
    split
    · exact ⟨trivial, fun _ _ => trivial⟩
    · next e => exact ⟨trivial, fun b cov c hc => cov c ((upd_ne e).symm.trans hc)⟩
  | node changed box child ih =>
    intro good
    obtain ⟨_, e⟩ := remove_node id changed box child
    rw [e]
    have some_left : ∀ i, (remove id (child i)).1 ≠ .empty → isEmpty (remove id (child i)).1 = false := by
      intro i h
      cases h' : (remove id (child i)).1 with
      | empty => exact absurd h' h
      | body _ => rfl
      | node _ _ _ => rfl
    refine ⟨fun i => ⟨?_, ?_, (ih i (good i).2.2).1⟩, fun b cov i hi => ?_⟩
    · show everything.contains (if _ then _ else _)
      split
      · exact everything_nothing
      · exact (good i).1
    · have h := (ih i (good i).2.2).2 (box i) (good i).2.1
      show Covers _ (if isEmpty (remove id (child i)).1 = true then nothing else box i) (remove id (child i)).1
      cases h' : (remove id (child i)).1 with
      | empty => trivial
      | body _ => rw [h'] at h; exact h
      | node _ _ _ => rw [h'] at h; exact h
    · show b.contains (if isEmpty (remove id (child i)).1 = true then nothing else box i)
      rw [some_left i hi]
      exact cov i fun e => hi (show (remove id (child i)).1 = .empty by rw [e]; rfl)

/-! Building a tree -/

theorem part_perm (p : α → Bool) (fuel : Nat) (l : List α) : ((part p fuel l).1 ++ (part p fuel l).2).Perm l := by
  induction fuel generalizing l with
  | zero => exact .refl _
  | succ fuel ih =>
    cases l with
    | nil => exact .refl _
    | cons a rest =>
      unfold part
      split
      · exact (ih rest).cons a
      · split
        · exact .refl _
        · next b middle h =>
          have e := List.takeWhile_append_dropWhile (p := fun x => !p x) (l := rest.reverse)
          rw [h] at e
          generalize rest.reverse.takeWhile (fun x => !p x) = tail at *
          have e : rest = middle.reverse ++ b :: tail.reverse := by
            have := congrArg List.reverse e
            simpa using this.symm
          rw [e]
          have h1 := ((ih middle.reverse).append_right (a :: tail.reverse)).cons b
          refine List.Perm.trans (.of_eq (by simp)) (h1.trans ?_)
          exact (List.perm_middle.cons b).trans ((List.Perm.swap a b _).trans (List.perm_middle.symm.cons a))

theorem halves_eq (l : List Item) : ∃ (all : List Item) (n : Nat),
    all.Perm l ∧ halves l = (all.take n, all.drop n) ∧ (2 ≤ l.length → 0 < n ∧ n < l.length) := by
  unfold halves
  split
  · exact ⟨l, l.length / 2, .refl l, List.splitAt_eq, fun h => by omega⟩
  · refine ⟨_, _, part_perm (isLow l) l.length l, List.splitAt_eq, fun h => ?_⟩
    split
    · next h => exact h
    · omega

theorem halves_mem (l : List Item) (x : Item) : x ∈ l ↔ x ∈ (halves l).1 ∨ x ∈ (halves l).2 := by
  obtain ⟨all, n, perm, e, _⟩ := halves_eq l
  rw [e, ← List.mem_append, List.take_append_drop]
  exact perm.mem_iff.symm

theorem halves_length (l : List Item) : (halves l).1.length ≤ l.length ∧ (halves l).2.length ≤ l.length ∧
    (2 ≤ l.length → (halves l).1.length < l.length ∧ (halves l).2.length < l.length) := by
  obtain ⟨all, n, perm, e, h⟩ := halves_eq l
  have := perm.length_eq
  rw [e]
  simp only [List.length_take, List.length_drop]
  omega

theorem groups_mem (l : List Item) (x : Item) : x ∈ l ↔ ∃ i, x ∈ (groups l).get i := by
  rw [halves_mem l, halves_mem (halves l).1, halves_mem (halves l).2]
  constructor
  · rintro ((h | h) | (h | h))
    · exact ⟨0, h⟩
    · exact ⟨1, h⟩
    · exact ⟨2, h⟩
    · exact ⟨3, h⟩
  · rintro ⟨i, h⟩
    match i, h with
    | 0, h => exact .inl (.inl h)
    | 1, h => exact .inl (.inr h)
    | 2, h => exact .inr (.inl h)
    | 3, h => exact .inr (.inr h)

theorem groups_length (l : List Item) (h : 2 ≤ l.length) (i : Fin 4) : ((groups l).get i).length < l.length := by
  have h0 := (halves_length l).2.2 h
  have h1 := halves_length (halves l).1
  have h2 := halves_length (halves l).2
  exact all4 (p := fun i => ((groups l).get i).length < l.length) (Nat.lt_of_le_of_lt h1.1 h0.1)
    (Nat.lt_of_le_of_lt h1.2.1 h0.1) (Nat.lt_of_le_of_lt h2.1 h0.2) (Nat.lt_of_le_of_lt h2.2.1 h0.2) i

theorem build_good {f : Nat → Option Box} (marked fuel depth : Nat) (l : List Item) (h : ∀ x ∈ l, GoodItem f x) :
    GoodItem f (build marked fuel depth l) := by
  have none : GoodItem f noItem := ⟨everything_nothing, trivial, trivial⟩
  induction fuel generalizing depth l with
  | zero => exact none
  | succ fuel ih =>
    unfold build
    split
    · cases l with
      | nil => exact none
      | cons x _ => exact h x List.mem_cons_self
    · simp only [get_each]
      have good := fun i => ih (depth + 1) ((groups l).get i) fun x hx => h x ((groups_mem l x).mpr ⟨i, hx⟩)
      exact ⟨union_least (union_least (union_least (good 0).1 (good 1).1) (good 2).1) (good 3).1,
        fun i _ => around_contains _ i, good⟩

theorem build_has (id marked fuel depth : Nat) (l : List Item) (h : l.length ≤ fuel) :
    Has id (build marked fuel depth l).2 ↔ ∃ x ∈ l, Has id x.2 := by
  induction fuel generalizing depth l with
  | zero =>
    rw [List.length_eq_zero_iff.mp (Nat.le_zero.mp h)]
    exact ⟨False.elim, fun ⟨_, h, _⟩ => absurd h List.not_mem_nil⟩
  | succ fuel ih =>
    unfold build
    split
    · next short =>
      match l, short with
      | [], _ => exact ⟨False.elim, fun ⟨_, h, _⟩ => absurd h List.not_mem_nil⟩
      | [x], _ => exact ⟨fun h => ⟨x, List.mem_cons_self, h⟩, fun ⟨y, hy, h⟩ => List.mem_singleton.mp hy ▸ h⟩
    · next long =>
      simp only [get_each]
      have ih := fun i => ih (depth + 1) ((groups l).get i) (by have := groups_length l (by omega) i; omega)
      constructor
      · rintro ⟨i, h⟩
        obtain ⟨x, hx, h⟩ := (ih i).mp h
        exact ⟨x, (groups_mem l x).mpr ⟨i, hx⟩, h⟩
      · rintro ⟨x, hx, h⟩
        obtain ⟨i, hi⟩ := (groups_mem l x).mp hx
        exact ⟨i, (ih i).mpr ⟨x, hi, h⟩⟩

theorem body_good {f : Nat → Option Box} (large : ∀ id b, f id = some b → everything.contains b) (id : Nat) :
    GoodItem f ((f id).getD nothing, .body id) := by
  cases h : f id with
  | none => exact ⟨everything_nothing, fun c hc => absurd (h.symm.trans hc) (by simp), trivial⟩
  | some b => exact ⟨large id b h, fun c hc => Option.some.inj (h.symm.trans hc) ▸ contains_refl b, trivial⟩

theorem collect_good {f : Nat → Option Box} (large : ∀ id b, f id = some b → everything.contains b) (full : Bool)
    (t : Tree) : Good f t → ∀ x ∈ collect f full t, GoodItem f x := by
  induction t with
  | empty => exact fun _ _ h => absurd h List.not_mem_nil
  | body id => exact fun _ x h => List.mem_singleton.mp h ▸ body_good large id
  | node changed box child ih =>
    intro good x h
    unfold collect at h
    split at h
    · obtain ⟨i, _, h⟩ := List.mem_flatMap.mp h
      exact ih i (good i).2.2 x h
    · rw [List.mem_singleton.mp h]
      exact ⟨union_least (union_least (union_least (good 0).1 (good 1).1) (good 2).1) (good 3).1,
        fun i _ => around_contains box i, good⟩

theorem collect_has (f : Nat → Option Box) (full : Bool) (id : Nat) (t : Tree) :
    (∃ x ∈ collect f full t, Has id x.2) ↔ Has id t := by
  induction t with
  | empty => exact ⟨fun ⟨_, h, _⟩ => absurd h List.not_mem_nil, False.elim⟩
  | body j => exact ⟨fun ⟨x, hx, h⟩ => by rw [List.mem_singleton.mp hx] at h; exact h, fun h => ⟨_, List.mem_cons_self, h⟩⟩
  | node changed box child ih =>
    unfold collect
    split
    · constructor
      · rintro ⟨x, hx, h⟩
        obtain ⟨i, _, hx⟩ := List.mem_flatMap.mp hx
        exact ⟨i, (ih i).mp ⟨x, hx, h⟩⟩
      · rintro ⟨i, h⟩
        obtain ⟨x, hx, h⟩ := (ih i).mpr h
        exact ⟨x, List.mem_flatMap.mpr ⟨i, mem_order i, hx⟩, h⟩
    · exact ⟨fun ⟨x, hx, h⟩ => by rw [List.mem_singleton.mp hx] at h; exact h, fun h => ⟨_, List.mem_cons_self, h⟩⟩

theorem asRoot_correct {f : Nat → Option Box} (x : Item) (h : GoodItem f x) :
    Good f (asRoot x) ∧ ∀ id, Has id (asRoot x) ↔ Has id x.2 := by
  have none : GoodItem f noItem := ⟨everything_nothing, trivial, trivial⟩
  have small : ∀ (b : Box) (t : Tree), GoodItem f (b, t) →
      Good f (.node false (Four.mk b nothing nothing nothing).get (Four.mk t .empty .empty .empty).get) ∧
      ∀ id, (∃ i, Has id ((Four.mk t .empty .empty .empty).get i)) ↔ Has id t := fun b t h =>
    ⟨all4 (p := fun i => GoodItem f ((Four.mk b nothing nothing nothing).get i, (Four.mk t .empty .empty .empty).get i))
      h none none none,
    fun id => ⟨fun ⟨i, h⟩ => all4 (p := fun i => Has id ((Four.mk t .empty .empty .empty).get i) → Has id t)
      (fun h => h) False.elim False.elim False.elim i h, fun h => ⟨0, h⟩⟩⟩
  obtain ⟨b, t⟩ := x
  cases t with
  | empty => exact small b _ h
  | body j => exact small b _ h
  | node _ _ _ => exact ⟨h.2.2, fun _ => Iff.rfl⟩

/-! Adding bodies -/

theorem insert_correct {f : Nat → Option Box} (large : ∀ id b, f id = some b → everything.contains b) (x : Item)
    (h : GoodItem f x) (t : Tree) (good : Good f t) :
    Good f (insert x t) ∧ ∀ id, Has id (insert x t) ↔ Has id t ∨ Has id x.2 := by
  have none : GoodItem f noItem := ⟨everything_nothing, trivial, trivial⟩
  have above : ∀ t, Covers f everything t → Good f t →
      Good f (newRoot t x) ∧ ∀ id, Has id (newRoot t x) ↔ Has id t ∨ Has id x.2 := fun t cov good =>
    ⟨all4 (p := fun i => GoodItem f ((Four.mk everything x.1 nothing nothing).get i, (Four.mk t x.2 .empty .empty).get i))
      ⟨contains_refl _, cov, good⟩ h none none,
    fun id => ⟨fun ⟨i, h⟩ => all4 (p := fun i => Has id ((Four.mk t x.2 .empty .empty).get i) → Has id t ∨ Has id x.2)
        .inl .inr False.elim False.elim i h,
      fun h => h.elim (fun h => ⟨0, h⟩) fun h => ⟨1, h⟩⟩⟩
  cases t with
  | empty => exact above _ trivial good
  | body j => exact above _ (large j) good
  | node changed box child =>
    simp only [insert]
    split
    · next i hi =>
      have free : child i = .empty := by
        have := List.find?_some hi
        cases e : child i with
        | empty => rfl
        | body _ => simp [e, isEmpty] at this
        | node _ _ _ => simp [e, isEmpty] at this
      refine ⟨fun k => ?_, fun id => ⟨?_, ?_⟩⟩
      · by_cases e : k = i
        · rw [e, upd_self, upd_self]
          exact h
        · rw [upd_ne e, upd_ne e]
          exact good k
      · rintro ⟨k, h⟩
        by_cases e : k = i
        · rw [e, upd_self] at h
          exact .inr h
        · rw [upd_ne e] at h
          exact .inl ⟨k, h⟩
      · rintro (⟨k, h⟩ | h)
        · refine ⟨k, ?_⟩
          rw [upd_ne fun e => ne_empty h ((congrArg child e).trans free)]
          exact h
        · refine ⟨i, ?_⟩
          rw [upd_self]
          exact h
    · exact above _ (fun i _ => (good i).1) good

/-- A new box for a body that is not in the tree changes nothing. -/
theorem good_congr {f g : Nat → Option Box} (t : Tree) (same : ∀ id, Has id t → g id = f id) :
    Good f t → Good g t ∧ ∀ b, Covers f b t → Covers g b t := by
  induction t with
  | empty => exact fun _ => ⟨trivial, fun _ _ => trivial⟩
  | body j => exact fun _ => ⟨trivial, fun b cov c hc => cov c ((same j rfl).symm.trans hc)⟩
  | node changed box child ih =>
    intro good
    have ih := fun i => ih i (fun id h => same id ⟨i, h⟩) (good i).2.2
    exact ⟨fun i => ⟨(good i).1, (ih i).2 _ (good i).2.1, (ih i).1⟩, fun _ cov => cov⟩

theorem boxOf_add (bodies : List (Nat × Box)) (f : Nat → Option Box) (id : Nat) :
    (bodies.foldl (fun f x => upd f x.1 (some x.2)) f id = f id ∧ ∀ x ∈ bodies, x.1 ≠ id) ∨
      ∃ x ∈ bodies, x.1 = id ∧ bodies.foldl (fun f x => upd f x.1 (some x.2)) f id = some x.2 := by
  induction bodies generalizing f with
  | nil => exact .inl ⟨rfl, fun _ h => absurd h List.not_mem_nil⟩
  | cons first bodies ih =>
    rw [List.foldl_cons]
    rcases ih (upd f first.1 (some first.2)) with ⟨e, h⟩ | ⟨x, hx, h⟩
    · by_cases same : first.1 = id
      · exact .inr ⟨first, List.mem_cons_self, same, by rw [e, ← same, upd_self]⟩
      · refine .inl ⟨by rw [e, upd_ne fun e => same e.symm], fun x hx => ?_⟩
        rcases List.mem_cons.mp hx with e | hx
        · exact e ▸ same
        · exact h x hx
    · exact .inr ⟨x, List.mem_cons_of_mem _ hx, h⟩

/-! All operations -/

structure Correct (w : World) : Prop where
  good : Good w.boxOf w.root
  large : ∀ id b, w.boxOf id = some b → everything.contains b
  has : ∀ id, Has id w.root ↔ w.boxOf id ≠ none

theorem correct {w : World} (r : Reachable w) : Correct w := by
  induction r with
  | new => exact ⟨fun _ => ⟨everything_nothing, trivial, trivial⟩, fun _ _ h => (by cases h),
      fun _ => ⟨fun ⟨_, h⟩ => h.elim, fun h => absurd rfl h⟩⟩
  | @step w op _ allowed ih =>
    cases op with
    | add bodies =>
      have cases := boxOf_add bodies w.boxOf
      show Correct ⟨insert (build 0 (bodies.map fun x =>
          (((bodies.foldl (fun f x => upd f x.1 (some x.2)) w.boxOf) x.1).getD nothing, Tree.body x.1)).length 0
        (bodies.map fun x =>
          (((bodies.foldl (fun f x => upd f x.1 (some x.2)) w.boxOf) x.1).getD nothing, Tree.body x.1))) w.root,
        bodies.foldl (fun f x => upd f x.1 (some x.2)) w.boxOf⟩
      generalize bodies.foldl (fun f x => upd f x.1 (some x.2)) w.boxOf = f at *
      have large : ∀ id b, f id = some b → everything.contains b := by
        intro id b h
        rcases cases id with ⟨e, _⟩ | ⟨x, hx, _, e⟩
        · exact ih.large id b (e ▸ h)
        · exact Option.some.inj (e.symm.trans h) ▸ (allowed x hx).2
      have old := good_congr (g := f) w.root (fun id h => by
        rcases cases id with ⟨e, _⟩ | ⟨x, hx, e, _⟩
        · exact e
        · exact absurd (e ▸ (allowed x hx).1) ((ih.has id).mp h)) ih.good
      have item := build_good 0 (bodies.map fun x => ((f x.1).getD nothing, Tree.body x.1)).length 0
        (bodies.map fun x => ((f x.1).getD nothing, Tree.body x.1)) (f := f) fun x hx => by
        obtain ⟨y, _, e⟩ := List.mem_map.mp hx
        exact e ▸ body_good large y.1
      have added := insert_correct large _ item w.root old.1
      refine ⟨added.1, large, fun id => ?_⟩
      rw [added.2, ih.has, build_has _ _ _ _ _ (Nat.le_refl _)]
      show _ ↔ f id ≠ none
      rcases cases id with ⟨e, no⟩ | ⟨x, hx, e, e'⟩
      · rw [e]
        refine ⟨fun h => h.elim (fun h => h) fun ⟨x, hx, h⟩ => ?_, .inl⟩
        obtain ⟨y, hy, e⟩ := List.mem_map.mp hx
        rw [← e] at h
        exact absurd h (no y hy)
      · refine ⟨fun _ => by rw [e']; simp, fun _ => .inr ⟨_, List.mem_map.mpr ⟨x, hx, rfl⟩, e⟩⟩
    | move id box =>
      refine ⟨(notify_good allowed.2 _ ih.good).1, fun k b h => ?_, fun k => (notify_has _ _ _ _).trans ?_⟩
      · by_cases e : k = id
        · rw [e, show (step w (.move id box)).boxOf id = some box from upd_self _ _ _] at h
          exact Option.some.inj h ▸ allowed.2
        · exact ih.large k b ((upd_ne e).symm.trans h)
      · rw [ih.has]
        by_cases e : k = id
        · rw [e, show (step w (.move id box)).boxOf id = some box from upd_self _ _ _]
          exact ⟨fun _ => by simp, fun _ => allowed.1⟩
        · rw [show (step w (.move id box)).boxOf k = w.boxOf k from upd_ne e]
    | remove id =>
      refine ⟨(remove_good _ ih.good).1, fun k b h => ?_, fun k => (remove_has _ _ _).trans ?_⟩
      · by_cases e : k = id
        · rw [e, show (step w (.remove id)).boxOf id = none from upd_self _ _ _] at h
          cases h
        · exact ih.large k b ((upd_ne e).symm.trans h)
      · rw [ih.has]
        by_cases e : k = id
        · rw [e, show (step w (.remove id)).boxOf id = none from upd_self _ _ _]
          exact ⟨fun h => absurd rfl h.2, fun h => absurd rfl h⟩
        · rw [show (step w (.remove id)).boxOf k = w.boxOf k from upd_ne e]
          exact ⟨fun h => h.1, fun h => ⟨h, e⟩⟩
    | update full =>
      have root := asRoot_correct (build 5 (collect w.boxOf full w.root).length 0 (collect w.boxOf full w.root))
        (build_good _ _ _ _ (collect_good ih.large full w.root ih.good))
      refine ⟨root.1, ih.large, fun id => ?_⟩
      exact (root.2 id).trans ((build_has _ _ _ _ _ (Nat.le_refl _)).trans ((collect_has _ _ _ _).trans (ih.has id)))

/-- The box of each child contains the boxes of the children below it, and at a body its box now. -/
theorem boxes_contain {w : World} (r : Reachable w) : Good w.boxOf w.root := (correct r).good

/-- `touches` is what the query looks for, for example "a point of the ray is in the box". When the test of the query is
true for each box that touches, it finds each body in the tree whose box touches. -/
theorem query_finds {w : World} (r : Reachable w) {touches : Box → Prop}
    (mono : ∀ a b, a.contains b → touches b → touches a) {test : Box → Bool}
    (never_misses : ∀ b, touches b → test b = true) {id : Nat} {box : Box} (added : w.boxOf id = some box)
    (hit : touches box) : id ∈ query test w.root :=
  query_has mono never_misses added hit w.root (correct r).good (((correct r).has id).mpr (by rw [added]; simp))

/-- `collide_aabox` finds each body whose box overlaps. -/
theorem box_query_finds {w : World} (r : Reachable w) (q : Box) {id : Nat} {box : Box} (added : w.boxOf id = some box)
    (hit : q.overlaps box) : id ∈ query (fun b => decide (q.overlaps b)) w.root := by
  refine query_finds r (touches := q.overlaps) (fun a b h1 h2 => ?_) (fun b h => decide_eq_true h) added hit
  simp only [Box.contains, Box.overlaps] at *
  omega

/-- The point at `n / m` of the ray, a number from 0 to 1, is in the box. -/
def Crosses (origin direction : Int × Int × Int) (b : Box) : Prop :=
  ∃ n m : Int, 0 ≤ n ∧ n ≤ m ∧ 0 < m ∧
    (m * b.x0 ≤ m * origin.1 + n * direction.1 ∧ m * origin.1 + n * direction.1 ≤ m * b.x1) ∧
    (m * b.y0 ≤ m * origin.2.1 + n * direction.2.1 ∧ m * origin.2.1 + n * direction.2.1 ≤ m * b.y1) ∧
    (m * b.z0 ≤ m * origin.2.2 + n * direction.2.2 ∧ m * origin.2.2 + n * direction.2.2 ≤ m * b.z1)

/-- A ray finds each body whose box it crosses, if its test misses no box. -/
theorem ray_finds {w : World} (r : Reachable w) (origin direction : Int × Int × Int) {test : Box → Bool}
    (never_misses : ∀ b, Crosses origin direction b → test b = true) {id : Nat} {box : Box}
    (added : w.boxOf id = some box) (hit : Crosses origin direction box) : id ∈ query test w.root := by
  refine query_finds r (fun a b h => ?_) never_misses added hit
  rintro ⟨n, m, h0, h1, hm, hx, hy, hz⟩
  have le : ∀ {u v : Int}, u ≤ v → m * u ≤ m * v := fun h => Int.mul_le_mul_of_nonneg_left h (Int.le_of_lt hm)
  obtain ⟨x0, y0, z0, x1, y1, z1⟩ := h
  exact ⟨n, m, h0, h1, hm, ⟨Int.le_trans (le x0) hx.1, Int.le_trans hx.2 (le x1)⟩,
    ⟨Int.le_trans (le y0) hy.1, Int.le_trans hy.2 (le y1)⟩, ⟨Int.le_trans (le z0) hz.1, Int.le_trans hz.2 (le z1)⟩⟩

end QuadTree
