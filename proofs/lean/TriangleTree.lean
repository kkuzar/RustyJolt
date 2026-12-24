-- RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
-- SPDX-FileCopyrightText: 2021 Jorrit Rouwe
-- SPDX-FileCopyrightText: 2026 kuzar
-- SPDX-License-Identifier: MIT

import QuadTree

/-!
A model of `crates/rustyjolt-geometry/src/aabb_tree`: the builder, the nodes with 4 children and the walk. A coordinate is
a whole number. A node contains its children, where Rust has their offsets in the bytes. A triangle is its number, and
`boxOf` gives its box.
-/

namespace TriangleTree
open QuadTree (Box Four union each part contains_refl contains_trans union_left union_right get_each)

/-- A node of `AABBTreeBuilder`. -/
inductive Binary
  | leaf (box : Box) (triangles : List Nat)
  | node (box : Box) (left right : Binary)

def Binary.box : Binary → Box
  | .leaf box _ => box
  | .node box _ _ => box

/-- The triangles of each leaf. -/
def Binary.leaves : Binary → List (List Nat)
  | .leaf _ l => [l]
  | .node _ a b => a.leaves ++ b.leaves

/-- `AABox::default` -/
def nothing : Box :=
  let m : Int := (2 ^ 24 - 1) * 2 ^ 104
  ⟨m, m, m, -m, -m, -m⟩

def bounds (boxOf : Nat → Box) (l : List Nat) : Box := l.foldl (fun b i => union b (boxOf i)) nothing

/-- `SplitterState::split` and the middle when there is no good split. `choose` is `find_split_binning` or
`find_split_mean`: it tells which triangles go to the left, or that there is no split. -/
def cut (choose : List Nat → Option (Nat → Bool)) (l : List Nat) : List Nat × List Nat :=
  match choose l with
  | none => l.splitAt (l.length / 2)
  | some isLeft =>
    let r := part isLeft l.length l
    (r.1 ++ r.2).splitAt (if 0 < r.1.length ∧ r.1.length < l.length then r.1.length else l.length / 2)

/-- `build_node`. The first number is how many levels may still follow, `none` is `TooDeep`. -/
def build (choose : List Nat → Option (Nat → Bool)) (most : Nat) (boxOf : Nat → Box) : Nat → List Nat → Option Binary
  | 0, l => if l.length ≤ most then some (.leaf (bounds boxOf l) l) else none
  | room + 1, l =>
    if l.length ≤ most then some (.leaf (bounds boxOf l) l)
    else
      match build choose most boxOf room (cut choose l).1, build choose most boxOf room (cut choose l).2 with
      | some a, some b => some (.node (union a.box b.box) a b)
      | _, _ => none

/-- `get_4_children`: `done` are the nodes before `next`. 5 steps are enough. -/
def four : Nat → List Binary → List Binary → List Binary
  | 0, done, rest => done ++ rest
  | _ + 1, done, [] => done
  | fuel + 1, done, t :: rest =>
    if 4 ≤ done.length + (t :: rest).length then done ++ t :: rest
    else match t with
      | .leaf box l => four fuel (done ++ [.leaf box l]) rest
      | .node _ a b => four fuel done (rest ++ [a, b])

/-- What the properties of a child tell. `absent` is `NO_CHILD`. -/
inductive Quad
  | absent
  | leaf (triangles : List Nat)
  | node (box : Fin 4 → Box) (child : Fin 4 → Quad)

def kids : List (Fin 4) := [0, 1, 2, 3]

def Quad.leaves : Quad → List (List Nat)
  | .absent => []
  | .leaf l => [l]
  | .node _ child => kids.flatMap fun k => (child k).leaves

/-- The number of nodes on the longest way down. -/
def Quad.height : Quad → Nat
  | .node _ child => 1 + max (max (child 0).height (child 1).height) (max (child 2).height (child 3).height)
  | _ => 0

/-- `HALF_FLT_MAX`, the box of a place without a child. -/
def far : Box := ⟨65504, 65504, 65504, 65504, 65504, 65504⟩

/-- The nodes that `TriangleTree::new` writes and `decode_nodes` reads again. `pack` is what this does to a box. The first
number is how many levels of nodes may still follow, `none` is `TooDeep`. -/
def compress (pack : Box → Box) : Nat → Binary → Option Quad
  | _, .leaf _ l => some (.leaf l)
  | 0, .node _ _ _ => none
  | room + 1, .node _ a b =>
    let c := four 5 [] [a, b]
    let r : Four (Option Quad) := each fun k => match c[k.val]? with
      | none => some Quad.absent
      | some t => compress pack room t
    let box : Four Box := each fun k => match c[k.val]? with
      | none => far
      | some t => pack t.box
    if ∀ k, (r.get k).isSome = true then some (.node box.get fun k => (r.get k).getD .absent) else none

/-- `STACK_SIZE` -/
def stackSize : Nat := 128

/-- `MAX_LEVELS` of a tree. The builder has 3 times as many. -/
def maxLevels : Nat := 42

/-- `TriangleTree::new` for the triangles `0..n`. -/
def tree (choose : List Nat → Option (Nat → Bool)) (most : Nat) (boxOf : Nat → Box) (pack : Box → Box) (n : Nat) :
    Option Quad :=
  (build choose most boxOf (3 * maxLevels) (List.range n)).bind (compress pack maxLevels)

/-- `TreeWalk`, and the leaves that were visited. -/
structure Walk where
  stack : Nat → Quad
  len : Nat
  next : Quad
  found : List (List Nat)

def start (root : Quad) : Walk := ⟨fun _ => .absent, 1, root, []⟩

/-- The place under the top. Without one, Rust goes from 0 to the highest number, whose last 7 bits are 127. -/
def Walk.below (w : Walk) : Quad := w.stack ((w.len - 1 + (stackSize - 1)) % stackSize)

/-- One turn of `continue_walk`. `order` is `visit_nodes`: the children to visit, the last one first. -/
def turn (order : (Fin 4 → Box) → List (Fin 4)) (w : Walk) : Walk :=
  let top := w.len - 1
  match w.next with
  | .absent => ⟨w.stack, top, w.below, w.found⟩
  | .leaf l => ⟨w.stack, top, w.below, w.found ++ [l]⟩
  | .node box child =>
    let place := top % stackSize
    if place + 4 ≤ stackSize then
      let c := order box
      ⟨fun i => if place ≤ i ∧ i < place + 4 then child (c.getD (i - place) 0) else w.stack i, top + c.length,
        match c.getLast? with
        | none => w.below
        | some k => child k, w.found⟩
    else ⟨w.stack, top, w.below, w.found⟩

/-- `should_visit_node` says no. -/
def drop (w : Walk) : Walk := ⟨w.stack, w.len - 1, w.below, w.found⟩

/-- The states of a walk for any visitor, which may decide in another way at each turn. -/
inductive Reachable (root : Quad) : Walk → Prop
  | start : Reachable root (start root)
  | turn {w : Walk} (order : (Fin 4 → Box) → List (Fin 4)) : Reachable root w → 0 < w.len →
      (∀ box, (order box).length ≤ 4) → Reachable root (turn order w)
  | drop {w : Walk} : Reachable root w → 0 < w.len → Reachable root (drop w)

/-- `ChildrenToVisit::from_hits` -/
def hits (test : Box → Bool) (box : Fin 4 → Box) : List (Fin 4) := kids.filter fun k => test (box k)

/-- At most this many turns of a walk. -/
def run (order : (Fin 4 → Box) → List (Fin 4)) : Nat → Walk → Walk
  | 0, w => w
  | n + 1, w => if w.len = 0 then w else run order n (turn order w)

/-- The number of turns below a node. -/
def turns (order : (Fin 4 → Box) → List (Fin 4)) : Quad → Nat
  | .node box child => 1 + ((order box).map fun k => turns order (child k)).sum
  | _ => 1

/-- `walk`: the leaves in the order in which they are visited. -/
def walk (order : (Fin 4 → Box) → List (Fin 4)) (root : Quad) : List (List Nat) :=
  (run order (turns order root) (start root)).found

/-- The same without a stack. -/
def visits (order : (Fin 4 → Box) → List (Fin 4)) : Quad → List (List Nat)
  | .absent => []
  | .leaf l => [l]
  | .node box child => (order box).reverse.flatMap fun k => visits order (child k)

/-- Each box contains the boxes directly below it. -/
def Binary.Good (boxOf : Nat → Box) : Binary → Prop
  | .leaf box l => ∀ i ∈ l, box.contains (boxOf i)
  | .node box a b => box.contains a.box ∧ box.contains b.box ∧ a.Good boxOf ∧ b.Good boxOf

/-- The box of each child contains the boxes of all triangles below it. -/
def Quad.Good (boxOf : Nat → Box) : Quad → Prop
  | .node box child => ∀ k, (∀ i ∈ (child k).leaves.flatten, (box k).contains (boxOf i)) ∧ (child k).Good boxOf
  | _ => True

/-! The builder -/

theorem bounds_contains (boxOf : Nat → Box) (l : List Nat) (b : Box) :
    (l.foldl (fun b i => union b (boxOf i)) b).contains b ∧
      ∀ i ∈ l, (l.foldl (fun b i => union b (boxOf i)) b).contains (boxOf i) := by
  induction l generalizing b with
  | nil => exact ⟨contains_refl b, fun i h => absurd h List.not_mem_nil⟩
  | cons j l ih =>
    have h := ih (union b (boxOf j))
    refine ⟨contains_trans h.1 (union_left _ _), fun i hi => ?_⟩
    rcases List.mem_cons.mp hi with e | hi
    · rw [e]
      exact contains_trans h.1 (union_right _ _)
    · exact h.2 i hi

theorem cut_eq (choose : List Nat → Option (Nat → Bool)) (l : List Nat) (h : 2 ≤ l.length) :
    ∃ (all : List Nat) (n : Nat), all.Perm l ∧ cut choose l = (all.take n, all.drop n) ∧ 0 < n ∧ n < l.length := by
  unfold cut
  split
  · exact ⟨l, l.length / 2, .refl l, List.splitAt_eq, by omega, by omega⟩
  · next isLeft _ =>
    refine ⟨_, _, QuadTree.part_perm isLeft l.length l, List.splitAt_eq, ?_⟩
    split
    · next h => exact h
    · omega

theorem cut_correct (choose : List Nat → Option (Nat → Bool)) (l : List Nat) (h : 2 ≤ l.length) :
    ((cut choose l).1 ++ (cut choose l).2).Perm l ∧ 0 < (cut choose l).1.length ∧ 0 < (cut choose l).2.length := by
  obtain ⟨all, n, perm, e, h1, h2⟩ := cut_eq choose l h
  have := perm.length_eq
  rw [e]
  refine ⟨?_, ?_, ?_⟩
  · show (all.take n ++ all.drop n).Perm l
    rw [List.take_append_drop]
    exact perm
  · simp only [List.length_take]
    omega
  · simp only [List.length_drop]
    omega

/-- What the builder gives for the triangles `l`. -/
structure Built (most : Nat) (boxOf : Nat → Box) (l : List Nat) (t : Binary) : Prop where
  once : t.leaves.flatten.Perm l
  small : ∀ s ∈ t.leaves, 0 < s.length ∧ s.length ≤ most
  good : t.Good boxOf

theorem build_correct {choose : List Nat → Option (Nat → Bool)} {most : Nat} {boxOf : Nat → Box} (hm : 0 < most)
    (room : Nat) (l : List Nat) (t : Binary) (h : 0 < l.length) (e : build choose most boxOf room l = some t) :
    Built most boxOf l t := by
  have leaf : ∀ m : List Nat, 0 < m.length → m.length ≤ most → Built most boxOf m (.leaf (bounds boxOf m) m) :=
    fun m h hl => ⟨.of_eq (List.append_nil m), fun s hs => by rw [List.mem_singleton.mp hs]; exact ⟨h, hl⟩,
      (bounds_contains boxOf m nothing).2⟩
  induction room generalizing l t with
  | zero =>
    unfold build at e
    split at e
    · next hl => exact Option.some.inj e ▸ leaf l h hl
    · exact nomatch e
  | succ room ih =>
    unfold build at e
    split at e
    · next hl => exact Option.some.inj e ▸ leaf l h hl
    · next hl =>
      obtain ⟨perm, h1, h2⟩ := cut_correct choose l (by omega)
      split at e
      · next a b ea eb =>
        have ha := ih _ a h1 ea
        have hb := ih _ b h2 eb
        rw [← Option.some.inj e]
        refine ⟨?_, fun s hs => ?_, union_left _ _, union_right _ _, ha.good, hb.good⟩
        · show (a.leaves ++ b.leaves).flatten.Perm l
          rw [List.flatten_append]
          exact (ha.once.append hb.once).trans perm
        · exact (List.mem_append.mp hs).elim (ha.small s) (hb.small s)
      · exact nomatch e

/-- The box of a node contains the boxes of all triangles below it. -/
theorem box_contains {boxOf : Nat → Box} (t : Binary) (h : t.Good boxOf) :
    ∀ i ∈ t.leaves.flatten, t.box.contains (boxOf i) := by
  induction t with
  | leaf box l => exact fun i hi => h i (by simpa [Binary.leaves] using hi)
  | node box a b iha ihb =>
    intro i hi
    have hi : i ∈ (a.leaves ++ b.leaves).flatten := hi
    rw [List.flatten_append] at hi
    rcases List.mem_append.mp hi with hi | hi
    · exact contains_trans h.1 (iha h.2.2.1 i hi)
    · exact contains_trans h.2.1 (ihb h.2.2.2 i hi)

/-! Nodes with 4 children -/

theorem four_correct {boxOf : Nat → Box} (fuel : Nat) (done rest : List Binary) (h : done.length + rest.length ≤ 4)
    (good : ∀ t ∈ done ++ rest, t.Good boxOf) :
    (four fuel done rest).length ≤ 4 ∧
      ((four fuel done rest).flatMap Binary.leaves).Perm ((done ++ rest).flatMap Binary.leaves) ∧
      ∀ t ∈ four fuel done rest, t.Good boxOf := by
  induction fuel generalizing done rest with
  | zero => exact ⟨by simpa [four] using h, .refl _, good⟩
  | succ fuel ih =>
    match rest, h, good with
    | [], h, good => exact ⟨h, .of_eq (by simp [four]), fun t ht => good t (List.mem_append_left _ ht)⟩
    | t :: rest, h, good =>
      unfold four
      split
      · exact ⟨by simpa using h, .refl _, good⟩
      · next room =>
        simp only [List.length_cons] at h room
        cases t with
        | leaf box l =>
          have e : done ++ [Binary.leaf box l] ++ rest = done ++ Binary.leaf box l :: rest := by simp
          have r := ih (done ++ [.leaf box l]) rest (by simp only [List.length_append, List.length_singleton]; omega)
            (e.symm ▸ good)
          rw [e] at r
          exact r
        | node box a b =>
          have hn := good (.node box a b) (by simp)
          have r := ih done (rest ++ [a, b])
            (by simp only [List.length_append, List.length_cons, List.length_nil]; omega) (fun t ht => by
              simp only [List.mem_append, List.mem_cons, List.not_mem_nil, or_false] at ht
              rcases ht with ht | ht | ht | ht
              · exact good t (by simp [ht])
              · exact good t (by simp [ht])
              · exact ht ▸ hn.2.2.1
              · exact ht ▸ hn.2.2.2)
          refine ⟨r.1, r.2.1.trans ?_, r.2.2⟩
          simp only [List.flatMap_append, List.flatMap_cons, List.flatMap_nil, List.append_nil, Binary.leaves]
          exact List.perm_append_comm.append_left _

theorem kids_flatMap (c : List Binary) (h : c.length ≤ 4) :
    (kids.flatMap fun k : Fin 4 => (c[k.val]?.map Binary.leaves).getD []) = c.flatMap Binary.leaves := by
  match c, h with
  | [], _ => simp [kids] <;> rfl
  | [_], _ => simp [kids] <;> rfl
  | [_, _], _ => simp [kids] <;> rfl
  | [_, _, _], _ => simp [kids] <;> rfl
  | [_, _, _, _], _ => simp [kids] <;> rfl
  | _ :: _ :: _ :: _ :: _ :: _, h =>
    simp only [List.length_cons] at h
    omega

theorem perm_flatMap {f g : Fin 4 → List (List Nat)} (h : ∀ k, (f k).Perm (g k)) (l : List (Fin 4)) :
    (l.flatMap f).Perm (l.flatMap g) := by
  induction l with
  | nil => exact .refl _
  | cons k l ih =>
    simp only [List.flatMap_cons]
    exact (h k).append ih

theorem height_node {box : Fin 4 → Box} {child : Fin 4 → Quad} {n : Nat} :
    (Quad.node box child).height ≤ n + 1 ↔ ∀ k, (child k).height ≤ n := by
  simp only [Quad.height]
  constructor
  · exact fun h => QuadTree.all4 (p := fun k => (child k).height ≤ n) (by omega) (by omega) (by omega) (by omega)
  · intro h
    have := h 0
    have := h 1
    have := h 2
    have := h 3
    omega

theorem compress_correct {boxOf : Nat → Box} {pack : Box → Box} (room : Nat)
    (t : Binary) (q : Quad) (good : t.Good boxOf) (e : compress pack room t = some q) :
    q.leaves.Perm t.leaves ∧ q.height ≤ room ∧ ((∀ b, (pack b).contains b) → q.Good boxOf) := by
  have leaf : ∀ {room l q}, some (Quad.leaf l) = some q →
      q.leaves.Perm [l] ∧ q.height ≤ room ∧ ((∀ b, (pack b).contains b) → q.Good boxOf) := by
    intro room l q e
    rw [← Option.some.inj e]
    exact ⟨.refl _, Nat.zero_le _, fun _ => trivial⟩
  induction room generalizing t q with
  | zero =>
    cases t with
    | leaf box l => exact leaf e
    | node box a b => exact nomatch (show (none : Option Quad) = some q from e)
  | succ room ih =>
    cases t with
    | leaf box l => exact leaf e
    | node box a b =>
      have c := four_correct (boxOf := boxOf) 5 [] [a, b] (by simp) (fun t ht => by
        simp only [List.nil_append, List.mem_cons, List.not_mem_nil, or_false] at ht
        rcases ht with ht | ht
        · exact ht ▸ good.2.2.1
        · exact ht ▸ good.2.2.2)
      unfold compress at e
      simp only [get_each] at e
      split at e
      · next all =>
        generalize four 5 [] [a, b] = c' at *
        obtain ⟨short, perm, goods⟩ := c
        have child : ∀ o : Option Binary, (∀ t, o = some t → t ∈ c') →
            (match o with | none => some Quad.absent | some t => compress pack room t).isSome = true →
            ∃ x : Quad, (match o with | none => some Quad.absent | some t => compress pack room t).getD .absent = x ∧
              x.leaves.Perm ((o.map Binary.leaves).getD []) ∧ x.height ≤ room ∧
              ((∀ b, (pack b).contains b) → x.Good boxOf ∧
                ∀ i ∈ x.leaves.flatten, (match o with | none => far | some t => pack t.box).contains (boxOf i)) := by
          intro o mem ok
          cases o with
          | none => exact ⟨.absent, rfl, .refl _, Nat.zero_le _, fun _ => ⟨trivial, fun i h => absurd h List.not_mem_nil⟩⟩
          | some t =>
            obtain ⟨x, ex⟩ := Option.isSome_iff_exists.mp ok
            have ex : compress pack room t = some x := ex
            have gt := goods t (mem t rfl)
            have r := ih t x gt ex
            refine ⟨x, ?_, r.1, r.2.1, fun never_smaller => ⟨r.2.2 never_smaller, fun i hi =>
              contains_trans (never_smaller _) (box_contains t gt i (r.1.flatten.mem_iff.mp hi))⟩⟩
            show (compress pack room t).getD .absent = x
            rw [ex]
            rfl
        have child := fun k : Fin 4 => child c'[k.val]? (fun t => List.mem_of_getElem?) (all k)
        rw [← Option.some.inj e]
        refine ⟨?_, height_node.mpr fun k => ?_, fun never_smaller k => ?_⟩
        · show List.Perm (kids.flatMap _) _
          refine (perm_flatMap (g := fun k : Fin 4 => (c'[k.val]?.map Binary.leaves).getD []) (fun k => ?_) kids).trans
            ((List.Perm.of_eq (kids_flatMap c' short)).trans (perm.trans (.of_eq (by simp [Binary.leaves]))))
          obtain ⟨x, ex, h, _⟩ := child k
          subst ex
          exact h
        · obtain ⟨x, ex, _, h, _⟩ := child k
          subst ex
          exact h
        · obtain ⟨x, ex, _, _, h⟩ := child k
          subst ex
          exact ⟨(h never_smaller).2, (h never_smaller).1⟩
      · exact nomatch e

/-! The stack -/

/-- The stack holds the nodes `p`, the last one is `next`. -/
def Holds (p : List Quad) (w : Walk) : Prop :=
  p.length = w.len ∧ (∀ i, i + 1 < p.length → p[i]? = some (w.stack i)) ∧
    (0 < p.length → p[p.length - 1]? = some w.next)

/-- The higher a node is on the stack, the fewer levels are below it. -/
def Fits (p : List Quad) : Prop := ∀ (i : Nat) (t : Quad), p[i]? = some t → 3 * t.height + i ≤ 3 * maxLevels

/-- What one turn puts in the place of a node. -/
def opened (order : (Fin 4 → Box) → List (Fin 4)) : Quad → List Quad
  | .node box child => (order box).map child
  | _ => []

theorem holds_last {rest : List Quad} {t : Quad} {w : Walk} (h : Holds (rest ++ [t]) w) :
    w.len = rest.length + 1 ∧ w.next = t ∧ ∀ i, i < rest.length → rest[i]? = some (w.stack i) := by
  obtain ⟨h1, h2, h3⟩ := h
  simp only [List.length_append, List.length_singleton] at h1 h2 h3
  refine ⟨h1.symm, ?_, fun i hi => ?_⟩
  · have := h3 (by omega)
    rw [Nat.add_sub_cancel, List.getElem?_append_right (Nat.le_refl _), Nat.sub_self] at this
    exact (Option.some.inj this).symm
  · have := h2 i (by omega)
    rwa [List.getElem?_append_left hi] at this

theorem fits_last {rest : List Quad} {t : Quad} (h : Fits (rest ++ [t])) :
    3 * t.height + rest.length ≤ 3 * maxLevels ∧ Fits rest := by
  refine ⟨h rest.length t (by simp), fun i u hu => h i u ?_⟩
  obtain ⟨hi, _⟩ := List.getElem?_eq_some_iff.mp hu
  rwa [List.getElem?_append_left hi]

theorem holds_pop {rest : List Quad} {t : Quad} {w : Walk} (h : Holds (rest ++ [t]) w) (f : Fits (rest ++ [t]))
    (found : List (List Nat)) : Holds rest ⟨w.stack, w.len - 1, w.below, found⟩ := by
  obtain ⟨h1, _, h3⟩ := holds_last h
  have := (fits_last f).1
  simp only [maxLevels] at this
  refine ⟨by show rest.length = w.len - 1; omega, fun i hi => h3 i (by omega), fun h0 => ?_⟩
  show rest[rest.length - 1]? = some (w.stack ((w.len - 1 + (128 - 1)) % 128))
  rw [show (w.len - 1 + (128 - 1)) % 128 = rest.length - 1 by omega]
  exact h3 _ (by omega)

theorem turn_correct {order : (Fin 4 → Box) → List (Fin 4)} (most4 : ∀ box, (order box).length ≤ 4)
    {rest : List Quad} {t : Quad} {w : Walk} (h : Holds (rest ++ [t]) w) (f : Fits (rest ++ [t])) :
    Holds (rest ++ opened order t) (turn order w) ∧ Fits (rest ++ opened order t) := by
  obtain ⟨h1, h2, h3⟩ := holds_last h
  obtain ⟨f1, f2⟩ := fits_last f
  unfold turn
  rw [h2]
  cases t with
  | absent =>
    show Holds (rest ++ []) _ ∧ Fits (rest ++ [])
    rw [List.append_nil]
    exact ⟨holds_pop h f _, f2⟩
  | leaf l =>
    show Holds (rest ++ []) _ ∧ Fits (rest ++ [])
    rw [List.append_nil]
    exact ⟨holds_pop h f _, f2⟩
  | node box child =>
    have hc := most4 box
    have height : ∀ k, (child k).height + 1 ≤ (Quad.node box child).height := fun k => by
      have h1 := (height_node (box := box) (child := child) (n := (Quad.node box child).height - 1)).mp (by omega) k
      have h2 : 0 < (Quad.node box child).height := by
        simp only [Quad.height]
        omega
      omega
    have low := height 0
    simp only [maxLevels] at f1
    have place : (w.len - 1) % stackSize = rest.length := by
      simp only [stackSize]
      omega
    simp only [place]
    rw [ite_eq_left (show rest.length + 4 ≤ stackSize by simp only [stackSize]; omega)]
    show Holds (rest ++ (order box).map child) _ ∧ Fits (rest ++ (order box).map child)
    generalize order box = c at *
    have len : (rest ++ c.map child).length = rest.length + c.length := by simp
    refine ⟨⟨by rw [len]; show _ = w.len - 1 + c.length; omega, fun i hi => ?_, fun h0 => ?_⟩, fun i u hu => ?_⟩
    · rw [len] at hi
      show _ = some (if rest.length ≤ i ∧ i < rest.length + 4 then child (c.getD (i - rest.length) 0) else w.stack i)
      by_cases hr : i < rest.length
      · rw [List.getElem?_append_left hr, ite_eq_right (by omega)]
        exact h3 i hr
      · rw [List.getElem?_append_right (by omega), ite_eq_left (by omega), List.getElem?_map,
          List.getD_eq_getElem?_getD, List.getElem?_eq_getElem (show i - rest.length < c.length by omega)]
        rfl
    · rw [len]
      cases e : c.getLast? with
      | none =>
        have e := List.getLast?_eq_none_iff.mp e
        subst e
        have := (holds_pop h f []).2.2 (by simpa using h0)
        simpa using this
      | some k =>
        rw [List.getLast?_eq_getElem?] at e
        obtain ⟨hk, _⟩ := List.getElem?_eq_some_iff.mp e
        rw [List.getElem?_append_right (by omega), List.getElem?_map,
          show rest.length + c.length - 1 - rest.length = c.length - 1 by omega, e]
        rfl
    · by_cases hr : i < rest.length
      · rw [List.getElem?_append_left hr] at hu
        exact f2 i u hu
      · rw [List.getElem?_append_right (by omega), List.getElem?_map] at hu
        obtain ⟨k, hk, e⟩ := Option.map_eq_some_iff.mp hu
        obtain ⟨hi, _⟩ := List.getElem?_eq_some_iff.mp hk
        have := height k
        rw [← e]
        simp only [maxLevels]
        omega

theorem last_node {p : List Quad} {w : Walk} (h : Holds p w) (h0 : 0 < w.len) : ∃ rest t, p = rest ++ [t] := by
  rcases List.eq_nil_or_concat p with e | ⟨rest, t, e⟩
  · rw [e] at h
    exact absurd h.1 (by simp only [List.length_nil]; omega)
  · exact ⟨rest, t, by rw [e, List.concat_eq_append]⟩

theorem start_correct {root : Quad} (h : root.height ≤ maxLevels) : Holds [root] (start root) ∧ Fits [root] := by
  refine ⟨⟨rfl, fun i hi => ?_, fun _ => rfl⟩, fun i t ht => ?_⟩
  · simp only [List.length_singleton] at hi
    omega
  · obtain ⟨hi, e⟩ := List.getElem?_eq_some_iff.mp ht
    simp only [List.length_singleton] at hi
    have : i = 0 := by omega
    subst this
    rw [← show root = t from e]
    omega

/-! The results -/

/-- `new` puts each triangle in exactly one leaf, and no leaf is empty or too large. -/
theorem each_triangle_once {choose : List Nat → Option (Nat → Bool)} {most : Nat} {boxOf : Nat → Box}
    {pack : Box → Box} (hm : 0 < most) {n : Nat} (hn : 0 < n) {q : Quad}
    (e : tree choose most boxOf pack n = some q) :
    q.leaves.flatten.Perm (List.range n) ∧ ∀ l ∈ q.leaves, 0 < l.length ∧ l.length ≤ most := by
  obtain ⟨t, et, eq⟩ := Option.bind_eq_some_iff.mp e
  have b := build_correct hm _ _ t (by rw [List.length_range]; exact hn) et
  have c := compress_correct _ t q b.good eq
  exact ⟨c.1.flatten.trans b.once, fun l hl => b.small l (c.1.mem_iff.mp hl)⟩

/-- In the tree with 2 children, each box contains the boxes directly below it. -/
theorem builder_boxes_contain {choose : List Nat → Option (Nat → Bool)} {most : Nat} {boxOf : Nat → Box}
    (hm : 0 < most) {n : Nat} (hn : 0 < n) {t : Binary}
    (e : build choose most boxOf (3 * maxLevels) (List.range n) = some t) : t.Good boxOf :=
  (build_correct hm _ _ t (by rw [List.length_range]; exact hn) e).good

/-- After `new`, the packed box of each child contains the boxes of all triangles below it, and the tree has at most 42
levels of nodes. -/
theorem boxes_contain {choose : List Nat → Option (Nat → Bool)} {most : Nat} {boxOf : Nat → Box} {pack : Box → Box}
    (never_smaller : ∀ b, (pack b).contains b) (hm : 0 < most) {n : Nat} (hn : 0 < n) {q : Quad}
    (e : tree choose most boxOf pack n = some q) : q.Good boxOf ∧ q.height ≤ maxLevels := by
  obtain ⟨t, et, eq⟩ := Option.bind_eq_some_iff.mp e
  have c := compress_correct _ t q (builder_boxes_contain hm hn et) eq
  exact ⟨c.2.2 never_smaller, c.2.1⟩

/-- In a tree of at most 42 levels, no visitor needs more than the 128 places: a node always has 4 free places. -/
theorem stack_fits {root : Quad} (h : root.height ≤ maxLevels) {w : Walk} (r : Reachable root w) :
    w.len ≤ stackSize ∧ ∀ box child, 0 < w.len → w.next = .node box child → w.len - 1 + 4 ≤ stackSize := by
  have ⟨p, hp, fp⟩ : ∃ p, Holds p w ∧ Fits p := by
    induction r with
    | start => exact ⟨[root], start_correct h⟩
    | turn order _ h0 most4 ih =>
      obtain ⟨p, hp, fp⟩ := ih
      obtain ⟨rest, t, e⟩ := last_node hp h0
      subst e
      exact ⟨_, turn_correct most4 hp fp⟩
    | drop _ h0 ih =>
      obtain ⟨p, hp, fp⟩ := ih
      obtain ⟨rest, t, e⟩ := last_node hp h0
      subst e
      exact ⟨rest, holds_pop hp fp _, (fits_last fp).2⟩
  by_cases h0 : 0 < w.len
  · obtain ⟨rest, t, e⟩ := last_node hp h0
    subst e
    obtain ⟨h1, h2, _⟩ := holds_last hp
    have := (fits_last fp).1
    simp only [maxLevels, stackSize] at *
    refine ⟨by omega, fun box child _ e => ?_⟩
    rw [← h2, e] at this
    simp only [Quad.height] at this
    omega
  · exact ⟨by omega, fun _ _ h => absurd h h0⟩

theorem run_correct {order : (Fin 4 → Box) → List (Fin 4)} (most4 : ∀ box, (order box).length ≤ 4) (n : Nat)
    (p : List Quad) (w : Walk) (h : Holds p w) (f : Fits p) (enough : (p.map (turns order)).sum ≤ n) :
    (run order n w).len = 0 ∧ (run order n w).found = w.found ++ p.reverse.flatMap (visits order) := by
  have empty : ∀ {p : List Quad} {w : Walk}, Holds p w → w.len = 0 → p = [] := fun h e =>
    List.length_eq_zero_iff.mp (h.1.trans e)
  have positive : ∀ t, 0 < turns order t := fun t => by cases t <;> simp only [turns] <;> omega
  induction n generalizing p w with
  | zero =>
    by_cases h0 : w.len = 0
    · rw [empty h h0]
      exact ⟨h0, (List.append_nil _).symm⟩
    · obtain ⟨rest, t, e⟩ := last_node h (by omega)
      rw [e, List.map_append, List.sum_append] at enough
      simp only [List.map_cons, List.map_nil, List.sum_cons, List.sum_nil] at enough
      have := positive t
      omega
  | succ n ih =>
    unfold run
    split
    · next h0 =>
      rw [empty h h0]
      exact ⟨h0, (List.append_nil _).symm⟩
    · next h0 =>
      obtain ⟨rest, t, e⟩ := last_node h (by omega)
      subst e
      obtain ⟨h', f'⟩ := turn_correct most4 h f
      have work : turns order t = 1 + ((opened order t).map (turns order)).sum := by
        cases t <;> simp [turns, opened, List.map_map, Function.comp_def]
      rw [List.map_append, List.sum_append] at enough
      simp only [List.map_cons, List.map_nil, List.sum_cons, List.sum_nil] at enough
      have r := ih _ _ h' f' (by rw [List.map_append, List.sum_append]; omega)
      refine ⟨r.1, r.2.trans ?_⟩
      have same : (turn order w).found ++ (opened order t).reverse.flatMap (visits order) =
          w.found ++ visits order t := by
        unfold turn
        rw [(holds_last h).2.1]
        cases t with
        | absent => simp [opened, visits]
        | leaf l => simp [opened, visits]
        | node box child =>
          simp only [opened, visits, ← List.map_reverse, List.flatMap_map]
          split <;> rfl
      simp only [List.reverse_append, List.flatMap_append, List.reverse_cons, List.reverse_nil, List.nil_append,
        List.flatMap_cons, List.flatMap_nil, List.append_nil, ← List.append_assoc, same]

/-- In a tree of at most 42 levels, a walk without `drop` ends, and visits the leaves as a recursion without a stack does.
`order` is the same function for the whole walk. -/
theorem walk_ends {order : (Fin 4 → Box) → List (Fin 4)} (most4 : ∀ box, (order box).length ≤ 4) {root : Quad}
    (h : root.height ≤ maxLevels) :
    (run order (turns order root) (start root)).len = 0 ∧ walk order root = visits order root := by
  have s := start_correct h
  have r := run_correct most4 (turns order root) [root] _ s.1 s.2 (by simp)
  exact ⟨r.1, r.2.trans (by simp [start])⟩

theorem visits_all {boxOf : Nat → Box} {touches : Box → Prop} (mono : ∀ a b, a.contains b → touches b → touches a)
    {test : Box → Bool} (never_misses : ∀ b, touches b → test b = true) {i : Nat} (hit : touches (boxOf i)) (q : Quad) :
    q.Good boxOf → i ∈ q.leaves.flatten → i ∈ (visits (hits test) q).flatten := by
  induction q with
  | absent => exact fun _ h => h
  | leaf l => exact fun _ h => h
  | node box child ih =>
    intro good h
    obtain ⟨l, hl, hi⟩ := List.mem_flatten.mp h
    obtain ⟨k, hk, hl⟩ := List.mem_flatMap.mp hl
    have below : i ∈ (child k).leaves.flatten := List.mem_flatten.mpr ⟨l, hl, hi⟩
    obtain ⟨m, hm, hi⟩ := List.mem_flatten.mp (ih k (good k).2 below)
    have found := never_misses _ (mono _ _ ((good k).1 i below) hit)
    exact List.mem_flatten.mpr
      ⟨m, List.mem_flatMap.mpr ⟨k, List.mem_reverse.mpr (List.mem_filter.mpr ⟨hk, found⟩), hm⟩, hi⟩

/-- `touches` is what the query looks for. When the test of the query is true for each box that touches, a walk visits the
leaf of each triangle whose box touches. -/
theorem query_finds {choose : List Nat → Option (Nat → Bool)} {most : Nat} {boxOf : Nat → Box} {pack : Box → Box}
    (never_smaller : ∀ b, (pack b).contains b) (hm : 0 < most) {n : Nat} {q : Quad}
    (e : tree choose most boxOf pack n = some q) {touches : Box → Prop}
    (mono : ∀ a b, a.contains b → touches b → touches a) {test : Box → Bool}
    (never_misses : ∀ b, touches b → test b = true) {i : Nat} (hi : i < n) (hit : touches (boxOf i)) :
    i ∈ (walk (hits test) q).flatten := by
  have hn : 0 < n := by omega
  have b := boxes_contain never_smaller hm hn e
  have most4 : ∀ box, (hits test box).length ≤ 4 := fun box => List.length_filter_le _ kids
  rw [(walk_ends most4 b.2).2]
  exact visits_all mono never_misses hit q b.1
    ((each_triangle_once hm hn e).1.mem_iff.mpr (List.mem_range.mpr hi))

/-- The walk with `aabox4_vs_box` visits the leaf of each triangle whose box overlaps. -/
theorem box_query_finds {choose : List Nat → Option (Nat → Bool)} {most : Nat} {boxOf : Nat → Box} {pack : Box → Box}
    (never_smaller : ∀ b, (pack b).contains b) (hm : 0 < most) {n : Nat} {q : Quad}
    (e : tree choose most boxOf pack n = some q) (a : Box) {i : Nat} (hi : i < n) (hit : a.overlaps (boxOf i)) :
    i ∈ (walk (hits fun b => decide (a.overlaps b)) q).flatten := by
  refine query_finds never_smaller hm e (touches := a.overlaps) (fun b c h1 h2 => ?_)
    (fun b h => decide_eq_true h) hi hit
  simp only [Box.contains, Box.overlaps] at *
  omega

/-! The half floats of whole numbers up to 65504 -/

/-- `from_float` with `ToNegInf`: 11 bits stay. -/
def halfDown (x : Int) : Int :=
  let unit : Int := 2 ^ (x.natAbs.log2 - 10)
  x / unit * unit

def packHalf (b : Box) : Box :=
  ⟨halfDown b.x0, halfDown b.y0, halfDown b.z0, -halfDown (-b.x1), -halfDown (-b.y1), -halfDown (-b.z1)⟩

/-- So the assumption `never_smaller` is true for whole numbers. Kani proves it for the real function and all floats. -/
theorem packHalf_contains (b : Box) : (packHalf b).contains b := by
  have down : ∀ x, halfDown x ≤ x := fun x =>
    Int.ediv_mul_le x (Int.ne_of_gt (Int.pow_pos (by decide)))
  have up : ∀ x, x ≤ -halfDown (-x) := fun x => by
    have := down (-x)
    omega
  exact ⟨down _, down _, down _, up _, up _, up _⟩

end TriangleTree
