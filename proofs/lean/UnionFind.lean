-- RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
-- SPDX-FileCopyrightText: 2021 Jorrit Rouwe
-- SPDX-FileCopyrightText: 2026 kuzar
-- SPDX-License-Identifier: MIT

import Arrays

/-! A model of the links between bodies in `crates/rustyjolt-physics/src/island_builder.rs`, for one thread. -/

namespace UnionFind
open Arrays

/-- `lowest_body_index`. A link never goes to a higher index (`link_le`), so `<` is here the same as `!=` in Rust. -/
def root (links : Nat → Nat) (i : Nat) : Nat := if _h : links i < i then root links (links i) else i
termination_by i

/-- The end of `link_bodies`: makes a chain shorter. -/
def shorten (links : Nat → Nat) (low x : Nat) : Nat → Nat := if low < links x then upd links x low else links

/-- The link from the higher to the lower of two bodies, if they are different. -/
def join (links : Nat → Nat) (a b : Nat) : Nat → Nat := if a = b then links else upd links (max a b) (min a b)

/-- `link_bodies` with `n` active bodies. -/
def link (n : Nat) (links : Nat → Nat) (a b : Nat) : Nat → Nat :=
  if a < n ∧ b < n then
    shorten (shorten (join links (root links a) (root links b)) (min (root links a) (root links b)) a)
      (min (root links a) (root links b)) b
  else links

/-- The links after all calls of `link_bodies`; the last call is the first of the list. -/
def linkAll (n : Nat) : List (Nat × Nat) → Nat → Nat
  | [] => fun i => i
  | call :: calls => link n (linkAll n calls) call.1 call.2

/-- Two bodies are connected by the calls of `link_bodies`. A call with a body that is not active does nothing. -/
inductive Connected (n : Nat) (calls : List (Nat × Nat)) : Nat → Nat → Prop
  | call {a b : Nat} : (a, b) ∈ calls → a < n → b < n → Connected n calls a b
  | refl (a : Nat) : Connected n calls a a
  | symm {a b : Nat} : Connected n calls a b → Connected n calls b a
  | trans {a b c : Nat} : Connected n calls a b → Connected n calls b c → Connected n calls a c

theorem root_step (links : Nat → Nat) (i : Nat) (h : links i < i) : root links i = root links (links i) := by
  conv => lhs; unfold root
  exact dite_eq_left h

theorem root_stop (links : Nat → Nat) (i : Nat) (h : ¬links i < i) : root links i = i := by
  unfold root
  exact dite_eq_right h

/-- `root` is the only function with these two properties. -/
theorem root_unique (links r : Nat → Nat) (h1 : ∀ i, ¬links i < i → r i = i)
    (h2 : ∀ i, links i < i → r i = r (links i)) (i : Nat) : root links i = r i := by
  induction i using Nat.strongRecOn with
  | ind i ih =>
    by_cases h : links i < i
    · exact ((root_step links i h).trans (ih _ h)).trans (h2 i h).symm
    · exact (root_stop links i h).trans (h1 i h).symm

theorem root_spec (links : Nat → Nat) (i : Nat) :
    root links i ≤ i ∧ ¬links (root links i) < root links i := by
  induction i using Nat.strongRecOn with
  | ind i ih =>
    by_cases h : links i < i
    · have := ih _ h
      rw [root_step links i h]
      exact ⟨by omega, this.2⟩
    · rw [root_stop links i h]
      exact ⟨Nat.le_refl i, h⟩

theorem root_root (links : Nat → Nat) (i : Nat) : root links (root links i) = root links i :=
  root_stop links _ (root_spec links i).2

theorem root_join (links : Nat → Nat) (a b : Nat) (ha : root links a = a) (hb : root links b = b) (i : Nat) :
    root (join links a b) i = if root links i = max a b then min a b else root links i := by
  by_cases hab : a = b
  · have e : join links a b = links := ite_eq_left hab
    rw [e]
    split <;> omega
  · have e : join links a b = upd links (max a b) (min a b) := ite_eq_right hab
    have hmin : root links (min a b) = min a b := by
      rcases Nat.le_total a b with h | h
      · rw [Nat.min_eq_left h, ha]
      · rw [Nat.min_eq_right h, hb]
    have hmax : root links (max a b) = max a b := by
      rcases Nat.le_total a b with h | h
      · rw [Nat.max_eq_right h, hb]
      · rw [Nat.max_eq_left h, ha]
    have hlt : min a b < max a b := by omega
    rw [e]
    generalize min a b = low at *
    generalize max a b = high at *
    refine root_unique _ (fun i => if root links i = high then low else root links i) ?_ ?_ i
    · intro i hi
      show (if root links i = high then low else root links i) = i
      by_cases he : i = high
      · rw [he, upd_self] at hi
        exact absurd hlt hi
      · rw [upd_ne he] at hi
        rw [root_stop links i hi]
        exact ite_eq_right he
    · intro i hi
      show (if root links i = high then low else root links i) =
        if root links (upd links high low i) = high then low else root links (upd links high low i)
      by_cases he : i = high
      · rw [he, upd_self, hmin, hmax]
        exact (ite_eq_left rfl).trans (ite_eq_right (show ¬low = high by omega)).symm
      · rw [upd_ne he] at hi ⊢
        rw [root_step links i hi]

theorem root_shorten (links : Nat → Nat) (low x : Nat) (h : root links x = low) (i : Nat) :
    root (shorten links low x) i = root links i := by
  have hx := root_spec links x
  unfold shorten
  split
  · next hl =>
    refine root_unique _ (root links) ?_ ?_ i
    · intro i hi
      by_cases he : i = x
      · rw [he, upd_self] at hi
        rw [he]
        omega
      · rw [upd_ne he] at hi
        exact root_stop links i hi
    · intro i hi
      by_cases he : i = x
      · rw [he, upd_self, ← h]
        exact (root_root links x).symm
      · rw [upd_ne he] at hi ⊢
        exact root_step links i hi
  · rfl

theorem root_link (n : Nat) (links : Nat → Nat) (a b : Nat) (ha : a < n) (hb : b < n) (i : Nat) :
    root (link n links a b) i =
      if root links i = max (root links a) (root links b) then min (root links a) (root links b) else root links i := by
  have joined := root_join links (root links a) (root links b) (root_root links a) (root_root links b)
  have h1 : root (join links (root links a) (root links b)) a = min (root links a) (root links b) := by
    rw [joined]
    split <;> omega
  have h2 : root (join links (root links a) (root links b)) b = min (root links a) (root links b) := by
    rw [joined]
    split <;> omega
  have e : link n links a b = shorten (shorten (join links (root links a) (root links b))
      (min (root links a) (root links b)) a) (min (root links a) (root links b)) b := ite_eq_left ⟨ha, hb⟩
  rw [e, root_shorten _ _ _ ((root_shorten _ _ _ h1 b).trans h2), root_shorten _ _ _ h1, joined]

theorem Connected.more {n : Nat} {calls : List (Nat × Nat)} {a b : Nat} (first : Nat × Nat)
    (h : Connected n calls a b) : Connected n (first :: calls) a b := by
  induction h with
  | call h ha hb => exact .call (List.mem_cons_of_mem _ h) ha hb
  | refl a => exact .refl a
  | symm _ ih => exact .symm ih
  | trans _ _ ih1 ih2 => exact .trans ih1 ih2

/-- A relation that has all calls and is an equivalence has all connected bodies. -/
theorem Connected.least {n : Nat} {calls : List (Nat × Nat)} (r : Nat → Nat)
    (h : ∀ a b, (a, b) ∈ calls → a < n → b < n → r a = r b) {a b : Nat} (c : Connected n calls a b) : r a = r b := by
  induction c with
  | call hm ha hb => exact h _ _ hm ha hb
  | refl a => rfl
  | symm _ ih => exact ih.symm
  | trans _ _ ih1 ih2 => exact ih1.trans ih2

/-- Two bodies have the same root exactly when the calls of `link_bodies` connect them. -/
theorem same_root_iff_connected (n : Nat) (calls : List (Nat × Nat)) (a b : Nat) :
    root (linkAll n calls) a = root (linkAll n calls) b ↔ Connected n calls a b := by
  induction calls generalizing a b with
  | nil =>
    have stop : ∀ i, root (linkAll n []) i = i := fun i => root_stop _ i (Nat.lt_irrefl i)
    constructor
    · intro h
      rw [stop, stop] at h
      rw [h]
      exact .refl b
    · exact Connected.least (root (linkAll n [])) fun _ _ hm => absurd hm List.not_mem_nil
  | cons first calls ih =>
    obtain ⟨x, y⟩ := first
    show root (link n (linkAll n calls) x y) a = root (link n (linkAll n calls) x y) b ↔ _
    by_cases h : x < n ∧ y < n
    · have new := root_link n (linkAll n calls) x y h.1 h.2
      constructor
      · intro e
        rw [new a, new b] at e
        have hxy : Connected n ((x, y) :: calls) x y := .call List.mem_cons_self h.1 h.2
        have old : ∀ a b, root (linkAll n calls) a = root (linkAll n calls) b → Connected n ((x, y) :: calls) a b :=
          fun a b e => ((ih a b).mp e).more (x, y)
        have o1 := old a b
        have o2 := old a x
        have o3 := old b y
        have o4 := old a y
        have o5 := old b x
        generalize root (linkAll n calls) a = ra at *
        generalize root (linkAll n calls) b = rb at *
        generalize root (linkAll n calls) x = rx at *
        generalize root (linkAll n calls) y = ry at *
        have choice : ra = rb ∨ (ra = rx ∧ rb = ry) ∨ (ra = ry ∧ rb = rx) := by
          by_cases h1 : ra = max rx ry
          · rw [ite_eq_left h1] at e
            by_cases h2 : rb = max rx ry
            · omega
            · rw [ite_eq_right h2] at e
              omega
          · rw [ite_eq_right h1] at e
            by_cases h2 : rb = max rx ry
            · rw [ite_eq_left h2] at e
              omega
            · rw [ite_eq_right h2] at e
              omega
        rcases choice with e | ⟨e1, e2⟩ | ⟨e1, e2⟩
        · exact o1 e
        · exact .trans (o2 e1) (.trans hxy (.symm (o3 e2)))
        · exact .trans (o4 e1) (.trans (.symm hxy) (.symm (o5 e2)))
      · refine Connected.least (root (link n (linkAll n calls) x y)) fun a b hm ha hb => ?_
        rcases List.mem_cons.mp hm with e | hm
        · rw [show a = x from congrArg Prod.fst e, show b = y from congrArg Prod.snd e, new x, new y]
          split <;> split <;> omega
        · rw [new a, new b, (ih a b).mpr (.call hm ha hb)]
    · have same : link n (linkAll n calls) x y = linkAll n calls := ite_eq_right h
      rw [same]
      constructor
      · exact fun e => ((ih a b).mp e).more (x, y)
      · refine Connected.least (root (linkAll n calls)) fun a b hm ha hb => ?_
        rcases List.mem_cons.mp hm with e | hm
        · have ea : a = x := congrArg Prod.fst e
          have eb : b = y := congrArg Prod.snd e
          exact absurd (show x < n ∧ y < n from ⟨by omega, by omega⟩) h
        · exact (ih a b).mpr (.call hm ha hb)

/-- The root is the lowest of all connected bodies. -/
theorem root_is_lowest (n : Nat) (calls : List (Nat × Nat)) (a : Nat) :
    Connected n calls a (root (linkAll n calls) a) ∧
      ∀ b, Connected n calls a b → root (linkAll n calls) a ≤ b := by
  refine ⟨(same_root_iff_connected n calls _ _).mp (root_root _ a).symm, fun b h => ?_⟩
  rw [(same_root_iff_connected n calls a b).mpr h]
  exact (root_spec _ b).1

theorem upd_le {links : Nat → Nat} {x low : Nat} (h : ∀ i, links i ≤ i) (hx : low ≤ x) (i : Nat) :
    upd links x low i ≤ i := by
  by_cases he : i = x
  · rw [he, upd_self]
    exact hx
  · rw [upd_ne he]
    exact h i

theorem shorten_le {links : Nat → Nat} (low x : Nat) (h : ∀ i, links i ≤ i) (i : Nat) :
    shorten links low x i ≤ i := by
  unfold shorten
  split
  · next hl => exact upd_le h (Nat.le_trans (Nat.le_of_lt hl) (h x)) i
  · exact h i

/-- No link goes to a higher index. -/
theorem link_le (n : Nat) (calls : List (Nat × Nat)) (i : Nat) : linkAll n calls i ≤ i := by
  induction calls generalizing i with
  | nil => exact Nat.le_refl i
  | cons first calls ih =>
    show link n (linkAll n calls) first.1 first.2 i ≤ i
    unfold link
    split
    · refine shorten_le _ _ (shorten_le _ _ fun i => ?_) i
      unfold join
      split
      · exact ih i
      · exact upd_le ih (by omega) i
    · exact ih i

end UnionFind
