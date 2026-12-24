-- RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
-- SPDX-FileCopyrightText: 2021 Jorrit Rouwe
-- SPDX-FileCopyrightText: 2026 kuzar
-- SPDX-License-Identifier: MIT

import Arrays

/-! A model of `crates/rustyjolt-core/src/fixed_size_free_list.rs` for one thread. `none` is the index `INVALID`. -/

namespace FreeList
open Arrays

structure Pool where
  /-- The next free object, or the object itself while it is in use. -/
  next : Nat → Option Nat
  /-- The index in `first_free_and_tag`. -/
  firstFree : Option Nat
  firstNeverUsed : Nat
  capacity : Nat

def new (capacity : Nat) : Pool := ⟨fun _ => none, none, 0, capacity⟩

/-- `construct_object` -/
def construct (p : Pool) : Option Nat × Pool :=
  match p.firstFree with
  | some i => (some i, ⟨upd p.next i (some i), p.next i, p.firstNeverUsed, p.capacity⟩)
  | none =>
    if p.firstNeverUsed < p.capacity then
      (some p.firstNeverUsed,
        ⟨upd p.next p.firstNeverUsed (some p.firstNeverUsed), none, p.firstNeverUsed + 1, p.capacity⟩)
    else (none, p)

/-- `destruct_object` -/
def destruct (p : Pool) (i : Nat) : Pool := ⟨upd p.next i p.firstFree, some i, p.firstNeverUsed, p.capacity⟩

/-- The links from `first` go through the objects `free` to the end. -/
def Chain (next : Nat → Option Nat) : Option Nat → List Nat → Prop
  | first, [] => first = none
  | first, i :: free => first = some i ∧ Chain next (next i) free

/-- The objects in use are all that were used before and are not in the list. -/
def Uses (p : Pool) (used : Nat → Prop) : Prop :=
  ∃ free, Chain p.next p.firstFree free ∧ free.Nodup ∧ (∀ i ∈ free, i < p.firstNeverUsed) ∧
    p.firstNeverUsed ≤ p.capacity ∧ ∀ i, used i ↔ i < p.firstNeverUsed ∧ i ∉ free

theorem chain_upd (next : Nat → Option Nat) (i : Nat) (v first : Option Nat) (free : List Nat) (hi : i ∉ free)
    (h : Chain next first free) : Chain (upd next i v) first free := by
  induction free generalizing first with
  | nil => exact h
  | cons j free ih =>
    have hj : j ≠ i := fun e => hi (e ▸ List.mem_cons_self)
    refine ⟨h.1, ?_⟩
    rw [upd_ne hj]
    exact ih _ (fun h => hi (List.mem_cons_of_mem _ h)) h.2

theorem new_uses (capacity : Nat) : Uses (new capacity) fun _ => False :=
  ⟨[], rfl, List.nodup_nil, fun _ h => absurd h List.not_mem_nil, Nat.zero_le _,
    fun i => ⟨False.elim, fun h => absurd h.1 (Nat.not_lt_zero i)⟩⟩

/-- `construct_object` returns an object that nobody uses. -/
theorem construct_some (p : Pool) (used : Nat → Prop) (h : Uses p used) (i : Nat) (hi : (construct p).1 = some i) :
    ¬used i ∧ i < p.capacity ∧ Uses (construct p).2 fun k => used k ∨ k = i := by
  obtain ⟨next, firstFree, never, capacity⟩ := p
  obtain ⟨free, hc, hn, hb, hcap, hu⟩ := h
  dsimp only at hc hb hcap hu ⊢
  cases firstFree with
  | some j =>
    have e : j = i := Option.some.inj hi
    subst e
    cases free with
    | nil => cases hc
    | cons a free =>
      have ea : j = a := Option.some.inj hc.1
      subst ea
      have ⟨hj, hn⟩ := List.nodup_cons.mp hn
      have hjb := hb j List.mem_cons_self
      refine ⟨fun h => ((hu j).mp h).2 List.mem_cons_self, Nat.lt_of_lt_of_le hjb hcap,
        free, chain_upd _ _ _ _ _ hj hc.2, hn, fun k hk => hb k (List.mem_cons_of_mem _ hk), hcap, fun k => ?_⟩
      show used k ∨ k = j ↔ k < never ∧ k ∉ free
      rw [hu k]
      constructor
      · intro h
        rcases h with h | h
        · exact ⟨h.1, fun hk => h.2 (List.mem_cons_of_mem _ hk)⟩
        · rw [h]
          exact ⟨hjb, hj⟩
      · intro h
        by_cases hk : k = j
        · exact .inr hk
        · exact .inl ⟨h.1, fun hm => (List.mem_cons.mp hm).elim hk h.2⟩
  | none =>
    cases free with
    | cons a free => cases hc.1
    | nil =>
      by_cases hlt : never < capacity
      · have e : construct ⟨next, none, never, capacity⟩ =
            (some never, ⟨upd next never (some never), none, never + 1, capacity⟩) := ite_eq_left hlt
        rw [e] at hi ⊢
        have e : never = i := Option.some.inj hi
        subst e
        refine ⟨fun h => Nat.lt_irrefl _ ((hu _).mp h).1, hlt, [], rfl, List.nodup_nil,
          fun _ h => absurd h List.not_mem_nil, hlt, fun k => ?_⟩
        show used k ∨ k = never ↔ k < never + 1 ∧ k ∉ []
        constructor
        · intro h
          refine ⟨?_, List.not_mem_nil⟩
          rcases h with h | h
          · have := ((hu k).mp h).1
            omega
          · omega
        · intro h
          by_cases hk : k = never
          · exact .inr hk
          · exact .inl ((hu k).mpr ⟨by omega, List.not_mem_nil⟩)
      · have e : construct ⟨next, none, never, capacity⟩ = (none, ⟨next, none, never, capacity⟩) := ite_eq_right hlt
        rw [e] at hi
        exact absurd (show none = some i from hi) (by simp)

/-- `construct_object` returns `None` only when all objects are in use. -/
theorem construct_none (p : Pool) (used : Nat → Prop) (h : Uses p used) (hi : (construct p).1 = none) :
    (∀ k, k < p.capacity → used k) ∧ (construct p).2 = p := by
  obtain ⟨next, firstFree, never, capacity⟩ := p
  obtain ⟨free, hc, _, _, _, hu⟩ := h
  dsimp only at hc hu ⊢
  cases firstFree with
  | some j => exact absurd (show some j = none from hi) (by simp)
  | none =>
    cases free with
    | cons a free => cases hc.1
    | nil =>
      by_cases hlt : never < capacity
      · have e : construct ⟨next, none, never, capacity⟩ =
            (some never, ⟨upd next never (some never), none, never + 1, capacity⟩) := ite_eq_left hlt
        rw [e] at hi
        exact absurd (show some never = none from hi) (by simp)
      · have e : construct ⟨next, none, never, capacity⟩ = (none, ⟨next, none, never, capacity⟩) := ite_eq_right hlt
        rw [e]
        exact ⟨fun k hk => (hu k).mpr ⟨by omega, List.not_mem_nil⟩, rfl⟩

/-- `destruct_object` makes only this object free. -/
theorem destruct_uses (p : Pool) (used : Nat → Prop) (h : Uses p used) (i : Nat) (hi : used i) :
    Uses (destruct p i) fun k => used k ∧ k ≠ i := by
  obtain ⟨free, hc, hn, hb, hcap, hu⟩ := h
  have ⟨hlt, hni⟩ := (hu i).mp hi
  refine ⟨i :: free, ⟨rfl, ?_⟩, List.nodup_cons.mpr ⟨hni, hn⟩, fun k hk => ?_, hcap, fun k => ?_⟩
  · show Chain (upd p.next i p.firstFree) (upd p.next i p.firstFree i) free
    rw [upd_self]
    exact chain_upd _ _ _ _ _ hni hc
  · show k < p.firstNeverUsed
    rcases List.mem_cons.mp hk with e | hk
    · rw [e]
      exact hlt
    · exact hb k hk
  · show used k ∧ k ≠ i ↔ k < p.firstNeverUsed ∧ k ∉ i :: free
    rw [hu k]
    constructor
    · exact fun h => ⟨h.1.1, fun hm => (List.mem_cons.mp hm).elim h.2 h.1.2⟩
    · exact fun h => ⟨⟨h.1, fun hm => h.2 (List.mem_cons_of_mem _ hm)⟩, fun e => h.2 (e ▸ List.mem_cons_self)⟩

end FreeList
