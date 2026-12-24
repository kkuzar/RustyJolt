-- RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
-- SPDX-FileCopyrightText: 2021 Jorrit Rouwe
-- SPDX-FileCopyrightText: 2026 kuzar
-- SPDX-License-Identifier: MIT

/-! What several models share: arrays as functions, swaps, counting and orders. -/

namespace Arrays

def upd [DecidableEq α] (f : α → β) (a : α) (b : β) : α → β := fun x => if x = a then b else f x

theorem upd_self [DecidableEq α] (f : α → β) (a : α) (b : β) : upd f a b a = b := by
  show (if a = a then b else f a) = b
  exact ite_eq_left rfl

theorem upd_ne [DecidableEq α] {f : α → β} {a x : α} {b : β} (h : x ≠ a) : upd f a b x = f x := by
  show (if x = a then b else f x) = f x
  exact ite_eq_right h

/-- The first `n` elements. -/
def toList (f : Nat → α) (n : Nat) : List α := (List.range n).map f

def swap (f : Nat → α) (i j : Nat) : Nat → α := fun k => if j = k then f i else if i = k then f j else f k

theorem swap_right (f : Nat → α) (i j : Nat) : swap f i j j = f i := by
  show (if j = j then f i else if i = j then f j else f j) = f i
  exact ite_eq_left rfl

theorem swap_left (f : Nat → α) {i j : Nat} (h : i ≠ j) : swap f i j i = f j := by
  show (if j = i then f i else if i = i then f j else f i) = f j
  exact (ite_eq_right (show ¬j = i from fun e => h e.symm)).trans (ite_eq_left rfl)

theorem swap_ne (f : Nat → α) {i j k : Nat} (hi : k ≠ i) (hj : k ≠ j) : swap f i j k = f k := by
  show (if j = k then f i else if i = k then f j else f k) = f k
  exact (ite_eq_right (show ¬j = k from fun e => hj e.symm)).trans (ite_eq_right (show ¬i = k from fun e => hi e.symm))

theorem swap_perm (f : Nat → α) {i j n : Nat} (hi : i < n) (hj : j < n) :
    (toList (swap f i j) n).Perm (toList f n) := by
  have hi' : i < (toList f n).length := by simpa [toList] using hi
  have hj' : j < (toList f n).length := by simpa [toList] using hj
  refine .trans (.of_eq ?_) (List.set_set_perm hi' hj')
  apply List.ext_getElem
  · simp [toList]
  · intro k h1 h2
    simp [toList, swap, List.getElem_set]

theorem toList_getD (l : List α) (d : α) : toList (fun i => l.getD i d) l.length = l := by
  apply List.ext_getElem
  · simp [toList]
  · intro i h1 h2
    simp [toList, List.getD_eq_getElem?_getD, List.getElem?_eq_getElem h2]

theorem mem_take_toList {f : Nat → α} {n m : Nat} {a : α} (h : a ∈ (toList f n).take m) : ∃ k, k < m ∧ f k = a := by
  obtain ⟨k, hk, e⟩ := List.mem_take_iff_getElem.mp h
  exact ⟨k, by omega, by simpa [toList] using e⟩

theorem mem_drop_toList {f : Nat → α} {n m : Nat} {a : α} (h : a ∈ (toList f n).drop m) :
    ∃ k, m ≤ k ∧ k < n ∧ f k = a := by
  obtain ⟨k, hk, e⟩ := List.mem_drop_iff_getElem.mp h
  have hl : (toList f n).length = n := by simp [toList]
  exact ⟨m + k, by omega, by omega, by simpa [toList] using e⟩

/-- One write changes the number of elements with a property by at most one. -/
theorem countP_upd (c : Nat → β) (p : β → Bool) (n i : Nat) (x : β) (hi : i < n) :
    (List.range n).countP (fun j => p (upd c i x j)) + (p (c i)).toNat =
      (List.range n).countP (fun j => p (c j)) + (p x).toNat := by
  have t : ∀ b : Bool, (if b = true then 1 else 0) = b.toNat := by intro b; cases b <;> rfl
  induction n with
  | zero => omega
  | succ n ih =>
    simp only [List.range_succ, List.countP_append, List.countP_singleton, t]
    by_cases h : i = n
    · have same : (List.range n).countP (fun j => p (upd c i x j)) = (List.range n).countP (fun j => p (c j)) := by
        refine List.countP_congr fun j hj => ?_
        have hj := List.mem_range.mp hj
        show p (upd c i x j) = true ↔ p (c j) = true
        rw [upd_ne (show j ≠ i by omega)]
      rw [same, ← h, upd_self]
      omega
    · have := ih (by omega)
      rw [upd_ne (fun e => h e.symm)]
      omega

/-- `less` is a strict weak order. `less b a = false` means that `a` can stay before `b`. -/
structure StrictWeak (less : α → α → Bool) : Prop where
  asymm : ∀ a b, less a b = true → less b a = false
  trans : ∀ a b c, less b a = false → less c b = false → less c a = false

theorem StrictWeak.irrefl {less : α → α → Bool} (o : StrictWeak less) (a : α) : less a a = false := by
  cases h : less a a with
  | false => rfl
  | true => exact absurd (o.asymm a a h) (by simp [h])

theorem StrictWeak.lt_trans {less : α → α → Bool} (o : StrictWeak less) {a b c : α} (h1 : less a b = true)
    (h2 : less b c = true) : less a c = true := by
  cases h : less a c with
  | true => rfl
  | false => exact absurd (o.trans c a b h (o.asymm a b h1)) (by simp [h2])

end Arrays
