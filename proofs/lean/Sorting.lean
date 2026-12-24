-- RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
-- SPDX-FileCopyrightText: 2021 Jorrit Rouwe
-- SPDX-FileCopyrightText: 2026 kuzar
-- SPDX-License-Identifier: MIT

import Arrays

/-! Models of `insertion_sort.rs`, `quick_sort.rs` and `binary_heap.rs` in `crates/rustyjolt-core/src`. -/

namespace Sorting
open Arrays

variable {α : Type} (less : α → α → Bool)

abbrev Sorted (l : List α) : Prop := l.Pairwise fun a b => less b a = false

/-! ### `insertion_sort` -/

/-- The search for the place of `x` from the end. The list is the sorted part, the last element first. -/
def insertDown (x : α) : List α → List α
  | [] => [x]
  | a :: r => if less x a then a :: insertDown x r else x :: a :: r

/-- One element: Rust compares it first with the lowest. -/
def insertStep (r : List α) (x : α) : List α :=
  match r.getLast? with
  | some lowest => if less x lowest then r ++ [x] else insertDown less x r
  | none => [x]

def insertionSort (l : List α) : List α := (l.foldl (insertStep less) []).reverse

theorem insertDown_perm (x : α) (r : List α) : (insertDown less x r).Perm (x :: r) := by
  induction r with
  | nil => exact .refl _
  | cons a r ih =>
    unfold insertDown
    split
    · exact (ih.cons a).trans (.swap x a r)
    · exact .refl _

variable {less}

theorem insertDown_sorted (o : StrictWeak less) (x : α) (r : List α) (h : r.Pairwise fun a b => less a b = false) :
    (insertDown less x r).Pairwise fun a b => less a b = false := by
  induction r with
  | nil => simp [insertDown]
  | cons a r ih =>
    have ⟨h1, h2⟩ := List.pairwise_cons.mp h
    unfold insertDown
    split
    · next hx =>
      refine List.pairwise_cons.mpr ⟨fun y hy => ?_, ih h2⟩
      rcases List.mem_cons.mp ((insertDown_perm less x r).mem_iff.mp hy) with e | hy
      · rw [e]
        exact o.asymm _ _ hx
      · exact h1 y hy
    · next hx =>
      have hx : less x a = false := by simpa using hx
      refine List.pairwise_cons.mpr ⟨fun y hy => ?_, h⟩
      rcases List.mem_cons.mp hy with e | hy
      · rw [e]
        exact hx
      · exact o.trans y a x (h1 y hy) hx

theorem insertDown_last (o : StrictWeak less) (x : α) : ∀ (r : List α) (low : α),
    (r.Pairwise fun a b => less a b = false) → r.getLast? = some low → less x low = true →
    insertDown less x r = r ++ [x]
  | [], _, _, hl, _ => by simp at hl
  | [a], low, _, hl, hx => by
    have e : a = low := by simpa using hl
    rw [← e] at hx
    simp [insertDown, hx]
  | a :: b :: r, low, h, hl, hx => by
    have ⟨h1, h2⟩ := List.pairwise_cons.mp h
    rw [List.getLast?_cons_cons] at hl
    have hxa : less x a = true := by
      cases hc : less x a with
      | true => rfl
      | false => exact absurd (o.trans low a x (h1 low (List.mem_of_getLast? hl)) hc) (by simp [hx])
    have e : insertDown less x (a :: b :: r) = a :: insertDown less x (b :: r) := by
      show (if less x a = true then a :: insertDown less x (b :: r) else x :: a :: b :: r) = _
      exact ite_eq_left hxa
    exact e.trans (congrArg (a :: ·) (insertDown_last o x (b :: r) low h2 hl hx))

theorem insertStep_eq (o : StrictWeak less) (r : List α) (x : α) (h : r.Pairwise fun a b => less a b = false) :
    insertStep less r x = insertDown less x r := by
  unfold insertStep
  split
  · next low hl =>
    split
    · next hx => exact (insertDown_last o x r low h hl hx).symm
    · rfl
  · next hl =>
    have e := List.getLast?_eq_none_iff.mp hl
    subst e
    rfl

theorem insertionSort_correct (o : StrictWeak less) (l : List α) :
    (insertionSort less l).Perm l ∧ Sorted less (insertionSort less l) := by
  have key : ∀ (l r : List α), (r.Pairwise fun a b => less a b = false) →
      (l.foldl (insertStep less) r).Perm (l ++ r) ∧
        (l.foldl (insertStep less) r).Pairwise fun a b => less a b = false := by
    intro l
    induction l with
    | nil => exact fun r h => ⟨.refl _, h⟩
    | cons x l ih =>
      intro r h
      rw [List.foldl_cons, insertStep_eq o r x h]
      have ⟨p, s⟩ := ih _ (insertDown_sorted o x r h)
      exact ⟨p.trans (((insertDown_perm less x r).append_left l).trans List.perm_middle), s⟩
  have ⟨p, s⟩ := key l [] .nil
  rw [List.append_nil] at p
  exact ⟨(List.reverse_perm _).trans p, List.pairwise_reverse.mpr s⟩

/-! ### `quick_sort` -/

variable (less)

/-- `while less(&elements[i], &pivot)`. The first number is a limit for the steps that is never reached. -/
def scanUp (e : Nat → α) (pivot : α) : Nat → Nat → Nat
  | 0, i => i
  | f + 1, i => if less (e i) pivot then scanUp e pivot f (i + 1) else i

/-- `while less(&pivot, &elements[j])` -/
def scanDown (e : Nat → α) (pivot : α) : Nat → Nat
  | 0 => 0
  | j + 1 => if less pivot (e (j + 1)) then scanDown e pivot j else j + 1

/-- Hoare's partition of `n` elements. The results are the elements and `j`. The first number is a limit again. -/
def partitionLoop (pivot : α) (n : Nat) : Nat → (Nat → α) → Nat → Nat → (Nat → α) × Nat
  | 0, e, _, j => (e, j)
  | f + 1, e, i, j =>
    if scanDown less e pivot (j - 1) ≤ scanUp less e pivot n i then (e, scanDown less e pivot (j - 1))
    else partitionLoop pivot n f (swap e (scanUp less e pivot n i) (scanDown less e pivot (j - 1)))
      (scanUp less e pivot n i + 1) (scanDown less e pivot (j - 1))

/-- The comparisons of `ninther`. -/
def nintherPairs (n : Nat) : List (Nat × Nat) :=
  let last := n - 1
  let d := last / 8
  let m := last / 2
  [(0, d), (0, 2 * d), (d, 2 * d), (m - d, m), (m - d, m + d), (m, m + d), (last - 2 * d, last - d),
    (last - 2 * d, last), (last - d, last), (d, m), (d, last - d), (m, last - d)]

/-- `&mut [T]`. As a structure it is not calculated again for each element. -/
structure Slice (α : Type) where
  length : Nat
  get : Nat → α

def compareSwap (e : Slice α) (ab : Nat × Nat) : Slice α :=
  if less (e.get ab.2) (e.get ab.1) then ⟨e.length, swap e.get ab.1 ab.2⟩ else e

def ninther (e : Slice α) : Slice α := (nintherPairs e.length).foldl (compareSwap less) e

def partition (e : Nat → α) (n : Nat) : (Nat → α) × Nat :=
  partitionLoop less ((ninther less ⟨n, e⟩).get ((n - 1) / 2)) n n (ninther less ⟨n, e⟩).get 0 n

/-- The two parts are separate, so it does not matter which one Rust sorts first. The first number is a limit. -/
def quickSort [Inhabited α] : Nat → List α → List α
  | 0, l => l
  | f + 1, l =>
    if 32 < l.length then
      let r := partition less (fun i => l.getD i default) l.length
      quickSort f ((toList r.1 l.length).take (r.2 + 1)) ++ quickSort f ((toList r.1 l.length).drop (r.2 + 1))
    else insertionSort less l

theorem scanUp_spec (e : Nat → α) (pivot : α) (f i w : Nat) (h1 : i ≤ w) (h2 : w ≤ i + f)
    (hw : less (e w) pivot = false) :
    i ≤ scanUp less e pivot f i ∧ scanUp less e pivot f i ≤ w ∧ less (e (scanUp less e pivot f i)) pivot = false ∧
      ∀ k, i ≤ k → k < scanUp less e pivot f i → less (e k) pivot = true := by
  induction f generalizing i with
  | zero =>
    have : i = w := by omega
    subst this
    exact ⟨Nat.le_refl _, Nat.le_refl _, hw, fun k h1 h2 => absurd h2 (Nat.not_lt.mpr h1)⟩
  | succ f ih =>
    unfold scanUp
    split
    · next hx =>
      have : i ≠ w := by
        intro e
        rw [e, hw] at hx
        cases hx
      have ⟨a, b, c, d⟩ := ih (i + 1) (by omega) (by omega)
      refine ⟨by omega, b, c, fun k h1 h2 => ?_⟩
      by_cases hk : k = i
      · rw [hk]
        exact hx
      · exact d k (by omega) h2
    · next hx =>
      exact ⟨Nat.le_refl _, h1, by simpa using hx, fun k h1 h2 => absurd h2 (Nat.not_lt.mpr h1)⟩

theorem scanDown_spec (e : Nat → α) (pivot : α) (j w : Nat) (h1 : w ≤ j) (hw : less pivot (e w) = false) :
    w ≤ scanDown less e pivot j ∧ scanDown less e pivot j ≤ j ∧ less pivot (e (scanDown less e pivot j)) = false ∧
      ∀ k, scanDown less e pivot j < k → k ≤ j → less pivot (e k) = true := by
  induction j with
  | zero =>
    have : w = 0 := by omega
    subst this
    exact ⟨Nat.le_refl _, Nat.le_refl _, hw, fun k h1 h2 => absurd h1 (Nat.not_lt.mpr h2)⟩
  | succ j ih =>
    unfold scanDown
    split
    · next hx =>
      have : w ≠ j + 1 := by
        intro e
        rw [← e, hw] at hx
        cases hx
      have ⟨a, b, c, d⟩ := ih (by omega)
      refine ⟨a, by omega, c, fun k h1 h2 => ?_⟩
      by_cases hk : k = j + 1
      · rw [hk]
        exact hx
      · exact d k h1 (by omega)
    · next hx =>
      exact ⟨h1, Nat.le_refl _, by simpa using hx, fun k h1 h2 => absurd h1 (Nat.not_lt.mpr h2)⟩

/-- What the loop of the partition keeps true. `up` and `down` are the elements that stop the two scans. -/
structure Parted (pivot : α) (n : Nat) (e : Nat → α) (i j : Nat) : Prop where
  low : ∀ k, k < i → less pivot (e k) = false
  high : ∀ k, j ≤ k → k < n → less (e k) pivot = false
  up : ∃ w, i ≤ w ∧ w < n ∧ less (e w) pivot = false ∧ (j < n ∨ w + 1 < n)
  down : ∃ w, w < j ∧ less pivot (e w) = false
  j_le : j ≤ n

variable {less}

theorem partitionLoop_spec (o : StrictWeak less) (pivot : α) (n f : Nat) (e : Nat → α) (i j : Nat) (hj : j ≤ f)
    (h : Parted less pivot n e i j) :
    (toList (partitionLoop less pivot n f e i j).1 n).Perm (toList e n) ∧
      (partitionLoop less pivot n f e i j).2 + 1 < n ∧
      (∀ k, k ≤ (partitionLoop less pivot n f e i j).2 →
        less pivot ((partitionLoop less pivot n f e i j).1 k) = false) ∧
      ∀ k, (partitionLoop less pivot n f e i j).2 < k → k < n →
        less ((partitionLoop less pivot n f e i j).1 k) pivot = false := by
  induction f generalizing e i j with
  | zero =>
    obtain ⟨w, hw, _⟩ := h.down
    omega
  | succ f ih =>
    obtain ⟨u, hu1, hu2, hu3, hu4⟩ := h.up
    obtain ⟨d, hd1, hd2⟩ := h.down
    have hjn := h.j_le
    have ⟨a1, a2, a3, a4⟩ := scanUp_spec less e pivot n i u hu1 (by omega) hu3
    have ⟨b1, b2, b3, b4⟩ := scanDown_spec less e pivot (j - 1) d (by omega) hd2
    unfold partitionLoop
    generalize scanUp less e pivot n i = i' at *
    generalize scanDown less e pivot (j - 1) = j' at *
    have low : ∀ k, k < i' → less pivot (e k) = false := by
      intro k hk
      by_cases hi : k < i
      · exact h.low k hi
      · exact o.asymm _ _ (a4 k (by omega) hk)
    have high : ∀ k, j' < k → k < n → less (e k) pivot = false := by
      intro k hk hn
      by_cases hi : j ≤ k
      · exact h.high k hi hn
      · exact o.asymm _ _ (b4 k hk (by omega))
    split
    · next hle =>
      refine ⟨.refl _, ?_, fun k hk => ?_, high⟩
      · show j' + 1 < n
        omega
      · replace hk : k ≤ j' := hk
        by_cases hi : k < i'
        · exact low k hi
        · have : k = j' := by omega
          show less pivot (e k) = false
          rw [this]
          exact b3
    · next hle =>
      have hne : i' ≠ j' := by omega
      have ⟨p, r⟩ := ih (swap e i' j') (i' + 1) j' (by omega) {
        low := fun k hk => by
          by_cases hi : k = i'
          · rw [hi, swap_left e hne]
            exact b3
          · rw [swap_ne e hi (show k ≠ j' by omega)]
            exact low k (by omega)
        high := fun k hk hn => by
          by_cases hi : k = j'
          · rw [hi, swap_right]
            exact a3
          · rw [swap_ne e (show k ≠ i' by omega) hi]
            exact high k (by omega) hn
        up := ⟨j', by omega, by omega, by rw [swap_right]; exact a3, .inl (by omega)⟩
        down := ⟨i', by omega, by rw [swap_left e hne]; exact b3⟩
        j_le := by omega }
      exact ⟨p.trans (swap_perm e (by omega) (by omega)), r⟩

theorem ninther_perm (n : Nat) (hn : 0 < n) (e : Nat → α) :
    (toList (ninther less ⟨n, e⟩).get n).Perm (toList e n) := by
  have key : ∀ (ps : List (Nat × Nat)) (e : Slice α), (∀ q ∈ ps, q.1 < n ∧ q.2 < n) →
      (toList (ps.foldl (compareSwap less) e).get n).Perm (toList e.get n) := by
    intro ps
    induction ps with
    | nil => exact fun e _ => .refl _
    | cons q ps ih =>
      intro e h
      have ⟨h1, h2⟩ := h q List.mem_cons_self
      refine (ih (compareSwap less e q) fun q hq => h q (List.mem_cons_of_mem _ hq)).trans ?_
      unfold compareSwap
      split
      · exact swap_perm e.get h1 h2
      · exact .refl _
  refine key _ ⟨n, e⟩ fun q hq => ?_
  replace hq : q ∈ nintherPairs n := hq
  simp only [nintherPairs, List.mem_cons, List.not_mem_nil, or_false] at hq
  rcases hq with h | h | h | h | h | h | h | h | h | h | h | h <;> rw [h] <;> constructor <;> dsimp only <;> omega

theorem partition_spec (o : StrictWeak less) (e : Nat → α) (n : Nat) (hn : 2 < n) :
    (toList (partition less e n).1 n).Perm (toList e n) ∧ (partition less e n).2 + 1 < n ∧
      ∃ pivot, (∀ k, k ≤ (partition less e n).2 → less pivot ((partition less e n).1 k) = false) ∧
        ∀ k, (partition less e n).2 < k → k < n → less ((partition less e n).1 k) pivot = false := by
  have hp := ninther_perm (less := less) n (by omega) e
  unfold partition
  generalize (ninther less ⟨n, e⟩).get = e' at *
  have ⟨p, b, r⟩ := partitionLoop_spec o (e' ((n - 1) / 2)) n n e' 0 n (Nat.le_refl n) {
    low := fun k hk => absurd hk (Nat.not_lt_zero k)
    high := fun k h1 h2 => absurd h2 (Nat.not_lt.mpr h1)
    up := ⟨(n - 1) / 2, Nat.zero_le _, by omega, o.irrefl _, .inr (by omega)⟩
    down := ⟨(n - 1) / 2, by omega, o.irrefl _⟩
    j_le := Nat.le_refl n }
  exact ⟨p.trans hp, b, _, r⟩

theorem quickSort_correct [Inhabited α] (o : StrictWeak less) (f : Nat) (l : List α) (h : l.length ≤ f) :
    (quickSort less f l).Perm l ∧ Sorted less (quickSort less f l) := by
  induction f generalizing l with
  | zero =>
    rw [List.eq_nil_of_length_eq_zero (Nat.le_zero.mp h)]
    exact ⟨.refl _, .nil⟩
  | succ f ih =>
    simp only [quickSort]
    split
    · next hl =>
      have ⟨hp, hb, pivot, h1, h2⟩ := partition_spec o (fun i => l.getD i default) l.length (by omega)
      rw [toList_getD] at hp
      generalize partition less (fun i => l.getD i default) l.length = r at *
      have hlen := hp.length_eq
      have ⟨p1, s1⟩ := ih ((toList r.1 l.length).take (r.2 + 1)) (by rw [List.length_take]; omega)
      have ⟨p2, s2⟩ := ih ((toList r.1 l.length).drop (r.2 + 1)) (by rw [List.length_drop]; omega)
      refine ⟨((p1.append p2).trans (.of_eq (List.take_append_drop _ _))).trans hp,
        List.pairwise_append.mpr ⟨s1, s2, fun a ha b hb => ?_⟩⟩
      obtain ⟨i, hi, ea⟩ := mem_take_toList (p1.mem_iff.mp ha)
      obtain ⟨j, hj, hjn, eb⟩ := mem_drop_toList (p2.mem_iff.mp hb)
      rw [← ea, ← eb]
      exact o.trans _ pivot _ (h1 i (by omega)) (h2 j (by omega) hjn)
    · exact insertionSort_correct o l

/-! ### `binary_heap_push` and `binary_heap_pop` -/

variable (less)

/-- No element is larger than its parent. -/
abbrev IsHeap (e : Nat → α) (n : Nat) : Prop := ∀ k, 0 < k → k < n → less (e ((k - 1) / 2)) (e k) = false

/-- The loop of `binary_heap_push`. The first number is a limit for the steps that is never reached. -/
def siftUp : Nat → (Nat → α) → Nat → Nat → α
  | 0, e, _ => e
  | f + 1, e, c =>
    if c = 0 then e
    else if less (e ((c - 1) / 2)) (e c) then siftUp f (swap e ((c - 1) / 2) c) ((c - 1) / 2) else e

def push (e : Nat → α) (n : Nat) : Nat → α := siftUp less n e (n - 1)

def larger (e : Nat → α) (count l child : Nat) : Nat :=
  if child < count ∧ less (e l) (e child) = true then child else l

def largest (e : Nat → α) (count c : Nat) : Nat := larger less e count (larger less e count c (2 * c + 1)) (2 * c + 2)

/-- The loop of `binary_heap_pop`. The first number is a limit again. -/
def siftDown (count : Nat) : Nat → (Nat → α) → Nat → Nat → α
  | 0, e, _ => e
  | f + 1, e, c =>
    if largest less e count c = c then e
    else siftDown count f (swap e c (largest less e count c)) (largest less e count c)

def pop (e : Nat → α) (n : Nat) : Nat → α := siftDown less (n - 1) n (swap e 0 (n - 1)) 0

variable {less}

theorem siftUp_spec (o : StrictWeak less) (n f : Nat) (e : Nat → α) (c : Nat) (hc : c < n) (hf : c ≤ f)
    (h1 : ∀ k, 0 < k → k < n → k ≠ c → less (e ((k - 1) / 2)) (e k) = false)
    (h2 : ∀ k, 0 < k → k < n → (k - 1) / 2 = c → 0 < c → less (e ((c - 1) / 2)) (e k) = false) :
    (toList (siftUp less f e c) n).Perm (toList e n) ∧ IsHeap less (siftUp less f e c) n := by
  induction f generalizing e c with
  | zero => exact ⟨.refl _, fun k a b => h1 k a b (by omega)⟩
  | succ f ih =>
    unfold siftUp
    split
    · exact ⟨.refl _, fun k a b => h1 k a b (by omega)⟩
    · next h0 =>
      split
      · next hx =>
        have e1 : swap e ((c - 1) / 2) c ((c - 1) / 2) = e c := swap_left e (by omega)
        have e2 : swap e ((c - 1) / 2) c c = e ((c - 1) / 2) := swap_right e _ _
        have e3 : ∀ k, k ≠ (c - 1) / 2 → k ≠ c → swap e ((c - 1) / 2) c k = e k := fun k => swap_ne e
        have lt := o.asymm _ _ hx
        have ⟨p, s⟩ := ih (swap e ((c - 1) / 2) c) ((c - 1) / 2) (by omega) (by omega)
          (by
            intro k a b hk
            by_cases hkc : k = c
            · rw [hkc, e1, e2]
              exact lt
            · rw [e3 k hk hkc]
              by_cases hp : (k - 1) / 2 = c
              · rw [hp, e2]
                exact h2 k a b hp (by omega)
              · have old := h1 k a b hkc
                by_cases hq : (k - 1) / 2 = (c - 1) / 2
                · rw [hq] at old ⊢
                  rw [e1]
                  exact o.trans _ _ _ old lt
                · rw [e3 _ hq hp]
                  exact old)
          (by
            intro k a b hk hp
            have up := h1 ((c - 1) / 2) hp (by omega) (by omega)
            rw [e3 (((c - 1) / 2 - 1) / 2) (by omega) (by omega)]
            by_cases hkc : k = c
            · rw [hkc, e2]
              exact up
            · rw [e3 k (by omega) hkc]
              have old := h1 k a b hkc
              rw [hk] at old
              exact o.trans _ _ _ old up)
        exact ⟨p.trans (swap_perm e (by omega) hc), s⟩
      · next hx =>
        refine ⟨.refl _, fun k a b => ?_⟩
        by_cases hkc : k = c
        · rw [hkc]
          simpa using hx
        · exact h1 k a b hkc

/-- After `binary_heap_push` the elements are the same and form a heap. -/
theorem push_correct (o : StrictWeak less) (e : Nat → α) (n : Nat) (hn : 0 < n) (h : IsHeap less e (n - 1)) :
    (toList (push less e n) n).Perm (toList e n) ∧ IsHeap less (push less e n) n :=
  siftUp_spec o n n e (n - 1) (by omega) (by omega) (fun k a b c => h k a (by omega))
    (fun k a b c d => by exfalso; omega)

theorem larger_spec (e : Nat → α) (count l child : Nat) :
    (larger less e count l child = child ∧ child < count ∧ less (e l) (e child) = true) ∨
      (larger less e count l child = l ∧ (child < count → less (e l) (e child) = false)) := by
  unfold larger
  split
  · next h => exact .inl ⟨rfl, h.1, h.2⟩
  · next h =>
    refine .inr ⟨rfl, fun hc => ?_⟩
    cases hl : less (e l) (e child) with
    | false => rfl
    | true => exact absurd ⟨hc, hl⟩ h

theorem largest_spec (o : StrictWeak less) (e : Nat → α) (count c : Nat) :
    (largest less e count c = c ∨ ((largest less e count c = 2 * c + 1 ∨ largest less e count c = 2 * c + 2) ∧
      largest less e count c < count ∧ less (e c) (e (largest less e count c)) = true)) ∧
    ∀ k, k = 2 * c + 1 ∨ k = 2 * c + 2 → k < count → less (e (largest less e count c)) (e k) = false := by
  unfold largest
  have s1 := larger_spec (less := less) e count c (2 * c + 1)
  have s2 := larger_spec (less := less) e count (larger less e count c (2 * c + 1)) (2 * c + 2)
  generalize larger less e count c (2 * c + 1) = l at s1 s2 ⊢
  generalize larger less e count l (2 * c + 2) = g at s2 ⊢
  rcases s1 with ⟨hl, a1, b1⟩ | ⟨hl, b1⟩ <;> rw [hl] at s2 <;> rcases s2 with ⟨hg, a2, b2⟩ | ⟨hg, b2⟩ <;> rw [hg]
  · refine ⟨.inr ⟨.inr rfl, a2, o.lt_trans b1 b2⟩, fun k hk _ => ?_⟩
    rcases hk with hk | hk <;> rw [hk]
    · exact o.asymm _ _ b2
    · exact o.irrefl _
  · refine ⟨.inr ⟨.inl rfl, a1, b1⟩, fun k hk hc => ?_⟩
    rcases hk with hk | hk <;> rw [hk]
    · exact o.irrefl _
    · exact b2 (hk ▸ hc)
  · refine ⟨.inr ⟨.inr rfl, a2, b2⟩, fun k hk hc => ?_⟩
    rcases hk with hk | hk <;> rw [hk]
    · exact o.trans _ _ _ (b1 (hk ▸ hc)) (o.asymm _ _ b2)
    · exact o.irrefl _
  · refine ⟨.inl rfl, fun k hk hc => ?_⟩
    rcases hk with hk | hk <;> rw [hk]
    · exact b1 (hk ▸ hc)
    · exact b2 (hk ▸ hc)

theorem siftDown_spec (o : StrictWeak less) (n count f : Nat) (e : Nat → α) (c : Nat) (hf : count ≤ c + f)
    (hn : count ≤ n)
    (h1 : ∀ k, 0 < k → k < count → (k - 1) / 2 ≠ c → less (e ((k - 1) / 2)) (e k) = false)
    (h2 : ∀ k, 0 < k → k < count → (k - 1) / 2 = c → 0 < c → less (e ((c - 1) / 2)) (e k) = false) :
    (toList (siftDown less count f e c) n).Perm (toList e n) ∧ IsHeap less (siftDown less count f e c) count ∧
      ∀ k, count ≤ k → siftDown less count f e c k = e k := by
  induction f generalizing e c with
  | zero => exact ⟨.refl _, fun k a b => h1 k a b (by omega), fun _ _ => rfl⟩
  | succ f ih =>
    unfold siftDown
    have ⟨hg, hmax⟩ := largest_spec o e count c
    generalize largest less e count c = g at *
    split
    · next hgc =>
      refine ⟨.refl _, fun k a b => ?_, fun _ _ => rfl⟩
      by_cases hp : (k - 1) / 2 = c
      · have := hmax k (by omega) b
        rw [hgc] at this
        rw [hp]
        exact this
      · exact h1 k a b hp
    · next hgc =>
      rcases hg with hg | ⟨hg1, hg2, hg3⟩
      · exact absurd hg hgc
      have e1 : swap e c g c = e g := swap_left e (by omega)
      have e2 : swap e c g g = e c := swap_right e _ _
      have e3 : ∀ k, k ≠ c → k ≠ g → swap e c g k = e k := fun k => swap_ne e
      have hpar : (g - 1) / 2 = c := by omega
      have ⟨p, s, t⟩ := ih (swap e c g) g (by omega)
        (by
          intro k a b hk
          by_cases hkg : k = g
          · rw [hkg, hpar, e1, e2]
            exact o.asymm _ _ hg3
          · by_cases hp : (k - 1) / 2 = c
            · rw [hp, e1, e3 k (by omega) hkg]
              exact hmax k (by omega) b
            · rw [e3 _ hp hk]
              by_cases hkc : k = c
              · rw [hkc, e1]
                exact h2 g (by omega) hg2 hpar (by omega)
              · rw [e3 k hkc hkg]
                exact h1 k a b hp)
        (by
          intro k a b hk _
          have old := h1 k a b (by omega)
          rw [hk] at old
          rw [hpar, e1, e3 k (by omega) (by omega)]
          exact old)
      exact ⟨p.trans (swap_perm e (by omega) (by omega)), s,
        fun k hk => (t k hk).trans (e3 k (by omega) (by omega))⟩

/-- After `binary_heap_pop` the elements are the same, the others form a heap, and the last is a largest element. -/
theorem pop_correct (o : StrictWeak less) (e : Nat → α) (n : Nat) (hn : 0 < n) (h : IsHeap less e n) :
    (toList (pop less e n) n).Perm (toList e n) ∧ IsHeap less (pop less e n) (n - 1) ∧
      ∀ k, k < n → less (pop less e n (n - 1)) (e k) = false := by
  have ⟨p, s, t⟩ := siftDown_spec o n (n - 1) n (swap e 0 (n - 1)) 0 (by omega) (by omega)
    (by
      intro k a b hk
      rw [swap_ne e hk (show (k - 1) / 2 ≠ n - 1 by omega), swap_ne e (show k ≠ 0 by omega) (show k ≠ n - 1 by omega)]
      exact h k a (by omega))
    (fun k _ _ _ h0 => absurd h0 (Nat.lt_irrefl 0))
  refine ⟨p.trans (swap_perm e hn (by omega)), s, fun k hk => ?_⟩
  have last : pop less e n (n - 1) = e 0 := (t (n - 1) (Nat.le_refl _)).trans (swap_right e _ _)
  rw [last]
  induction k using Nat.strongRecOn with
  | ind k ih =>
    by_cases h0 : k = 0
    · rw [h0]
      exact o.irrefl _
    · exact o.trans _ _ _ (h k (by omega) hk) (ih ((k - 1) / 2) (by omega) (by omega))

end Sorting
