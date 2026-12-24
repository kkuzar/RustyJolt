-- RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
-- SPDX-FileCopyrightText: 2021 Jorrit Rouwe
-- SPDX-FileCopyrightText: 2026 kuzar
-- SPDX-License-Identifier: MIT

import Arrays

/-!
A model of `find`, `try_emplace` and `erase` in `crates/rustyjolt-core/src/unordered_map.rs`, while the table does not
grow. `grow` and `rehash` are not in the model.
-/

namespace HashTable
open Arrays

/-- A control byte. `used` has the lowest 7 bits of the hash. -/
inductive Control where
  | empty
  | deleted
  | used (tag : Nat)
deriving DecidableEq

structure Table (K V : Type) where
  /-- The number of buckets is `16 * groups`. -/
  groups : Nat
  /-- The copy of the first 15 bytes is not here: an index goes round. -/
  control : Nat → Control
  data : Nat → Option (K × V)
  loadLeft : Nat

variable {K V : Type} [DecidableEq K] (hash : K → Nat)

def Table.buckets (s : Table K V) : Nat := 16 * s.groups

/-- An empty table, as after `reserve`. -/
def new (groups : Nat) : Table K V := ⟨groups, fun _ => .empty, fun _ => none, 14 * groups⟩

def tag (k : K) : Nat := hash k % 128

/-- The bucket number `t` in the search for a key. -/
def place (s : Table K V) (k : K) (t : Nat) : Nat := (hash k / 128 % s.buckets + t) % s.buckets

/-- The first of the 16 buckets of a group with a property. -/
def firstIn (place : Nat → Nat) (group : Nat) (p : Nat → Bool) : Option Nat :=
  ((List.range 16).map fun u => place (16 * group + u)).find? p

/-- The control byte fits and the bucket has the key. -/
def holds (s : Table K V) (k : K) (i : Nat) : Bool :=
  decide (s.control i = .used (tag hash k)) && decide ((s.data i).map (·.1) = some k)

/-- `probe`: the bucket of the key (`inl`), or the bucket where it can be inserted (`inr`). The first number is a limit
for the steps that is never reached. -/
def probe (s : Table K V) (k : K) : Nat → Nat → Option Nat → Nat ⊕ Nat
  | 0, _, _ => .inr 0
  | f + 1, group, firstDeleted =>
    match firstIn (place hash s k) group (holds hash s k) with
    | some i => .inl i
    | none =>
      match firstIn (place hash s k) group fun i => decide (s.control i = .empty) with
      | some i =>
        .inr ((firstDeleted.or (firstIn (place hash s k) group fun i => decide (s.control i = .deleted))).getD i)
      | none =>
        probe s k f (group + 1)
          (firstDeleted.or (firstIn (place hash s k) group fun i => decide (s.control i = .deleted)))

def find (s : Table K V) (k : K) : Option V :=
  match probe hash s k s.groups 0 none with
  | .inl i => (s.data i).map (·.2)
  | .inr _ => none

/-- `try_emplace` when `load_left` is not 0. -/
def tryEmplace (s : Table K V) (k : K) (v : V) : Table K V :=
  match probe hash s k s.groups 0 none with
  | .inl _ => s
  | .inr i => ⟨s.groups, upd s.control i (.used (tag hash k)), upd s.data i (some (k, v)),
      if s.control i = .empty then s.loadLeft - 1 else s.loadLeft⟩

/-- The number of buckets in a row that are not empty, at most 16. -/
def run (s : Table K V) (place : Nat → Nat) : Nat :=
  ((List.range 16).find? fun u => decide (s.control (place u) = .empty)).getD 16

/-- The bucket is not in 16 buckets in a row that are not empty. -/
def canBeEmpty (s : Table K V) (i : Nat) : Prop :=
  run s (fun u => (i + s.buckets - 1 - u) % s.buckets) + run s (fun u => (i + u) % s.buckets) < 16

instance (s : Table K V) (i : Nat) : Decidable (canBeEmpty s i) := Nat.decLt _ _

def erase (s : Table K V) (k : K) : Table K V :=
  match probe hash s k s.groups 0 none with
  | .inl i => ⟨s.groups, upd s.control i (if canBeEmpty s i then .empty else .deleted), upd s.data i none,
      if canBeEmpty s i then s.loadLeft + 1 else s.loadLeft⟩
  | .inr _ => s

/-! ### What is always true -/

/-- A search that starts for this key gets to bucket `i`: no group before its group has an empty bucket. -/
def Reach (control : Nat → Control) (place : Nat → Nat) (i : Nat) : Prop :=
  ∃ t, i = place t ∧ ∀ t', t' < 16 * (t / 16) → control (place t') ≠ .empty

structure Inv (s : Table K V) : Prop where
  groups : 0 < s.groups
  stored : ∀ i k v, i < s.buckets → s.data i = some (k, v) →
    s.control i = .used (tag hash k) ∧ Reach s.control (place hash s k) i
  unique : ∀ i j k v w, i < s.buckets → j < s.buckets → s.data i = some (k, v) → s.data j = some (k, w) → i = j
  load : (List.range s.buckets).countP (fun i => decide (s.control i = .empty)) = s.loadLeft + 2 * s.groups

/-- The table has the elements of the map `m`. -/
def Contents (s : Table K V) (m : K → Option V) : Prop :=
  ∀ k v, m k = some v ↔ ∃ i, i < s.buckets ∧ s.data i = some (k, v)

variable {hash}

theorem Inv.buckets_pos {s : Table K V} (h : Inv hash s) : 0 < s.buckets := by
  have := h.groups
  unfold Table.buckets
  omega

theorem place_lt {s : Table K V} (h : Inv hash s) (k : K) (t : Nat) : place hash s k t < s.buckets :=
  Nat.mod_lt _ h.buckets_pos

theorem firstIn_some {place : Nat → Nat} {group : Nat} {p : Nat → Bool} {i : Nat} (h : firstIn place group p = some i) :
    p i = true ∧ ∃ u, u < 16 ∧ i = place (16 * group + u) := by
  unfold firstIn at h
  have ⟨u, hu, e⟩ := List.mem_map.mp (List.mem_of_find?_eq_some h)
  exact ⟨List.find?_some h, u, List.mem_range.mp hu, e.symm⟩

theorem firstIn_none {place : Nat → Nat} {group : Nat} {p : Nat → Bool} (h : firstIn place group p = none) (t : Nat)
    (h1 : 16 * group ≤ t) (h2 : t < 16 * (group + 1)) : p (place t) = false := by
  unfold firstIn at h
  have := List.find?_eq_none.mp h (place t)
    (List.mem_map.mpr ⟨t - 16 * group, List.mem_range.mpr (by omega), congrArg place (by omega)⟩)
  simpa using this

theorem holds_iff (s : Table K V) (k : K) (i : Nat) :
    holds hash s k i = true ↔ s.control i = .used (tag hash k) ∧ ∃ v, s.data i = some (k, v) := by
  unfold holds
  rw [Bool.and_eq_true, decide_eq_true_iff, decide_eq_true_iff]
  constructor
  · intro ⟨h1, h2⟩
    cases hd : s.data i with
    | none =>
      rw [hd] at h2
      exact absurd (show none = some k from h2) (by simp)
    | some kv =>
      rw [hd] at h2
      have e : kv.1 = k := Option.some.inj h2
      exact ⟨h1, kv.2, congrArg some (Prod.ext e rfl)⟩
  · intro ⟨h1, v, h2⟩
    rw [h2]
    exact ⟨h1, rfl⟩

/-- What `probe` promises. -/
def Found (hash : K → Nat) (s : Table K V) (k : K) : Nat ⊕ Nat → Prop
  | .inl i => holds hash s k i = true ∧ ∃ t, i = place hash s k t
  | .inr i => (s.control i = .empty ∨ s.control i = .deleted) ∧ Reach s.control (place hash s k) i ∧
      ∃ groups, (∀ t, t < 16 * groups → holds hash s k (place hash s k t) = false) ∧
        ∃ t, t < 16 * groups ∧ s.control (place hash s k t) = .empty

theorem probe_found (s : Table K V) (k : K) (f group : Nat) (firstDeleted : Option Nat)
    (h1 : ∀ t, t < 16 * group → s.control (place hash s k t) ≠ .empty)
    (h2 : ∀ t, t < 16 * group → holds hash s k (place hash s k t) = false)
    (h3 : ∀ i, firstDeleted = some i → s.control i = .deleted ∧ Reach s.control (place hash s k) i)
    (h4 : ∃ t, t < 16 * (group + f) ∧ s.control (place hash s k t) = .empty) :
    Found hash s k (probe hash s k f group firstDeleted) := by
  induction f generalizing group firstDeleted with
  | zero =>
    obtain ⟨t, ht, he⟩ := h4
    exact absurd he (h1 t (by omega))
  | succ f ih =>
    have deleted : ∀ i, firstDeleted.or
        (firstIn (place hash s k) group fun i => decide (s.control i = .deleted)) = some i →
        s.control i = .deleted ∧ Reach s.control (place hash s k) i := by
      intro i hi
      cases firstDeleted with
      | some j => exact h3 i hi
      | none =>
        have hi : firstIn (place hash s k) group (fun i => decide (s.control i = .deleted)) = some i := by
          simpa using hi
        have ⟨hp, u, hu, e⟩ := firstIn_some hi
        exact ⟨of_decide_eq_true hp, 16 * group + u, e, fun t ht => h1 t (by omega)⟩
    unfold probe
    split
    · next i hm =>
      have ⟨hp, u, _, e⟩ := firstIn_some hm
      show holds hash s k i = true ∧ ∃ t, i = place hash s k t
      exact ⟨hp, _, e⟩
    · next hm =>
      have noKey : ∀ t, t < 16 * (group + 1) → holds hash s k (place hash s k t) = false := by
        intro t ht
        by_cases h : t < 16 * group
        · exact h2 t h
        · exact firstIn_none hm t (by omega) ht
      split
      · next i he =>
        have ⟨hp, u, hu, e⟩ := firstIn_some he
        have hp : s.control i = .empty := of_decide_eq_true hp
        have stop : ∃ groups, (∀ t, t < 16 * groups → holds hash s k (place hash s k t) = false) ∧
            ∃ t, t < 16 * groups ∧ s.control (place hash s k t) = .empty :=
          ⟨group + 1, noKey, 16 * group + u, by omega, e ▸ hp⟩
        cases hd : firstDeleted.or (firstIn (place hash s k) group fun i => decide (s.control i = .deleted)) with
        | some j =>
          have ⟨a, b⟩ := deleted j hd
          show (s.control j = .empty ∨ s.control j = .deleted) ∧ Reach s.control (place hash s k) j ∧ _
          exact ⟨.inr a, b, stop⟩
        | none =>
          show (s.control i = .empty ∨ s.control i = .deleted) ∧ Reach s.control (place hash s k) i ∧ _
          exact ⟨.inl hp, ⟨16 * group + u, e, fun t ht => h1 t (by omega)⟩, stop⟩
      · next he =>
        refine ih (group + 1) _ ?_ noKey deleted ?_
        · intro t ht
          by_cases h : t < 16 * group
          · exact h1 t h
          · exact of_decide_eq_false (firstIn_none he t (by omega) ht)
        · obtain ⟨t, ht, he⟩ := h4
          exact ⟨t, by omega, he⟩

/-- There is always an empty bucket, so the search ends. -/
theorem exists_empty {s : Table K V} (h : Inv hash s) (k : K) :
    ∃ t, t < 16 * (0 + s.groups) ∧ s.control (place hash s k t) = .empty := by
  have hpos := h.groups
  have hload := h.load
  have ⟨b, hb, he⟩ := List.countP_pos_iff.mp
    (show 0 < (List.range s.buckets).countP (fun i => decide (s.control i = .empty)) by omega)
  have hb := List.mem_range.mp hb
  have he : s.control b = .empty := of_decide_eq_true he
  have ha : hash k / 128 % s.buckets < s.buckets := Nat.mod_lt _ h.buckets_pos
  have hN : 16 * (0 + s.groups) = s.buckets := by unfold Table.buckets; omega
  rw [hN]
  unfold place
  generalize hash k / 128 % s.buckets = a at *
  by_cases hab : a ≤ b
  · refine ⟨b - a, by omega, ?_⟩
    rw [show a + (b - a) = b by omega, Nat.mod_eq_of_lt hb]
    exact he
  · refine ⟨b + s.buckets - a, by omega, ?_⟩
    rw [show a + (b + s.buckets - a) = b + s.buckets by omega, Nat.add_mod_right, Nat.mod_eq_of_lt hb]
    exact he

theorem lookup {s : Table K V} (h : Inv hash s) (k : K) : Found hash s k (probe hash s k s.groups 0 none) :=
  probe_found s k s.groups 0 none (fun t ht => absurd ht (by omega)) (fun t ht => absurd ht (by omega))
    (fun i hi => absurd hi (by simp)) (exists_empty h k)

/-- When the search finds a place to insert, no bucket has the key. -/
theorem absent {s : Table K V} (h : Inv hash s) {k : K} {i : Nat} (r : Found hash s k (.inr i)) (j : Nat) (v : V)
    (hj : j < s.buckets) (hd : s.data j = some (k, v)) : False := by
  obtain ⟨_, _, groups, hn, t, ht, he⟩ := r
  obtain ⟨hc, t0, e0, hr⟩ := h.stored j k v hj hd
  by_cases h0 : t0 < 16 * groups
  · have := hn t0 h0
    rw [← e0, (holds_iff s k j).mpr ⟨hc, v, hd⟩] at this
    exact absurd this (by simp)
  · exact hr t (by omega) he

theorem find_correct {s : Table K V} {m : K → Option V} (h : Inv hash s) (c : Contents s m) (k : K) :
    find hash s k = m k := by
  have r := lookup h k
  unfold find
  cases hp : probe hash s k s.groups 0 none with
  | inl i =>
    rw [hp] at r
    obtain ⟨hh, t, ht⟩ := r
    obtain ⟨_, v, hv⟩ := (holds_iff s k i).mp hh
    show (s.data i).map (·.2) = m k
    rw [hv]
    exact ((c k v).mpr ⟨i, ht ▸ place_lt h k t, hv⟩).symm
  | inr i =>
    rw [hp] at r
    show none = m k
    cases hm : m k with
    | none => rfl
    | some v =>
      obtain ⟨j, hj, hd⟩ := (c k v).mp hm
      exact (absent h r j v hj hd).elim

theorem new_correct (groups : Nat) (hg : 0 < groups) :
    Inv hash (new groups : Table K V) ∧ Contents (new groups : Table K V) fun _ => none := by
  refine ⟨⟨hg, fun i k v _ hd => ?_, fun i j k v w _ _ hd => ?_, ?_⟩, fun k v => ⟨fun h => ?_, fun ⟨i, _, hd⟩ => ?_⟩⟩
  · exact absurd (show none = some (k, v) from hd) (by simp)
  · exact absurd (show none = some (k, v) from hd) (by simp)
  · show (List.range (16 * groups)).countP (fun _ => true) = 14 * groups + 2 * groups
    rw [List.countP_eq_length.mpr (fun _ _ => rfl), List.length_range]
    omega
  · exact absurd h (by simp)
  · exact absurd (show none = some (k, v) from hd) (by simp)

theorem Reach.more {c c' : Nat → Control} {place : Nat → Nat} {i : Nat} (h : Reach c place i)
    (hc : ∀ j, c j ≠ .empty → c' j ≠ .empty) : Reach c' place i := by
  obtain ⟨t, e, ht⟩ := h
  exact ⟨t, e, fun t' h' => hc _ (ht t' h')⟩

/-- `try_emplace` adds the element when the key is new, and else changes nothing. -/
theorem tryEmplace_correct {s : Table K V} {m : K → Option V} (h : Inv hash s) (c : Contents s m)
    (hl : 0 < s.loadLeft) (k : K) (v : V) :
    Inv hash (tryEmplace hash s k v) ∧
      Contents (tryEmplace hash s k v) (if (m k).isSome then m else upd m k (some v)) := by
  have r := lookup h k
  unfold tryEmplace
  cases hp : probe hash s k s.groups 0 none with
  | inl i =>
    rw [hp] at r
    obtain ⟨hh, t, ht⟩ := r
    obtain ⟨_, w, hv⟩ := (holds_iff s k i).mp hh
    have hm : m k = some w := (c k w).mpr ⟨i, ht ▸ place_lt h k t, hv⟩
    have e : (if (m k).isSome = true then m else upd m k (some v)) = m := by simp [hm]
    rw [e]
    exact ⟨h, c⟩
  | inr i =>
    rw [hp] at r
    have gone := absent h r
    obtain ⟨hc, reach, _⟩ := r
    have hi : i < s.buckets := by
      obtain ⟨t, e, _⟩ := reach
      exact e ▸ place_lt h k t
    have hm : m k = none := by
      cases hm : m k with
      | none => rfl
      | some w =>
        obtain ⟨j, hj, hd⟩ := (c k w).mp hm
        exact (gone j w hj hd).elim
    have hdi : ∀ k' w, s.data i ≠ some (k', w) := by
      intro k' w hd
      have := (h.stored i k' w hi hd).1
      rw [this] at hc
      rcases hc with hc | hc <;> cases hc
    have e : (if (m k).isSome = true then m else upd m k (some v)) = upd m k (some v) := by simp [hm]
    rw [e]
    have more : ∀ j, s.control j ≠ .empty → upd s.control i (.used (tag hash k)) j ≠ .empty := by
      intro j hj
      by_cases e : j = i
      · rw [e, upd_self]
        intro h
        cases h
      · rw [upd_ne e]
        exact hj
    refine ⟨⟨h.groups, fun j k' w hj hd => ?_, fun j1 j2 k' v1 v2 hj1 hj2 hd1 hd2 => ?_, ?_⟩, fun k' w => ?_⟩
    · replace hd : upd s.data i (some (k, v)) j = some (k', w) := hd
      show upd s.control i (.used (tag hash k)) j = .used (tag hash k') ∧
        Reach (upd s.control i (.used (tag hash k))) (place hash s k') j
      by_cases e : j = i
      · rw [e, upd_self] at hd
        cases hd
        rw [e, upd_self]
        exact ⟨rfl, reach.more more⟩
      · rw [upd_ne e] at hd ⊢
        have ⟨a, b⟩ := h.stored j k' w hj hd
        exact ⟨a, b.more more⟩
    · replace hd1 : upd s.data i (some (k, v)) j1 = some (k', v1) := hd1
      replace hd2 : upd s.data i (some (k, v)) j2 = some (k', v2) := hd2
      by_cases e1 : j1 = i
      · by_cases e2 : j2 = i
        · rw [e1, e2]
        · rw [e1, upd_self] at hd1
          rw [upd_ne e2] at hd2
          cases hd1
          exact (gone j2 v2 hj2 hd2).elim
      · rw [upd_ne e1] at hd1
        by_cases e2 : j2 = i
        · rw [e2, upd_self] at hd2
          cases hd2
          exact (gone j1 v1 hj1 hd1).elim
        · rw [upd_ne e2] at hd2
          exact h.unique j1 j2 k' v1 v2 hj1 hj2 hd1 hd2
    · show (List.range s.buckets).countP (fun j => decide (upd s.control i (.used (tag hash k)) j = .empty)) =
        (if s.control i = .empty then s.loadLeft - 1 else s.loadLeft) + 2 * s.groups
      have cnt : (List.range s.buckets).countP (fun j => decide (upd s.control i (.used (tag hash k)) j = .empty)) +
            (decide (s.control i = .empty)).toNat =
          (List.range s.buckets).countP (fun j => decide (s.control j = .empty)) +
            (decide (Control.used (tag hash k) = .empty)).toNat :=
        countP_upd s.control (fun x => decide (x = .empty)) s.buckets i _ hi
      have hload := h.load
      have e0 : (decide (Control.used (tag hash k) = .empty)).toNat = 0 := by simp
      by_cases he : s.control i = .empty
      · have e1 : (decide (s.control i = .empty)).toNat = 1 := by rw [he]; rfl
        rw [ite_eq_left he]
        omega
      · have e1 : (decide (s.control i = .empty)).toNat = 0 := by rw [decide_eq_false he]; rfl
        rw [ite_eq_right he]
        omega
    · show upd m k (some v) k' = some w ↔ ∃ j, j < s.buckets ∧ upd s.data i (some (k, v)) j = some (k', w)
      by_cases hk : k' = k
      · rw [hk, upd_self]
        constructor
        · intro e
          exact ⟨i, hi, by rw [upd_self, Option.some.inj e]⟩
        · intro ⟨j, hj, hd⟩
          by_cases e : j = i
          · rw [e, upd_self] at hd
            cases hd
            rfl
          · rw [upd_ne e] at hd
            exact (gone j w hj hd).elim
      · rw [upd_ne hk, c k' w]
        constructor
        · intro ⟨j, hj, hd⟩
          have e : j ≠ i := fun e => hdi k' w (e ▸ hd)
          exact ⟨j, hj, (upd_ne e).trans hd⟩
        · intro ⟨j, hj, hd⟩
          by_cases e : j = i
          · rw [e, upd_self] at hd
            cases hd
            exact absurd rfl hk
          · rw [upd_ne e] at hd
            exact ⟨j, hj, hd⟩

theorem le_run (s : Table K V) (place : Nat → Nat) (n : Nat) (hn : n ≤ 16)
    (h : ∀ u, u < n → s.control (place u) ≠ .empty) : n ≤ run s place := by
  unfold run
  cases hf : (List.range 16).find? fun u => decide (s.control (place u) = .empty) with
  | none => exact hn
  | some u =>
    show n ≤ u
    by_cases hu : u < n
    · have he := List.find?_some (p := fun u => decide (s.control (place u) = .empty)) hf
      exact absurd (of_decide_eq_true he) (h u hu)
    · omega

/-- Goes `w + 1` places back in a ring of `n`. -/
theorem back_mod (x w n : Nat) (hw : w < x) (hn : w < n) : (x % n + n - 1 - w) % n = (x - 1 - w) % n := by
  have hq := Nat.div_add_mod x n
  have hr : x % n < n := Nat.mod_lt _ (by omega)
  generalize x % n = r at *
  generalize x / n = q at *
  by_cases h : w < r
  · rw [show r + n - 1 - w = (r - 1 - w) + n by omega, show x - 1 - w = n * q + (r - 1 - w) by omega,
      Nat.add_mod_right, Nat.mul_add_mod]
  · cases q with
    | zero =>
      rw [Nat.mul_zero] at hq
      omega
    | succ q =>
      rw [Nat.mul_succ] at hq
      rw [show x - 1 - w = n * q + (r + n - 1 - w) by omega, Nat.mul_add_mod]

/-- A bucket that can be empty is not in a full group of a search. -/
theorem not_in_full_group {s : Table K V} (h : Inv hash s) (k : K) (t : Nat) (hf : canBeEmpty s (place hash s k t))
    (full : ∀ w, w < 16 → s.control (place hash s k (16 * (t / 16) + w)) ≠ .empty) : False := by
  have hN : 16 ≤ s.buckets := by
    have := h.groups
    unfold Table.buckets
    omega
  have h1 := le_run s (fun u => (place hash s k t + s.buckets - 1 - u) % s.buckets) (t % 16) (by omega) (by
    intro w hw
    have := full (t % 16 - 1 - w) (by omega)
    show s.control ((place hash s k t + s.buckets - 1 - w) % s.buckets) ≠ .empty
    unfold place at this ⊢
    generalize hash k / 128 % s.buckets = a at *
    rw [back_mod (a + t) w s.buckets (by omega) (by omega)]
    rw [show 16 * (t / 16) + (t % 16 - 1 - w) = t - 1 - w by omega] at this
    rw [show a + t - 1 - w = a + (t - 1 - w) by omega]
    exact this)
  have h2 := le_run s (fun u => (place hash s k t + u) % s.buckets) (16 - t % 16) (by omega) (by
    intro w hw
    have := full (t % 16 + w) (by omega)
    show s.control ((place hash s k t + w) % s.buckets) ≠ .empty
    unfold place at this ⊢
    rw [Nat.mod_add_mod, Nat.add_assoc]
    rw [show 16 * (t / 16) + (t % 16 + w) = t + w by omega] at this
    exact this)
  unfold canBeEmpty at hf
  omega

/-- `erase` removes only this key. -/
theorem erase_correct {s : Table K V} {m : K → Option V} (h : Inv hash s) (c : Contents s m) (k : K) :
    Inv hash (erase hash s k) ∧ Contents (erase hash s k) (upd m k none) := by
  have r := lookup h k
  unfold erase
  cases hp : probe hash s k s.groups 0 none with
  | inr i =>
    rw [hp] at r
    refine ⟨h, fun k' w => ?_⟩
    by_cases hk : k' = k
    · rw [hk, upd_self]
      exact ⟨fun e => absurd e (by simp), fun ⟨j, hj, hd⟩ => (absent h r j w hj hd).elim⟩
    · rw [upd_ne hk]
      exact c k' w
  | inl i =>
    rw [hp] at r
    obtain ⟨hh, t, ht⟩ := r
    have hi : i < s.buckets := ht ▸ place_lt h k t
    obtain ⟨hc, v, hv⟩ := (holds_iff s k i).mp hh
    refine ⟨⟨h.groups, fun j k' w hj hd => ?_, fun j1 j2 k' v1 v2 hj1 hj2 hd1 hd2 => ?_, ?_⟩, fun k' w => ?_⟩
    · replace hd : upd s.data i none j = some (k', w) := hd
      show upd s.control i (if canBeEmpty s i then .empty else .deleted) j = .used (tag hash k') ∧
        Reach (upd s.control i (if canBeEmpty s i then .empty else .deleted)) (place hash s k') j
      by_cases e : j = i
      · rw [e, upd_self] at hd
        cases hd
      · rw [upd_ne e] at hd
        have ⟨a, t0, e0, hr⟩ := h.stored j k' w hj hd
        refine ⟨(upd_ne e).trans a, t0, e0, fun t' ht' => ?_⟩
        by_cases hx : place hash s k' t' = i
        · rw [hx, upd_self]
          by_cases hf : canBeEmpty s i
          · rw [← hx] at hf
            exact (not_in_full_group h k' t' hf fun w hw => hr _ (by omega)).elim
          · rw [ite_eq_right hf]
            intro e
            cases e
        · rw [upd_ne hx]
          exact hr t' ht'
    · replace hd1 : upd s.data i none j1 = some (k', v1) := hd1
      replace hd2 : upd s.data i none j2 = some (k', v2) := hd2
      by_cases e1 : j1 = i
      · rw [e1, upd_self] at hd1
        cases hd1
      · by_cases e2 : j2 = i
        · rw [e2, upd_self] at hd2
          cases hd2
        · rw [upd_ne e1] at hd1
          rw [upd_ne e2] at hd2
          exact h.unique j1 j2 k' v1 v2 hj1 hj2 hd1 hd2
    · show (List.range s.buckets).countP
          (fun j => decide (upd s.control i (if canBeEmpty s i then .empty else .deleted) j = .empty)) =
        (if canBeEmpty s i then s.loadLeft + 1 else s.loadLeft) + 2 * s.groups
      have cnt := fun x : Control => (show
          (List.range s.buckets).countP (fun j => decide (upd s.control i x j = .empty)) +
              (decide (s.control i = .empty)).toNat =
            (List.range s.buckets).countP (fun j => decide (s.control j = .empty)) + (decide (x = .empty)).toNat
        from countP_upd s.control (fun x => decide (x = .empty)) s.buckets i x hi)
      have hload := h.load
      have e0 : (decide (s.control i = .empty)).toNat = 0 := by rw [hc]; simp
      by_cases hf : canBeEmpty s i
      · have cnt := cnt .empty
        have e1 : (decide (Control.empty = .empty)).toNat = 1 := rfl
        rw [ite_eq_left hf, ite_eq_left hf]
        omega
      · have cnt := cnt .deleted
        have e1 : (decide (Control.deleted = .empty)).toNat = 0 := rfl
        rw [ite_eq_right hf, ite_eq_right hf]
        omega
    · show upd m k none k' = some w ↔ ∃ j, j < s.buckets ∧ upd s.data i none j = some (k', w)
      by_cases hk : k' = k
      · rw [hk, upd_self]
        constructor
        · intro e
          cases e
        · intro ⟨j, hj, hd⟩
          by_cases e : j = i
          · rw [e, upd_self] at hd
            cases hd
          · rw [upd_ne e] at hd
            exact absurd (h.unique j i k w v hj hi hd hv) e
      · rw [upd_ne hk, c k' w]
        constructor
        · intro ⟨j, hj, hd⟩
          have e : j ≠ i := by
            intro e
            rw [e, hv] at hd
            cases hd
            exact hk rfl
          exact ⟨j, hj, (upd_ne e).trans hd⟩
        · intro ⟨j, hj, hd⟩
          by_cases e : j = i
          · rw [e, upd_self] at hd
            cases hd
          · rw [upd_ne e] at hd
            exact ⟨j, hj, hd⟩

end HashTable
