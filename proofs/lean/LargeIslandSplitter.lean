-- RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
-- SPDX-FileCopyrightText: 2021 Jorrit Rouwe
-- SPDX-FileCopyrightText: 2026 kuzar
-- SPDX-License-Identifier: MIT

/-!
A model of `crates/rustyjolt-physics/src/large_island_splitter.rs` for one thread, and what is proved about it.
The model has the names of the Rust code. A `u32` is a natural number here, and `indices` holds the items themselves.
-/

namespace LargeIslandSplitter

/-- `NON_PARALLEL_SPLIT` -/
def last : Nat := 31
/-- `SPLIT_COMBINE_THRESHOLD` -/
def combineThreshold : Nat := 32

/-- A contact or a constraint. A body is its index in the list of active bodies, or `none` if it is not dynamic. -/
structure Item where
  index : Nat
  body1 : Option Nat
  body2 : Option Nat
  /-- The item uses `assign_to_non_parallel_split`. -/
  nonParallel : Bool := false
deriving DecidableEq, Repr

def Item.bodies (item : Item) : List Nat := item.body1.toList ++ item.body2.toList

/-- An item with the split that `SplitMasks` gave it. -/
structure Entry where
  item : Item
  split : Nat
  isConstraint : Bool

def upd [DecidableEq α] (f : α → β) (a : α) (b : β) : α → β := fun x => if x = a then b else f x

/-! ### `SplitMasks` -/

/-- `(!used).trailing_zeros().min(NON_PARALLEL_SPLIT)` -/
def firstFree (used : Nat) : Nat := ((List.range last).find? fun s => !used.testBit s).getD last

def used (masks : Nat → Nat) (item : Item) : Nat := item.bodies.foldl (fun u b => u ||| masks b) 0

def chooseSplit (masks : Nat → Nat) (item : Item) : Nat :=
  if item.nonParallel then last else firstFree (used masks item)

def mark (masks : Nat → Nat) (item : Item) (split : Nat) : Nat → Nat :=
  fun b => if b ∈ item.bodies then masks b ||| 2 ^ split else masks b

def assignAll : (Nat → Nat) → List (Item × Bool) → List Entry
  | _, [] => []
  | masks, (item, isConstraint) :: rest =>
    let split := chooseSplit masks item
    ⟨item, split, isConstraint⟩ :: assignAll (mark masks item split) rest

/-- First all contacts get a split, then all constraints. -/
def assign (contacts constraints : List Item) : List Entry :=
  assignAll (fun _ => 0) (contacts.map (·, false) ++ constraints.map (·, true))

/-! ### `LargeIslandSplitter::split_island` -/

/-- The fields of all `Split`s. The key of `start` is the split and `isConstraint`. -/
structure Layout where
  remap : Nat → Nat
  /-- `Split::contacts` and `Split::constraints` -/
  start : Nat × Bool → Nat
  /-- `Split::end` -/
  stop : Nat → Nat
  firstBatch : Nat → Nat
  /-- What the small splits add to `counts[NON_PARALLEL_SPLIT]`. -/
  merged : Bool → Nat
  numSplits : Nat
  begin : Nat
  batch : Nat

/-- `counts[split][kind]` -/
def count (es : List Entry) (split : Nat) (kind : Bool) : Nat :=
  es.countP fun e => e.split == split && e.isConstraint == kind

/-- The second half of the loop: gives the places after `begin` to split `r`. -/
def Layout.place (l : Layout) (batchSize r numContacts numConstraints : Nat) : Layout :=
  let mid := l.begin + numContacts
  let stop := mid + numConstraints
  { l with
    start := upd (upd l.start (r, false) l.begin) (r, true) mid
    stop := upd l.stop r stop
    firstBatch := upd l.firstBatch r l.batch
    begin := stop
    batch := l.batch + (numContacts + numConstraints + batchSize - 1) / batchSize }

/-- The loop for a split before `NON_PARALLEL_SPLIT`. -/
def Layout.step (l : Layout) (batchSize s numContacts numConstraints : Nat) : Layout :=
  if numContacts + numConstraints < combineThreshold then
    { l with merged := fun kind => l.merged kind + if kind then numConstraints else numContacts }
  else
    { l.place batchSize l.numSplits numContacts numConstraints with
      remap := upd l.remap s l.numSplits
      numSplits := l.numSplits + 1 }

/-- The loop for the first `n` splits. -/
def layoutUpTo (es : List Entry) (batchSize firstItem firstBatch : Nat) : Nat → Layout
  | 0 => ⟨fun _ => last, fun _ => 0, fun _ => 0, fun _ => 0, fun _ => 0, 0, firstItem, firstBatch⟩
  | s + 1 => (layoutUpTo es batchSize firstItem firstBatch s).step batchSize s (count es s false) (count es s true)

def layout (es : List Entry) (batchSize firstItem firstBatch : Nat) : Layout :=
  let l := layoutUpTo es batchSize firstItem firstBatch last
  l.place batchSize last (l.merged false + count es last false) (l.merged true + count es last true)

def key (remap : Nat → Nat) (e : Entry) : Nat × Bool := (remap e.split, e.isConstraint)

/-- The last loop: writes each item to the next place of its split. A place that is not written is `none`. -/
def write (remap : Nat → Nat) : List Entry → (Nat × Bool → Nat) → (Nat → Option Item) → Nat → Option Item
  | [], _, indices => indices
  | e :: es, next, indices =>
    let k := key remap e
    write remap es (upd next k (next k + 1)) (upd indices (next k) (some e.item))

/-! ### `fetch_next_batch` -/

structure Batch where
  split : Nat
  batch : Nat
  constraints : List (Option Item)
  contacts : List (Option Item)

def Batch.items (b : Batch) : List (Option Item) := b.constraints ++ b.contacts

/-- `&indices[a..b]` -/
def slice (indices : Nat → Option Item) (a b : Nat) : List (Option Item) := (List.range' a (b - a)).map indices

/-- The items `begin..stop` of a split: first the constraints, then the contacts. -/
def batchAt (l : Layout) (indices : Nat → Option Item) (batchSize r begin stop : Nat) : Batch :=
  let numConstraints := l.stop r - l.start (r, true)
  let constraint := fun item => l.start (r, true) + min item numConstraints
  let contact := fun item => l.start (r, false) + (item - numConstraints)
  ⟨r, l.firstBatch r + begin / batchSize, slice indices (constraint begin) (constraint stop),
    slice indices (contact begin) (contact stop)⟩

/-- All batches of a split: the next item starts at 0 and `batchSize` is added for each batch. -/
def splitBatches (l : Layout) (indices : Nat → Option Item) (batchSize r : Nat) : List Batch :=
  let n := l.stop r - l.start (r, false)
  if r = last then
    if n = 0 then [] else [batchAt l indices batchSize r 0 n]
  else
    (List.range ((n + batchSize - 1) / batchSize)).map fun k =>
      batchAt l indices batchSize r (k * batchSize) (min n (k * batchSize + batchSize))

/-- The splits in the order in which `mark_batch_processed` starts them. -/
def Layout.splits (l : Layout) : List Nat := List.range l.numSplits ++ [last]

/-- All batches of one iteration. -/
def iteration (contacts constraints : List Item) (batchSize firstItem firstBatch : Nat) : List Batch :=
  let es := assign contacts constraints
  let l := layout es batchSize firstItem firstBatch
  let indices := write l.remap es l.start fun _ => none
  l.splits.flatMap (splitBatches l indices batchSize)

/-! ### Lists -/

theorem filter_or_perm (p q : α → Bool) (l : List α) (h : ∀ x ∈ l, ¬(p x = true ∧ q x = true)) :
    (l.filter p ++ l.filter q).Perm (l.filter fun x => p x || q x) := by
  induction l with
  | nil => simp
  | cons a l ih =>
    have ih := ih fun x hx => h x (List.mem_cons_of_mem _ hx)
    have ha := h a List.mem_cons_self
    cases hp : p a <;> cases hq : q a <;> simp_all
    exact List.perm_middle.trans (ih.cons a)

theorem countP_or (p q : α → Bool) (l : List α) (h : ∀ x ∈ l, ¬(p x = true ∧ q x = true)) :
    l.countP p + l.countP q = l.countP fun x => p x || q x := by
  have := (filter_or_perm p q l h).length_eq
  simpa [List.countP_eq_length_filter] using this

theorem parts_perm (f : α → Nat) (ks : List Nat) (hk : ks.Nodup) (l : List α) :
    (ks.flatMap fun k => l.filter fun x => f x == k).Perm (l.filter fun x => ks.contains (f x)) := by
  induction ks with
  | nil => simp
  | cons k ks ih =>
    have ⟨hn, hk⟩ := List.nodup_cons.mp hk
    rw [List.flatMap_cons]
    refine ((ih hk).append_left _).trans ((filter_or_perm _ _ l ?_).trans (.of_eq ?_))
    · intro x _ ⟨h1, h2⟩
      have h1 : f x = k := by simpa using h1
      exact hn (h1 ▸ by simpa using h2)
    · exact List.filter_congr fun x _ => by rw [Bool.eq_iff_iff]; simp

theorem flatMap_append_perm (f g : α → List β) (l : List α) :
    (l.flatMap fun x => f x ++ g x).Perm (l.flatMap f ++ l.flatMap g) := by
  induction l with
  | nil => simp
  | cons a l ih =>
    simp only [List.flatMap_cons, List.append_assoc]
    refine List.Perm.append_left _ ((ih.append_left _).trans ?_)
    rw [← List.append_assoc, ← List.append_assoc]
    exact List.perm_append_comm.append_right _

theorem flatMap_perm_congr (f g : α → List β) (l : List α) (h : ∀ x ∈ l, (f x).Perm (g x)) :
    (l.flatMap f).Perm (l.flatMap g) := by
  induction l with
  | nil => simp
  | cons a l ih =>
    simp only [List.flatMap_cons]
    exact (h a List.mem_cons_self).append (ih fun x hx => h x (List.mem_cons_of_mem _ hx))

/-! ### No common body -/

/-- The two items have no common dynamic body. -/
def Apart (a b : Item) : Prop := ∀ body, body ∈ a.bodies → body ∉ b.bodies

/-- The same for two places of a batch. `contacts_once` and `constraints_once` say that no place is `none`. -/
def ApartPlaces (a b : Option Item) : Prop := ∀ x y, a = some x → b = some y → Apart x y

theorem firstFree_le (u : Nat) : firstFree u ≤ last := by
  unfold firstFree
  cases h : (List.range last).find? fun s => !u.testBit s with
  | none => simp
  | some s =>
    have := List.mem_range.mp (List.mem_of_find?_eq_some h)
    simpa using Nat.le_of_lt this

theorem firstFree_free (u : Nat) (h : firstFree u ≠ last) : u.testBit (firstFree u) = false := by
  unfold firstFree at h ⊢
  cases hf : (List.range last).find? fun s => !u.testBit s with
  | none => simp [hf] at h
  | some s => simpa using List.find?_some hf

theorem foldl_or_testBit (masks : Nat → Nat) (s : Nat) (bodies : List Nat) (u : Nat)
    (h : (bodies.foldl (fun u b => u ||| masks b) u).testBit s = false) :
    u.testBit s = false ∧ ∀ b ∈ bodies, (masks b).testBit s = false := by
  induction bodies generalizing u with
  | nil => simpa using h
  | cons a bodies ih =>
    have ⟨h1, h2⟩ := ih _ h
    rw [Nat.testBit_or, Bool.or_eq_false_iff] at h1
    exact ⟨h1.1, fun b hb => (List.mem_cons.mp hb).elim (fun e => e ▸ h1.2) (h2 b)⟩

theorem split_le (xs : List (Item × Bool)) (masks : Nat → Nat) : ∀ e ∈ assignAll masks xs, e.split ≤ last := by
  induction xs generalizing masks with
  | nil => simp [assignAll]
  | cons x xs ih =>
    intro e he
    rcases List.mem_cons.mp he with rfl | he
    · show chooseSplit masks x.1 ≤ last
      unfold chooseSplit
      split
      · exact Nat.le_refl _
      · exact firstFree_le _
    · exact ih _ e he

/-- An item never gets a parallel split that one of its bodies already has. -/
theorem split_is_free (xs : List (Item × Bool)) (masks : Nat → Nat) :
    ∀ e ∈ assignAll masks xs, e.split ≠ last → ∀ b ∈ e.item.bodies, (masks b).testBit e.split = false := by
  induction xs generalizing masks with
  | nil => simp [assignAll]
  | cons x xs ih =>
    intro e he hs b hb
    rcases List.mem_cons.mp he with rfl | he
    · replace hs : chooseSplit masks x.1 ≠ last := hs
      show (masks b).testBit (chooseSplit masks x.1) = false
      unfold chooseSplit at hs ⊢
      split at hs
      · exact absurd rfl hs
      · next h =>
        rw [ite_eq_right h]
        exact (foldl_or_testBit masks _ _ 0 (firstFree_free _ hs)).2 b hb
    · have := ih _ e he hs b hb
      unfold mark at this
      split at this
      · simp_all [Nat.testBit_or]
      · exact this

theorem assignAll_apart (xs : List (Item × Bool)) (masks : Nat → Nat) :
    (assignAll masks xs).Pairwise fun a b => a.split = b.split → a.split ≠ last → Apart a.item b.item := by
  induction xs generalizing masks with
  | nil => simp [assignAll]
  | cons x xs ih =>
    refine List.pairwise_cons.mpr ⟨fun e he heq hs b hb hb' => ?_, ih _⟩
    replace heq : chooseSplit masks x.1 = e.split := heq
    replace hb : b ∈ x.1.bodies := hb
    have := split_is_free xs _ e he (heq ▸ hs) b hb'
    simp [mark, hb, heq, Nat.testBit_or, Nat.testBit_two_pow_self] at this

theorem assignAll_items (xs : List (Item × Bool)) (masks : Nat → Nat) :
    (assignAll masks xs).map (fun e => (e.item, e.isConstraint)) = xs := by
  induction xs generalizing masks with
  | nil => rfl
  | cons x xs ih => simp [assignAll, ih]

/-! ### The places of the splits -/

/-- What the loop over the splits keeps true, after `n` splits. -/
structure Inv (es : List Entry) (n : Nat) (l : Layout) : Prop where
  num_le : l.numSplits ≤ n
  remap_new : ∀ s, n ≤ s → l.remap s = last
  remap_old : ∀ s, l.remap s < l.numSplits ∨ l.remap s = last
  inj : ∀ s t, l.remap s = l.remap t → l.remap s ≠ last → s = t
  mid : ∀ r, r < l.numSplits → l.start (r, true) = l.start (r, false) + es.countP (key l.remap · == (r, false))
  stop : ∀ r, r < l.numSplits → l.stop r = l.start (r, true) + es.countP (key l.remap · == (r, true))
  top : ∀ r, r < l.numSplits → l.stop r ≤ l.begin
  order : ∀ r t, r < t → t < l.numSplits → l.stop r ≤ l.start (t, false)
  merged : ∀ kind, l.merged kind =
    es.countP fun e => decide (e.split < n) && l.remap e.split == last && e.isConstraint == kind

theorem inv_step {es : List Entry} {n : Nat} {l : Layout} (h : Inv es n l) (hn : n < last) (batchSize : Nat) :
    Inv es (n + 1) (l.step batchSize n (count es n false) (count es n true)) := by
  have hnum := h.num_le
  have hremap := h.remap_new n (Nat.le_refl n)
  unfold Layout.step
  split
  · refine { h with num_le := by simp; omega, remap_new := fun s hs => h.remap_new s (by omega), merged := ?_ }
    intro kind
    have hc : (if kind then count es n true else count es n false) = count es n kind := by cases kind <;> rfl
    show l.merged kind + (if kind then count es n true else count es n false) = _
    rw [hc, h.merged kind, count, countP_or]
    · refine List.countP_congr fun e _ => ?_
      by_cases he : e.split = n
      · simp [he, hremap]
      · have : e.split < n + 1 ↔ e.split < n := by omega
        simp [he, this]
    · intro e _ ⟨h1, h2⟩
      simp at h1 h2
      omega
  · -- Split `n` gets the number `l.numSplits`
    have hold : ∀ s, s ≠ n → upd l.remap n l.numSplits s = l.remap s := fun s hs => by simp [upd, hs]
    have hnew : upd l.remap n l.numSplits n = l.numSplits := by simp [upd]
    have hne : ∀ s, l.remap s ≠ l.numSplits := fun s => by have := h.remap_old s; omega
    have hkey : ∀ r kind, r < l.numSplits →
        es.countP (key (upd l.remap n l.numSplits) · == (r, kind)) = es.countP (key l.remap · == (r, kind)) := by
      intro r kind hr
      refine List.countP_congr fun e _ => ?_
      by_cases he : e.split = n
      · have h1 : l.numSplits ≠ r := by omega
        have h2 : last ≠ r := by omega
        simp [key, he, hnew, hremap, h1, h2]
      · simp [key, hold _ he]
    have hkeyNew : ∀ kind, es.countP (key (upd l.remap n l.numSplits) · == (l.numSplits, kind)) = count es n kind := by
      intro kind
      refine List.countP_congr fun e _ => ?_
      by_cases he : e.split = n
      · simp [key, he, hnew]
      · simp [key, hold _ he, hne, he]
    constructor
    · show l.numSplits + 1 ≤ n + 1
      omega
    · intro s hs
      show upd l.remap n l.numSplits s = last
      rw [hold s (by omega)]
      exact h.remap_new s (by omega)
    · intro s
      show upd l.remap n l.numSplits s < l.numSplits + 1 ∨ upd l.remap n l.numSplits s = last
      by_cases hs : s = n
      · subst hs
        omega
      · rw [hold s hs]
        have := h.remap_old s
        omega
    · intro s t
      show upd l.remap n l.numSplits s = upd l.remap n l.numSplits t → upd l.remap n l.numSplits s ≠ last → s = t
      by_cases hs : s = n <;> by_cases ht : t = n
      · intros
        omega
      · subst hs
        rw [hnew, hold t ht]
        intro h1
        exact absurd h1.symm (hne t)
      · subst ht
        rw [hnew, hold s hs]
        intro h1
        exact absurd h1 (hne s)
      · rw [hold s hs, hold t ht]
        exact h.inj s t
    · intro r hr
      replace hr : r < l.numSplits + 1 := hr
      by_cases he : r = l.numSplits
      · subst he
        simp [Layout.place, upd, ← hkeyNew]
      · have := h.mid r (by omega)
        have hk := hkey r false (by omega)
        simp [Layout.place, upd, he] at hk ⊢
        omega
    · intro r hr
      replace hr : r < l.numSplits + 1 := hr
      by_cases he : r = l.numSplits
      · subst he
        simp [Layout.place, upd, ← hkeyNew]
      · have := h.stop r (by omega)
        have hk := hkey r true (by omega)
        simp [Layout.place, upd, he] at hk ⊢
        omega
    · intro r hr
      replace hr : r < l.numSplits + 1 := hr
      by_cases he : r = l.numSplits
      · subst he
        simp [Layout.place, upd]
      · have := h.top r (by omega)
        simp [Layout.place, upd, he]
        omega
    · intro r t hrt ht
      replace ht : t < l.numSplits + 1 := ht
      have hr : r ≠ l.numSplits := by omega
      by_cases he : t = l.numSplits
      · subst he
        have := h.top r (by omega)
        simpa [Layout.place, upd, hr] using this
      · have := h.order r t hrt (by omega)
        simpa [Layout.place, upd, hr, he] using this
    · intro kind
      show l.merged kind = _
      rw [h.merged kind]
      refine List.countP_congr fun e _ => ?_
      show _ ↔ (decide (e.split < n + 1) && upd l.remap n l.numSplits e.split == last && e.isConstraint == kind) = true
      by_cases he : e.split = n
      · have : l.numSplits ≠ last := by omega
        simp [he, hnew, this]
      · have : e.split < n + 1 ↔ e.split < n := by omega
        simp [hold _ he, this]

theorem inv_upTo (es : List Entry) (batchSize firstItem firstBatch n : Nat) (hn : n ≤ last) :
    Inv es n (layoutUpTo es batchSize firstItem firstBatch n) := by
  induction n with
  | zero => constructor <;> simp [layoutUpTo]
  | succ n ih => exact inv_step (ih (by omega)) (by omega) batchSize

/-- What is true for the final places. -/
structure Good (es : List Entry) (l : Layout) : Prop where
  num_le : l.numSplits ≤ last
  remap_last : l.remap last = last
  remap_mem : ∀ s, l.remap s ∈ l.splits
  inj : ∀ s t, l.remap s = l.remap t → l.remap s ≠ last → s = t
  mid : ∀ r ∈ l.splits, l.start (r, true) = l.start (r, false) + es.countP (key l.remap · == (r, false))
  stop : ∀ r ∈ l.splits, l.stop r = l.start (r, true) + es.countP (key l.remap · == (r, true))
  order : ∀ r ∈ l.splits, ∀ t ∈ l.splits, r < t → l.stop r ≤ l.start (t, false)

theorem mem_splits (l : Layout) (r : Nat) : r ∈ l.splits ↔ r < l.numSplits ∨ r = last := by
  simp [Layout.splits]

theorem layout_good (es : List Entry) (batchSize firstItem firstBatch : Nat) (hs : ∀ e ∈ es, e.split ≤ last) :
    Good es (layout es batchSize firstItem firstBatch) := by
  have h := inv_upTo es batchSize firstItem firstBatch last (Nat.le_refl _)
  unfold layout
  generalize layoutUpTo es batchSize firstItem firstBatch last = l at h
  have hnum := h.num_le
  have hlast := h.remap_new last (Nat.le_refl _)
  have hcount : ∀ kind, l.merged kind + count es last kind = es.countP (key l.remap · == (last, kind)) := by
    intro kind
    rw [h.merged kind, count, countP_or]
    · refine List.countP_congr fun e he => ?_
      have := hs e he
      by_cases hl : e.split = last
      · simp [key, hl, hlast]
      · have : e.split < last := by omega
        simp [key, hl, this]
    · intro e _ ⟨h1, h2⟩
      simp at h1 h2
      omega
  constructor
  · exact hnum
  · exact hlast
  · exact fun s => (mem_splits _ _).mpr (h.remap_old s)
  · exact h.inj
  · intro r hr
    replace hr : r < l.numSplits ∨ r = last := (mem_splits _ _).mp hr
    by_cases he : r = last
    · subst he
      simp [Layout.place, upd, ← hcount]
    · have := h.mid r (by omega)
      simpa [Layout.place, upd, he] using this
  · intro r hr
    replace hr : r < l.numSplits ∨ r = last := (mem_splits _ _).mp hr
    by_cases he : r = last
    · subst he
      simp [Layout.place, upd, ← hcount]
    · have := h.stop r (by omega)
      simpa [Layout.place, upd, he] using this
  · intro r hr t ht hrt
    replace hr : r < l.numSplits ∨ r = last := (mem_splits _ _).mp hr
    replace ht : t < l.numSplits ∨ t = last := (mem_splits _ _).mp ht
    have hr' : r ≠ last := by omega
    by_cases he : t = last
    · subst he
      have := h.top r (by omega)
      simpa [Layout.place, upd, hr'] using this
    · have := h.order r t hrt (by omega)
      simpa [Layout.place, upd, hr', he] using this

/-! ### Writing the items -/

/-- The places for the items of two different keys do not overlap. -/
def Disjoint (remap : Nat → Nat) (es : List Entry) (next : Nat × Bool → Nat) : Prop :=
  ∀ k k' i i', i < es.countP (key remap · == k) → i' < es.countP (key remap · == k') → next k + i = next k' + i' → k = k'

theorem write_other (remap : Nat → Nat) (es : List Entry) (next : Nat × Bool → Nat) (indices : Nat → Option Item)
    (a : Nat) (h : ∀ k i, i < es.countP (key remap · == k) → next k + i ≠ a) :
    write remap es next indices a = indices a := by
  induction es generalizing next indices with
  | nil => rfl
  | cons e es ih =>
    unfold write
    have h0 := h (key remap e) 0 (by simp)
    rw [ih]
    · have : a ≠ next (key remap e) := by omega
      simp [upd, this]
    · intro k i hi
      by_cases hk : k = key remap e
      · subst hk
        have := h (key remap e) (i + 1) (by simpa using hi)
        simp only [upd, ite_true]
        omega
      · have := h k i (by rw [List.countP_cons]; omega)
        simpa [upd, hk] using this

/-- After the loop, the places of a key hold the items with this key, in their order. -/
theorem write_key (remap : Nat → Nat) (es : List Entry) (next : Nat × Bool → Nat) (indices : Nat → Option Item)
    (h : Disjoint remap es next) (k : Nat × Bool) :
    (List.range' (next k) (es.countP (key remap · == k))).map (write remap es next indices) =
      (es.filter (key remap · == k)).map (some ·.item) := by
  induction es generalizing next indices with
  | nil => simp
  | cons e es ih =>
    have hd : Disjoint remap es (upd next (key remap e) (next (key remap e) + 1)) := by
      intro k k' i i' hi hi' heq
      have grow : ∀ k i, i < es.countP (key remap · == k) → ∃ j, j < (e :: es).countP (key remap · == k) ∧
          upd next (key remap e) (next (key remap e) + 1) k + i = next k + j := by
        intro k i hi
        by_cases hk : k = key remap e
        · subst hk
          exact ⟨i + 1, by simpa using hi, by simp only [upd, ite_true]; omega⟩
        · exact ⟨i, by rw [List.countP_cons]; omega, by simp [upd, hk]⟩
      have ⟨j, hj, h1⟩ := grow k i hi
      have ⟨j', hj', h2⟩ := grow k' i' hi'
      exact h k k' j j' hj hj' (by omega)
    have ih := ih _ (upd indices (next (key remap e)) (some e.item)) hd
    unfold write
    by_cases hk : key remap e = k
    · subst hk
      rw [List.countP_cons_of_pos (by simp), List.range'_succ, List.filter_cons_of_pos (by simp), List.map_cons,
        List.map_cons]
      congr 1
      · show write remap es _ _ (next (key remap e)) = some e.item
        rw [write_other]
        · simp [upd]
        · intro k' i hi heq
          by_cases hk : k' = key remap e
          · subst hk
            simp only [upd, ite_true] at heq
            omega
          · have heq : next k' + i = next (key remap e) + 0 := by simpa [upd, hk] using heq
            exact hk (h k' (key remap e) i 0 (by rw [List.countP_cons]; omega) (by simp) heq)
      · simpa [upd] using ih
    · have hk' : k ≠ key remap e := fun h => hk h.symm
      rw [List.countP_cons_of_neg (by simpa using hk), List.filter_cons_of_neg (by simpa using hk)]
      simpa [upd, hk'] using ih

theorem good_disjoint {es : List Entry} {l : Layout} (g : Good es l) : Disjoint l.remap es l.start := by
  have mem : ∀ (k : Nat × Bool) i, i < es.countP (key l.remap · == k) → k.1 ∈ l.splits := by
    intro k i hi
    have ⟨e, _, he⟩ := List.countP_pos_iff.mp (Nat.zero_lt_of_lt hi)
    have he : key l.remap e = k := by simpa using he
    exact he ▸ g.remap_mem e.split
  have range : ∀ (k : Nat × Bool) i, i < es.countP (key l.remap · == k) →
      l.start (k.1, false) ≤ l.start k + i ∧ l.start k + i < l.stop k.1 := by
    intro ⟨r, kind⟩ i hi
    have := g.mid r (mem _ i hi)
    have := g.stop r (mem _ i hi)
    cases kind <;> simp only <;> omega
  intro k k' i i' hi hi' heq
  have h1 := range k i hi
  have h2 := range k' i' hi'
  have m := mem k i hi
  have m' := mem k' i' hi'
  have hr : k.1 = k'.1 := by
    rcases Nat.lt_trichotomy k.1 k'.1 with hlt | heq | hgt
    · have := g.order _ m _ m' hlt
      omega
    · exact heq
    · have := g.order _ m' _ m hgt
      omega
  obtain ⟨r, kind⟩ := k
  obtain ⟨r', kind'⟩ := k'
  simp only at hr
  subst hr
  have := g.mid r m
  cases kind <;> cases kind' <;> first | rfl | omega

/-! ### Cutting a split into batches -/

theorem slice_append (indices : Nat → Option Item) {a b c : Nat} (h1 : a ≤ b) (h2 : b ≤ c) :
    slice indices a b ++ slice indices b c = slice indices a c := by
  have e1 : b = a + (b - a) := by omega
  have e2 : c - a = (b - a) + (c - b) := by omega
  unfold slice
  rw [← List.map_append, e2, ← List.range'_append_1, ← e1]

theorem slice_cut (indices : Nat → Option Item) (f : Nat → Nat) (hf : ∀ k, f k ≤ f (k + 1)) (m : Nat) :
    f 0 ≤ f m ∧ (List.range m).flatMap (fun k => slice indices (f k) (f (k + 1))) = slice indices (f 0) (f m) := by
  induction m with
  | zero => simp [slice]
  | succ m ih =>
    refine ⟨Nat.le_trans ih.1 (hf m), ?_⟩
    rw [List.range_succ, List.flatMap_append, ih.2]
    simp only [List.flatMap_cons, List.flatMap_nil, List.append_nil]
    exact slice_append indices ih.1 (hf m)

/-- The batches of a split have each place of the split once. -/
theorem splitBatches_all (l : Layout) (indices : Nat → Option Item) (batchSize r : Nat) (hb : 0 < batchSize)
    (h1 : l.start (r, false) ≤ l.start (r, true)) (h2 : l.start (r, true) ≤ l.stop r) :
    (splitBatches l indices batchSize r).flatMap (·.constraints) = slice indices (l.start (r, true)) (l.stop r) ∧
    (splitBatches l indices batchSize r).flatMap (·.contacts) =
      slice indices (l.start (r, false)) (l.start (r, true)) := by
  unfold splitBatches
  generalize hn : l.stop r - l.start (r, false) = n
  generalize hc : l.stop r - l.start (r, true) = c
  have e1 : l.start (r, true) + c = l.stop r := by omega
  have e2 : l.start (r, false) + (n - c) = l.start (r, true) := by omega
  have hcn : c ≤ n := by omega
  simp only
  split
  · split
    · have e3 : l.stop r = l.start (r, true) := by omega
      have e4 : l.start (r, true) = l.start (r, false) := by omega
      simp [slice, e3, e4]
    · simp only [List.flatMap_cons, List.flatMap_nil, List.append_nil, batchAt, hc]
      rw [Nat.min_eq_right hcn, e1, e2]
      simp
  · generalize hm : (n + batchSize - 1) / batchSize = m
    -- The items before batch `k`
    let g := fun k => min n (k * batchSize)
    have g0 : g 0 = 0 := by simp [g]
    have gm : g m = n := by
      have := Nat.div_add_mod (n + batchSize - 1) batchSize
      have := Nat.mod_lt (n + batchSize - 1) hb
      rw [hm, Nat.mul_comm] at *
      simp only [g]
      omega
    have gs : ∀ k, g (k + 1) = min n (k * batchSize + batchSize) := fun k => by simp only [g, Nat.succ_mul]
    have mono : ∀ k, g k ≤ g (k + 1) := fun k => by rw [gs]; simp only [g]; omega
    have gk : ∀ k ∈ List.range m, k * batchSize = g k := by
      intro k hk
      have hk := List.mem_range.mp hk
      have h3 : (k + 1) * batchSize ≤ n + batchSize - 1 :=
        Nat.le_trans (Nat.mul_le_mul_right _ hk) (hm ▸ Nat.div_mul_le_self _ _)
      rw [Nat.succ_mul] at h3
      simp only [g]
      omega
    have cut1 := (slice_cut indices (fun k => l.start (r, true) + min (g k) c) (fun k => by have := mono k; omega) m).2
    have cut2 := (slice_cut indices (fun k => l.start (r, false) + (g k - c)) (fun k => by have := mono k; omega) m).2
    simp only [g0, gm, Nat.zero_min, Nat.zero_sub, Nat.add_zero, Nat.min_eq_right hcn, e1, e2] at cut1 cut2
    rw [← cut1, ← cut2]
    constructor
    · rw [List.flatMap_map]
      refine congrArg List.flatten (List.map_congr_left fun k hk => ?_)
      simp only [batchAt, hc]
      rw [← gs, ← gk k hk]
    · rw [List.flatMap_map]
      refine congrArg List.flatten (List.map_congr_left fun k hk => ?_)
      simp only [batchAt, hc]
      rw [← gs, ← gk k hk]

/-! ### The results -/

theorem splits_nodup {es : List Entry} {l : Layout} (g : Good es l) : l.splits.Nodup := by
  have := g.num_le
  refine List.nodup_append.mpr ⟨List.nodup_range, by simp, ?_⟩
  intro a ha b hb
  have := List.mem_range.mp ha
  have := List.mem_singleton.mp hb
  omega

section
variable (contacts constraints : List Item) (batchSize firstItem firstBatch : Nat)

theorem assign_good : Good (assign contacts constraints) (layout (assign contacts constraints) batchSize firstItem firstBatch) :=
  layout_good _ _ _ _ (split_le _ _)

/-- The batches of split `r` have the items that `split_island` gave to `r`, in their order. -/
theorem split_items (hb : 0 < batchSize) (r : Nat) :
    let es := assign contacts constraints
    let l := layout es batchSize firstItem firstBatch
    let bs := splitBatches l (write l.remap es l.start fun _ => none) batchSize r
    r ∈ l.splits →
      bs.flatMap (·.constraints) = (es.filter (key l.remap · == (r, true))).map (some ·.item) ∧
      bs.flatMap (·.contacts) = (es.filter (key l.remap · == (r, false))).map (some ·.item) := by
  intro es l bs hr
  have g : Good es l := assign_good contacts constraints batchSize firstItem firstBatch
  have h1 := g.mid r hr
  have h2 := g.stop r hr
  have hw := write_key l.remap es l.start (fun _ => none) (good_disjoint g)
  have ⟨a, b⟩ := splitBatches_all l (write l.remap es l.start fun _ => none) batchSize r hb (by omega) (by omega)
  refine ⟨a.trans ?_, b.trans ?_⟩
  · rw [← hw (r, true), slice, h2, Nat.add_sub_cancel_left]
  · rw [← hw (r, false), slice, h1, Nat.add_sub_cancel_left]

/-- The items of one kind, over all splits. -/
theorem kind_items (kind : Bool) :
    let es := assign contacts constraints
    let l := layout es batchSize firstItem firstBatch
    (l.splits.flatMap fun r => (es.filter (key l.remap · == (r, kind))).map (some ·.item)).Perm
      ((if kind then constraints else contacts).map some) := by
  intro es l
  have g : Good es l := assign_good contacts constraints batchSize firstItem firstBatch
  have parts := parts_perm (fun e : Entry => l.remap e.split) l.splits (splits_nodup g) (es.filter (·.isConstraint == kind))
  have parts := parts.map (some ·.item)
  rw [List.map_flatMap] at parts
  have e1 : ∀ r, es.filter (key l.remap · == (r, kind)) =
      (es.filter (·.isConstraint == kind)).filter (l.remap ·.split == r) := by
    intro r
    rw [List.filter_filter]
    exact List.filter_congr fun e _ => rfl
  have e2 : (es.filter (·.isConstraint == kind)).filter (fun e => l.splits.contains (l.remap e.split)) =
      es.filter (·.isConstraint == kind) :=
    List.filter_eq_self.mpr fun e _ => by simpa using g.remap_mem e.split
  have e3 : (es.filter (·.isConstraint == kind)).map (some ·.item) =
      ((es.map fun e => (e.item, e.isConstraint)).filter (·.2 == kind)).map (some ·.1) := by
    rw [List.filter_map, List.map_map]
    rfl
  simp only [e1]
  refine parts.trans (.of_eq ?_)
  rw [e2, e3]
  show ((List.map _ (assignAll _ _)).filter _).map _ = _
  rw [assignAll_items]
  have all : ∀ items : List Item, items.filter (fun _ => true) = items := fun _ => List.filter_eq_self.mpr (by simp)
  have none : ∀ items : List Item, items.filter (fun _ => false) = [] := fun _ => List.filter_eq_nil_iff.mpr (by simp)
  cases kind <;> simp [List.filter_append, List.filter_map, Function.comp_def, all, none]

/-- In one iteration, each constraint of the island is in one batch, once. No place without an item is read. -/
theorem constraints_once (hb : 0 < batchSize) :
    ((iteration contacts constraints batchSize firstItem firstBatch).flatMap (·.constraints)).Perm
      (constraints.map some) := by
  unfold iteration
  rw [List.flatMap_assoc]
  refine (flatMap_perm_congr _ _ _ fun r hr => .of_eq ?_).trans
    (kind_items contacts constraints batchSize firstItem firstBatch true)
  exact (split_items contacts constraints batchSize firstItem firstBatch hb r hr).1

/-- In one iteration, each contact of the island is in one batch, once. No place without an item is read. -/
theorem contacts_once (hb : 0 < batchSize) :
    ((iteration contacts constraints batchSize firstItem firstBatch).flatMap (·.contacts)).Perm
      (contacts.map some) := by
  unfold iteration
  rw [List.flatMap_assoc]
  refine (flatMap_perm_congr _ _ _ fun r hr => .of_eq ?_).trans
    (kind_items contacts constraints batchSize firstItem firstBatch false)
  exact (split_items contacts constraints batchSize firstItem firstBatch hb r hr).2

theorem splitBatches_split (l : Layout) (indices : Nat → Option Item) (r : Nat) :
    ∀ b ∈ splitBatches l indices batchSize r, b.split = r := by
  intro b hb
  unfold splitBatches at hb
  simp only at hb
  split at hb
  · split at hb
    · simp at hb
    · rw [List.mem_singleton.mp hb]
      rfl
  · have ⟨_, _, h⟩ := List.mem_map.mp hb
    rw [← h]
    rfl

theorem filter_split (f : Nat → List Batch) (hf : ∀ r, ∀ b ∈ f r, b.split = r) (r : Nat) (rs : List Nat)
    (h : rs.Nodup) : (rs.flatMap f).filter (·.split == r) = if r ∈ rs then f r else [] := by
  induction rs with
  | nil => simp
  | cons a rs ih =>
    have ⟨ha, hn⟩ := List.nodup_cons.mp h
    rw [List.flatMap_cons, List.filter_append, ih hn]
    by_cases he : a = r
    · subst he
      rw [List.filter_eq_self.mpr fun b hb => by simpa using hf a b hb]
      simp [ha]
    · rw [List.filter_eq_nil_iff.mpr fun b hb => by simpa [hf a b hb] using he]
      have : r ≠ a := fun h => he h.symm
      simp [this]

/-- The batches of split `r` in one iteration. Several threads can solve them at the same time. -/
def batchesOf (r : Nat) : List Batch :=
  (iteration contacts constraints batchSize firstItem firstBatch).filter (·.split == r)

theorem batchesOf_eq (r : Nat) :
    let es := assign contacts constraints
    let l := layout es batchSize firstItem firstBatch
    batchesOf contacts constraints batchSize firstItem firstBatch r =
      if r ∈ l.splits then splitBatches l (write l.remap es l.start fun _ => none) batchSize r else [] :=
  filter_split _ (splitBatches_split batchSize _ _) r _
    (splits_nodup (assign_good contacts constraints batchSize firstItem firstBatch))

/-- In a split that is not the last, no two items have a common dynamic body: not in one batch, and not in two batches
that are solved at the same time. -/
theorem no_common_body (hb : 0 < batchSize) (r : Nat) (hr : r ≠ last) :
    ((batchesOf contacts constraints batchSize firstItem firstBatch r).flatMap Batch.items).Pairwise ApartPlaces := by
  rw [batchesOf_eq]
  split
  case isFalse => simp
  case isTrue hmem =>
    have ⟨h1, h2⟩ := split_items contacts constraints batchSize firstItem firstBatch hb r hmem
    have g := assign_good contacts constraints batchSize firstItem firstBatch
    have apart := assignAll_apart (contacts.map (·, false) ++ constraints.map (·, true)) fun _ => 0
    change (assign contacts constraints).Pairwise _ at apart
    generalize assign contacts constraints = es at *
    generalize layout es batchSize firstItem firstBatch = l at *
    have symm : ∀ {a b : Option Item}, ApartPlaces a b → ApartPlaces b a :=
      fun h x y hx hy body h1 h2 => h y x hy hx body h2 h1
    show (List.flatMap (fun b => Batch.constraints b ++ Batch.contacts b) _).Pairwise ApartPlaces
    refine ((flatMap_append_perm Batch.constraints Batch.contacts _).pairwise_iff symm).mpr ?_
    rw [h1, h2, ← List.map_append]
    refine (((filter_or_perm _ _ es ?_).map _).pairwise_iff symm).mpr ?_
    · intro e _ ⟨h3, h4⟩
      have h3 : key l.remap e = (r, true) := by simpa using h3
      have h4 : key l.remap e = (r, false) := by simpa using h4
      simp [h3] at h4
    · refine List.pairwise_map.mpr ((apart.filter _).imp_of_mem ?_)
      intro a b ha hb h x y hx hy
      have split : ∀ e ∈ es.filter (fun e => key l.remap e == (r, true) || key l.remap e == (r, false)),
          l.remap e.split = r := by
        intro e he
        have := (List.mem_filter.mp he).2
        simp [key] at this
        omega
      have ra := split a ha
      have rb := split b hb
      have same := g.inj a.split b.split (by omega) (by omega)
      have notLast : a.split ≠ last := by
        intro hl
        have := g.remap_last
        rw [hl] at ra
        omega
      cases hx
      cases hy
      exact h same notLast

/-- In one batch no dynamic body is in two items, except in the batch of the last split. -/
theorem no_body_twice (hb : 0 < batchSize) :
    ∀ b ∈ iteration contacts constraints batchSize firstItem firstBatch, b.split ≠ last →
      b.items.Pairwise ApartPlaces := by
  intro b hmem hr
  have h := no_common_body contacts constraints batchSize firstItem firstBatch hb b.split hr
  exact (List.pairwise_flatMap.mp h).1 b (List.mem_filter.mpr ⟨hmem, by simp⟩)

/-- The items of the last split are one batch, so one thread solves them. -/
theorem last_is_one_batch : (batchesOf contacts constraints batchSize firstItem firstBatch last).length ≤ 1 := by
  rw [batchesOf_eq]
  split
  · unfold splitBatches
    simp only [ite_true]
    split <;> simp
  · simp

end

end LargeIslandSplitter
