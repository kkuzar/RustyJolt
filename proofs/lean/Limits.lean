-- RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
-- SPDX-FileCopyrightText: 2021 Jorrit Rouwe
-- SPDX-FileCopyrightText: 2026 kuzar
-- SPDX-License-Identifier: MIT

import Constraints

/-!
Models of the position step of the constraint parts and of `clamp_swing_twist`, in
`crates/rustyjolt-physics/src/constraints/part`. Numbers are exact fractions, as in `Constraints.lean`.
-/

namespace Limits
open Constraints

/-! The position step. A step moves and turns the bodies, so it has the form of `Velocities` for a time of 1. -/

def zero : V3 := ⟨0, 0, 0⟩

/-- A part with one number as its error: how fast the velocities of both bodies change the error. -/
structure Row where
  (l1 a1 l2 a2 : V3)

/-- `AxisConstraintPart` -/
def axisRow (r1 r2 axis : V3) : Row := ⟨scale (-1) axis, scale (-1) (cross r1 axis), axis, cross r2 axis⟩
/-- `AngleConstraintPart` -/
def angleRow (axis : V3) : Row := ⟨zero, scale (-1) axis, zero, axis⟩
/-- `IndependentAxisConstraintPart` -/
def independentRow (r1 n1 r2 n2 : V3) (ratio : Rat) : Row :=
  ⟨n1, cross r1 n1, scale ratio n2, scale ratio (cross r2 n2)⟩
/-- `GearConstraintPart` -/
def gearRow (axis1 axis2 : V3) (ratio : Rat) : Row := ⟨zero, axis1, zero, scale ratio axis2⟩
/-- `RackAndPinionConstraintPart` -/
def rackRow (hinge slider : V3) (ratio : Rat) : Row := ⟨zero, hinge, scale (-ratio) slider, zero⟩

def Row.change (j : Row) (v : Velocities) : Rat := dot j.l1 v.v1 + dot j.a1 v.w1 + dot j.l2 v.v2 + dot j.a2 v.w2

def Row.push (j : Row) (b1 b2 : Body) (lambda : Rat) : Velocities :=
  ⟨scale b1.invMass (scale lambda j.l1), b1.invInertia.transform (scale lambda j.a1),
    scale b2.invMass (scale lambda j.l2), b2.invInertia.transform (scale lambda j.a2)⟩

def Row.invEffectiveMass (j : Row) (b1 b2 : Body) : Rat := j.change (j.push b1 b2 1)

/-- `solve_position_constraint` of a part without a spring. With an active spring the axis and the angle part do nothing. -/
def Row.correct (j : Row) (b1 b2 : Body) (c baumgarte : Rat) : Velocities :=
  j.push b1 b2 (-(1 / j.invEffectiveMass b1 b2) * baumgarte * c)

/-- `PointConstraintPart::solve_position_constraint` -/
def pointCorrect (b1 b2 : Body) (r1 r2 separation : V3) (baumgarte : Rat) : Velocities :=
  (pointPart b1 b2 r1 r2).apply ⟨zero, zero, zero, zero⟩
    (scale (-baumgarte) ((pointPart b1 b2 r1 r2).effectiveMass.transform separation))

/-- `RotationEulerConstraintPart::solve_position_constraint` from `error` on, also for the limits of swing and twist. -/
def rotationCorrect (b1 b2 : Body) (error : V3) (baumgarte : Rat) : Velocities :=
  let lambda := scale (-baumgarte) ((b1.invInertia.plus b2.invInertia).inversed.transform error)
  ⟨zero, scale (-1) (b1.invInertia.transform lambda), zero, b2.invInertia.transform lambda⟩

theorem transform_scale (m : M3) (s : Rat) (v : V3) : m.transform (scale s v) = scale s (m.transform v) := by
  components

theorem change_push (j : Row) (b1 b2 : Body) (lambda : Rat) :
    j.change (j.push b1 b2 lambda) = lambda * j.invEffectiveMass b1 b2 := by
  simp only [Row.invEffectiveMass, Row.change, Row.push, transform_scale]
  generalize b1.invInertia.transform j.a1 = i1
  generalize b2.invInertia.transform j.a2 = i2
  components

/-- One step changes the error `c` to `(1 - baumgarte) * c`, when the error changes linearly with the moves. A turn does not
do this: there it is only the first order, for small steps. -/
theorem row_corrected (j : Row) (b1 b2 : Body) (movable : j.invEffectiveMass b1 b2 ≠ 0) (c baumgarte : Rat) :
    c + j.change (j.correct b1 b2 c baumgarte) = (1 - baumgarte) * c := by
  rw [Row.correct, change_push]
  have one := inverse_mul movable
  generalize 1 / j.invEffectiveMass b1 b2 = m at one ⊢
  generalize j.invEffectiveMass b1 b2 = k at *
  clear movable
  grind

/-- As `row_corrected`, for the vector between the points on both bodies. -/
theorem point_corrected {b1 b2 : Body} {r1 r2 : V3} (movable : (pointInvEffectiveMass b1 b2 r1 r2).det ≠ 0)
    (separation : V3) (baumgarte : Rat) :
    sub separation ((pointPart b1 b2 r1 r2).speed (pointCorrect b1 b2 r1 r2 separation baumgarte)) =
      scale (1 - baumgarte) separation := by
  rw [pointCorrect, point_speed_apply, transform_scale,
    show (pointPart b1 b2 r1 r2).effectiveMass = (pointInvEffectiveMass b1 b2 r1 r2).inversed from rfl,
    transform_inversed movable]
  clear movable
  simp only [PointPart.speed, zero]
  components

/-- As `row_corrected`, for the rotation between the bodies as a vector: the error grows with the turn of the second body
and shrinks with that of the first. -/
theorem rotation_corrected {b1 b2 : Body} (movable : (b1.invInertia.plus b2.invInertia).det ≠ 0) (error : V3)
    (baumgarte : Rat) :
    let step := rotationCorrect b1 b2 error baumgarte
    add error (sub step.w2 step.w1) = scale (1 - baumgarte) error := by
  have sum : ∀ (a b : M3) (v : V3), sub (b.transform v) (scale (-1) (a.transform v)) = (a.plus b).transform v := by
    intro a b v
    components
  simp only [rotationCorrect]
  rw [sum, transform_scale, transform_inversed movable]
  clear movable sum
  components

/-! The limits of the swing and the twist. A rotation is a unit quaternion, and the sine of a half angle is one of its
components. `set_limits` and the pyramid are not here. -/

inductive AxisState
  | limited | locked | free
deriving DecidableEq

/-- The sine and cosine of half of the minimum and of the maximum. -/
structure AxisLimits where
  state : AxisState
  (sinMin cosMin sinMax cosMax : Rat)

def magnitude (x : Rat) : Rat := if x < 0 then -x else x

def distance (delta : Rat) : Rat := if 1 < magnitude delta then 2 - magnitude delta else magnitude delta

/-- `find_clamped`: `true` is the maximum. -/
def AxisLimits.findClamped (l : AxisLimits) (sin : Rat) : Option Bool :=
  if ¬(0 < l.sinMin - sin ∨ 0 < sin - l.sinMax) then none
  else some (!decide (distance (l.sinMin - sin) < distance (sin - l.sinMax)))

/-- `bit` is 1 for the minimum, 2 for the maximum and 3 for a locked axis. -/
structure Turn where
  (sin cos : Rat)
  bit : Nat

/-- The branches with `find_clamped`. `other` is the sine around the locked axis, and `root` the square root. -/
def AxisLimits.clampOne (root : Rat → Rat) (l : AxisLimits) (other sin cos : Rat) : Turn :=
  match l.findClamped sin with
  | some false => ⟨l.sinMin, l.cosMin, 1⟩
  | some true => ⟨l.sinMax, l.cosMax, 2⟩
  | none => ⟨sin, if other = 0 then cos else root (1 - sin * sin), 0⟩

structure Q4 where
  (x y z w : Rat)
deriving DecidableEq

def Q4.neg (q : Q4) : Q4 := ⟨-q.x, -q.y, -q.z, -q.w⟩

def Q4.Unit (q : Q4) : Prop := q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w = 1

def lockedBit (sin : Rat) : Nat := if sin = 0 then 0 else 3

/-- The twist, when W is not negative. -/
def clampTwist (l : AxisLimits) (q : Q4) : Q4 × Nat :=
  match l.state with
  | .locked => (⟨0, 0, 0, 1⟩, lockedBit q.x)
  | .free => (q, 0)
  | .limited =>
    let r := l.clampOne id 0 q.x q.w
    (⟨r.sin, 0, 0, r.cos⟩, r.bit)

/-- At most 1 in the ellipse: `Ellipse::is_inside`. -/
def ellipse (a b y z : Rat) : Rat := y / a * (y / a) + z / b * (z / b)

/-- `g(t)` in `Ellipse::get_closest_point` -/
def excess (a b y z t : Rat) : Rat :=
  a * y / (t + a * a) * (a * y / (t + a * a)) + b * z / (t + b * b) * (b * z / (t + b * b)) - 1

/-- The loop with at most `n` steps. -/
def newton (a b y z : Rat) : Nat → Rat → Rat
  | 0, t => t
  | n + 1, t =>
    if magnitude (excess a b y z t) < 1 / 1000000 then t
    else
      let gy := a * y / (t + a * a) * (a * y / (t + a * a))
      let gz := b * z / (t + b * b) * (b * z / (t + b * b))
      newton a b y z n (t - excess a b y z t / (-2 * (gy / (t + a * a) + gz / (t + b * b))))

def lastT (a b y z : Rat) : Rat :=
  newton a b y z 100 (max 0 (max (a * magnitude y - a * a) (b * magnitude z - b * b)))

/-- The swing, when W is not negative. The cone uses only the maximum of both axes. The bits of Z are 4 times those of Y. -/
def clampSwing (root : Rat → Rat) (ly lz : AxisLimits) (q : Q4) : Q4 × Nat :=
  if ly.state = .locked then
    if lz.state = .locked then (⟨0, 0, 0, 1⟩, lockedBit q.y + 4 * lockedBit q.z)
    else
      let r := lz.clampOne root q.y q.z q.w
      (⟨0, 0, r.sin, r.cos⟩, lockedBit q.y + 4 * r.bit)
  else if lz.state = .locked then
    let r := ly.clampOne root q.z q.y q.w
    (⟨0, r.sin, 0, r.cos⟩, r.bit + 4 * lockedBit q.z)
  else if ellipse ly.sinMax lz.sinMax q.y q.z ≤ 1 then (q, 0)
  else
    let t := lastT ly.sinMax lz.sinMax q.y q.z
    let y := ly.sinMax * ly.sinMax * q.y / (t + ly.sinMax * ly.sinMax)
    let z := lz.sinMax * lz.sinMax * q.z / (t + lz.sinMax * lz.sinMax)
    (⟨0, y, z, root (max 0 (1 - y * y - z * z))⟩, 15)

/-- Both start and end with this: W is not negative in between. -/
def signed (f : Q4 → Q4 × Nat) (q : Q4) : Q4 × Nat := if q.w < 0 then ((f q.neg).1.neg, (f q.neg).2) else f q

def AxisLimits.Allows (l : AxisLimits) (sin : Rat) : Prop :=
  if l.state = .locked then sin = 0 else l.sinMin ≤ sin ∧ sin ≤ l.sinMax

def SwingAllowed (ly lz : AxisLimits) (q : Q4) : Prop :=
  if ly.state = .locked ∨ lz.state = .locked then ly.Allows q.y ∧ lz.Allows q.z
  else ellipse ly.sinMax lz.sinMax q.y q.z ≤ 1

theorem find_inside {l : AxisLimits} {sin : Rat} (h1 : l.sinMin ≤ sin) (h2 : sin ≤ l.sinMax) :
    l.findClamped sin = none := by
  unfold AxisLimits.findClamped
  exact ite_eq_left (by grind)

theorem clampOne_inside (root : Rat → Rat) {l : AxisLimits} (ordered : l.sinMin ≤ l.sinMax) (other sin cos : Rat) :
    l.sinMin ≤ (l.clampOne root other sin cos).sin ∧ (l.clampOne root other sin cos).sin ≤ l.sinMax := by
  cases h : l.findClamped sin with
  | some maximum => cases maximum <;> simp only [AxisLimits.clampOne, h] <;> exact ⟨by grind, by grind⟩
  | none =>
    simp only [AxisLimits.clampOne, h]
    unfold AxisLimits.findClamped at h
    split at h
    · next h => exact ⟨by grind, by grind⟩
    · exact nomatch h

/-- Outside of the limits the result is one of both limits: the minimum only if its `distance` is smaller. This is a
difference of sines, so it can be the limit with the larger angle: see `can_go_to_the_farther_limit`. -/
theorem clamped_to_a_limit (root : Rat → Rat) (l : AxisLimits) (other sin cos : Rat)
    (outside : sin < l.sinMin ∨ l.sinMax < sin) :
    l.clampOne root other sin cos =
      if distance (l.sinMin - sin) < distance (sin - l.sinMax) then ⟨l.sinMin, l.cosMin, 1⟩
      else ⟨l.sinMax, l.cosMax, 2⟩ := by
  have h : l.findClamped sin = some (!decide (distance (l.sinMin - sin) < distance (sin - l.sinMax))) := by
    unfold AxisLimits.findClamped
    exact ite_eq_right (by grind)
  unfold AxisLimits.clampOne
  rw [h]
  by_cases near : distance (l.sinMin - sin) < distance (sin - l.sinMax) <;> simp [near]

theorem w_is_one {w : Rat} (h : w * w = 1) (positive : 0 ≤ w) : w = 1 := by
  have : (w - 1) * (w + 1) = 0 := by grind
  rcases Rat.mul_eq_zero.mp this with h | h <;> grind

/-- A twist inside the limits does not change and gives no bits. Free axes never change, by definition. -/
theorem twist_unchanged {l : AxisLimits} {q : Q4} (axis : q.y = 0 ∧ q.z = 0) (unit : q.Unit) (positive : 0 ≤ q.w)
    (inside : l.Allows q.x) : clampTwist l q = (q, 0) := by
  obtain ⟨x, y, z, w⟩ := q
  obtain ⟨hy, hz⟩ := axis
  simp only at hy hz positive inside
  subst hy hz
  unfold AxisLimits.Allows at inside
  cases h : l.state with
  | free => simp [clampTwist, h]
  | locked =>
    have hx : x = 0 := by grind
    subst hx
    simp only [Q4.Unit] at unit
    have := w_is_one (w := w) (by grind) positive
    simp [clampTwist, h, lockedBit, this]
  | limited =>
    have h1 : l.sinMin ≤ x := by grind
    have h2 : x ≤ l.sinMax := by grind
    simp [clampTwist, h, AxisLimits.clampOne, find_inside h1 h2]

/-- After the clamp, the twist is inside the limits, when the minimum is not above the maximum. -/
theorem twist_inside {l : AxisLimits} (ordered : l.sinMin ≤ l.sinMax) (h : l.state ≠ .free) (q : Q4) :
    l.Allows (clampTwist l q).1.x := by
  cases hs : l.state with
  | free => exact absurd hs h
  | locked => simp [AxisLimits.Allows, clampTwist, hs]
  | limited => simpa [AxisLimits.Allows, clampTwist, hs] using clampOne_inside id ordered 0 q.x q.w

/-- A swing inside the limits does not change and gives no bits. For the cone, both maxima must be above 0: Lean has
`y / 0 = 0`, the code does not. -/
theorem swing_unchanged (root : Rat → Rat) {ly lz : AxisLimits} {q : Q4} (axis : q.x = 0) (unit : q.Unit)
    (positive : 0 ≤ q.w) (inside : SwingAllowed ly lz q) : clampSwing root ly lz q = (q, 0) := by
  obtain ⟨x, y, z, w⟩ := q
  simp only at axis positive
  subst axis
  unfold SwingAllowed AxisLimits.Allows at inside
  by_cases hy : ly.state = .locked <;> by_cases hz : lz.state = .locked
  · have y0 : y = 0 := by grind
    have z0 : z = 0 := by grind
    subst y0 z0
    simp only [Q4.Unit] at unit
    have := w_is_one (w := w) (by grind) positive
    simp [clampSwing, hy, hz, lockedBit, this]
  · have y0 : y = 0 := by grind
    have h1 : lz.sinMin ≤ z := by grind
    have h2 : z ≤ lz.sinMax := by grind
    subst y0
    simp [clampSwing, hy, hz, lockedBit, AxisLimits.clampOne, find_inside h1 h2]
  · have z0 : z = 0 := by grind
    have h1 : ly.sinMin ≤ y := by grind
    have h2 : y ≤ ly.sinMax := by grind
    subst z0
    simp [clampSwing, hy, hz, lockedBit, AxisLimits.clampOne, find_inside h1 h2]
  · have h : ellipse ly.sinMax lz.sinMax y z ≤ 1 := by grind
    simp [clampSwing, hy, hz, h]

/-- When an axis of the swing is locked, the clamped swing is inside the limits of both axes. -/
theorem swing_inside (root : Rat → Rat) {ly lz : AxisLimits} (oy : ly.sinMin ≤ ly.sinMax) (oz : lz.sinMin ≤ lz.sinMax)
    (h : ly.state = .locked ∨ lz.state = .locked) (q : Q4) :
    ly.Allows (clampSwing root ly lz q).1.y ∧ lz.Allows (clampSwing root ly lz q).1.z := by
  by_cases hy : ly.state = .locked <;> by_cases hz : lz.state = .locked
  · simp [clampSwing, AxisLimits.Allows, hy, hz]
  · simpa [clampSwing, AxisLimits.Allows, hy, hz] using clampOne_inside root oz q.y q.z q.w
  · simpa [clampSwing, AxisLimits.Allows, hy, hz] using clampOne_inside root oy q.z q.y q.w
  · exact absurd h (by simp [hy, hz])

theorem closest_ellipse {a b : Rat} (ha : a ≠ 0) (hb : b ≠ 0) (y z t : Rat) :
    ellipse a b (a * a * y / (t + a * a)) (b * b * z / (t + b * b)) = 1 + excess a b y z t := by
  have cancel : ∀ {a : Rat}, a ≠ 0 → ∀ y s : Rat, a * a * y / s / a = a * y / s := by
    intro a ha y s
    have := Rat.mul_inv_cancel a ha
    simp only [Rat.div_def]
    grind
  unfold ellipse excess
  rw [cancel ha, cancel hb]
  grind

/-- A swing outside of the cone comes to the edge of the ellipse, with a difference below 0.000001, when Newton's method
ends before its limit of 100 steps. Nothing is proved about the number of steps. The result need not be inside: see
`cone_can_stay_outside`. -/
theorem cone_near_the_edge (root : Rat → Rat) {ly lz : AxisLimits} (hy : ly.state ≠ .locked) (hz : lz.state ≠ .locked)
    (ay : ly.sinMax ≠ 0) (az : lz.sinMax ≠ 0) {q : Q4} (outside : 1 < ellipse ly.sinMax lz.sinMax q.y q.z)
    (ended : magnitude (excess ly.sinMax lz.sinMax q.y q.z (lastT ly.sinMax lz.sinMax q.y q.z)) < 1 / 1000000) :
    let r := (clampSwing root ly lz q).1
    magnitude (ellipse ly.sinMax lz.sinMax r.y r.z - 1) < 1 / 1000000 := by
  have h : ¬ellipse ly.sinMax lz.sinMax q.y q.z ≤ 1 := Rat.not_le.mpr outside
  simp only [clampSwing, ite_eq_right hy, ite_eq_right hz, ite_eq_right h]
  rw [closest_ellipse ay az]
  generalize excess ly.sinMax lz.sinMax q.y q.z (lastT ly.sinMax lz.sinMax q.y q.z) = e at *
  rw [show 1 + e - 1 = e by grind]
  exact ended

/-- "A clamped swing is inside the cone" is false: this one is still outside, by less than 0.000001. -/
theorem cone_can_stay_outside :
    let l : AxisLimits := ⟨.limited, -3 / 5, 4 / 5, 3 / 5, 4 / 5⟩
    let r := (clampSwing id l l ⟨0, 10 / 63, 50 / 63, 37 / 63⟩).1
    1 < ellipse l.sinMax l.sinMax r.y r.z ∧ ellipse l.sinMax l.sinMax r.y r.z < 1 + 1 / 1000000 := by
  decide +kernel

/-- "The clamp goes to the nearest limit" is false: with limits of 0 and 180 degrees, about -74 degrees goes to 180, which is
106 degrees away. -/
theorem can_go_to_the_farther_limit :
    clampTwist ⟨.limited, 0, 1, 1, 0⟩ ⟨-3 / 5, 0, 0, 4 / 5⟩ = (⟨1, 0, 0, 0⟩, 2) := by
  decide +kernel

/-- `q` and `-q` are the same rotation, and so are the results, except at W = 0: see `half_turn_has_two_results`. So the
theorems above, for W that is not negative, are enough. -/
theorem signed_neg (f : Q4 → Q4 × Nat) {q : Q4} (h : q.w ≠ 0) :
    signed f q.neg = ((signed f q).1.neg, (signed f q).2) := by
  have twice : ∀ p : Q4, p.neg.neg = p := by
    intro p
    simp [Q4.neg]
  have w : q.neg.w = -q.w := rfl
  unfold signed
  by_cases hq : q.w < 0
  · rw [ite_eq_left hq, ite_eq_right (show ¬q.neg.w < 0 by grind), twice]
  · rw [ite_eq_right hq, ite_eq_left (show q.neg.w < 0 by grind), twice]

/-- A swing of half a turn goes to one side of the cone as `q` and to the other side as `-q`. The root is only that of the
one number that is needed. -/
theorem half_turn_has_two_results :
    let l : AxisLimits := ⟨.limited, -3 / 5, 4 / 5, 3 / 5, 4 / 5⟩
    let clamp := signed (clampSwing (fun _ => 4 / 5) l l)
    clamp ⟨0, 1, 0, 0⟩ = (⟨0, 3 / 5, 0, 4 / 5⟩, 15) ∧ clamp ⟨0, -1, 0, 0⟩ = (⟨0, -3 / 5, 0, 4 / 5⟩, 15) := by
  decide +kernel

end Limits
