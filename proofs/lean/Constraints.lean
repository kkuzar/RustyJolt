-- RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
-- SPDX-FileCopyrightText: 2021 Jorrit Rouwe
-- SPDX-FileCopyrightText: 2026 kuzar
-- SPDX-License-Identifier: MIT

/-!
Models of `calculate_solver_steps.rs` and of the axis, point and spring parts in `constraints/part/`, all in
`crates/rustyjolt-physics/src`. Numbers are exact fractions: the theorems are about the formulas, not about the rounding
of `f32`.
-/

namespace Constraints

/-! The number of solver steps. The model is for one of the two numbers. -/

structure Steps where
  steps : Nat
  applyDefault : Bool

/-- `CalculateSolverSteps::add` -/
def Steps.add (s : Steps) (override : Nat) : Steps := ⟨max s.steps override, s.applyDefault || override == 0⟩

/-- All calls of `add`, then `finalize`. -/
def solverSteps (default : Nat) (overrides : List Nat) : Nat :=
  let s := overrides.foldl Steps.add ⟨0, false⟩
  if s.applyDefault = true then max s.steps default else s.steps

/-- What an object asks for: 0 is no override. -/
def wanted (default override : Nat) : Nat := if override = 0 then default else override

theorem steps_fold (default : Nat) (overrides : List Nat) (s : Steps) :
    (let r := overrides.foldl Steps.add s
      if r.applyDefault = true then max r.steps default else r.steps) =
    (overrides.map (wanted default)).foldl max (if s.applyDefault = true then max s.steps default else s.steps) := by
  induction overrides generalizing s with
  | nil => rfl
  | cons first rest ih =>
    simp only [List.foldl_cons, List.map_cons]
    refine (ih (s.add first)).trans (congrArg (fun n => (rest.map (wanted default)).foldl max n) ?_)
    obtain ⟨steps, applyDefault⟩ := s
    by_cases h : first = 0 <;> cases applyDefault <;> simp [Steps.add, wanted, h] <;> omega

/-- The result is the highest number that an object asks for, and 0 without objects. -/
theorem solverSteps_eq (default : Nat) (overrides : List Nat) :
    solverSteps default overrides = (overrides.map (wanted default)).foldl max 0 :=
  steps_fold default overrides ⟨0, false⟩

theorem foldl_max_perm {a b : List Nat} (h : a.Perm b) (n : Nat) : a.foldl max n = b.foldl max n := by
  induction h generalizing n with
  | nil => rfl
  | cons x _ ih => exact ih (max n x)
  | swap x y l => exact congrArg (fun n => l.foldl max n) (by omega)
  | trans _ _ ih1 ih2 => exact (ih1 n).trans (ih2 n)

/-- The order of the bodies and constraints does not matter. -/
theorem solverSteps_perm (default : Nat) {a b : List Nat} (h : a.Perm b) :
    solverSteps default a = solverSteps default b := by
  rw [solverSteps_eq, solverSteps_eq]
  exact foldl_max_perm (h.map _) 0

/-! Vectors and matrices -/

@[ext] structure V3 where
  (x y z : Rat)

def add (a b : V3) : V3 := ⟨a.x + b.x, a.y + b.y, a.z + b.z⟩
def sub (a b : V3) : V3 := ⟨a.x - b.x, a.y - b.y, a.z - b.z⟩
def scale (s : Rat) (a : V3) : V3 := ⟨s * a.x, s * a.y, s * a.z⟩
def dot (a b : V3) : Rat := a.x * b.x + a.y * b.y + a.z * b.z
def cross (a b : V3) : V3 := ⟨a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x⟩

/-- The columns, as in `Columns`. -/
structure M3 where
  (x y z : V3)

/-- `multiply_3x3` -/
def M3.transform (m : M3) (v : V3) : V3 := add (add (scale v.x m.x) (scale v.y m.y)) (scale v.z m.z)
def M3.mul (a b : M3) : M3 := ⟨a.transform b.x, a.transform b.y, a.transform b.z⟩
def M3.transposed (m : M3) : M3 := ⟨⟨m.x.x, m.y.x, m.z.x⟩, ⟨m.x.y, m.y.y, m.z.y⟩, ⟨m.x.z, m.y.z, m.z.z⟩⟩
def M3.plus (a b : M3) : M3 := ⟨add a.x b.x, add a.y b.y, add a.z b.z⟩
def diagonal (v : V3) : M3 := ⟨⟨v.x, 0, 0⟩, ⟨0, v.y, 0⟩, ⟨0, 0, v.z⟩⟩
/-- `cross_product`: the matrix of `v ×`. -/
def crossMatrix (v : V3) : M3 := ⟨⟨0, v.z, -v.y⟩, ⟨-v.z, 0, v.x⟩, ⟨v.y, -v.x, 0⟩⟩
def M3.det (m : M3) : Rat := dot m.x (cross m.y m.z)

/-- `try_inversed`, when the determinant is not 0. -/
def M3.inversed (m : M3) : M3 :=
  let r := m.transposed
  ⟨scale (1 / m.det) (cross r.y r.z), scale (1 / m.det) (cross r.z r.x), scale (1 / m.det) (cross r.x r.y)⟩

/-- Compares the components as polynomials. -/
macro "components" : tactic => `(tactic| (
  simp only [V3.ext_iff, M3.transform, M3.mul, M3.transposed, M3.plus, diagonal, crossMatrix, M3.det, add, sub, scale,
    dot, cross] at *
  grind))

theorem inverse_mul {a : Rat} (h : a ≠ 0) : 1 / a * a = 1 := by grind

/-! Two bodies -/

/-- Both are 0 for a body that is not dynamic. The inverse inertia is in world space. -/
structure Body where
  invMass : Rat
  invInertia : M3

@[ext] structure Velocities where
  (v1 w1 v2 w2 : V3)

/-- What an impulse does at a point, and the opposite one on the first body. `r1` and `r2` go from the centers of mass
to the point. -/
def push (b1 b2 : Body) (r1 r2 : V3) (v : Velocities) (impulse : V3) : Velocities :=
  ⟨sub v.v1 (scale b1.invMass impulse), sub v.w1 (b1.invInertia.transform (cross r1 impulse)),
    add v.v2 (scale b2.invMass impulse), add v.w2 (b2.invInertia.transform (cross r2 impulse))⟩

/-- The inertia belongs to the inverse inertia. -/
def Inverse (a b : M3) : Prop := ∀ u, a.transform (b.transform u) = u

def linearMomentum (m1 m2 : Rat) (v : Velocities) : V3 := add (scale m1 v.v1) (scale m2 v.v2)

/-- Around the origin; the centers of mass are at `x1` and `x2`. -/
def angularMomentum (m1 m2 : Rat) (i1 i2 : M3) (x1 x2 : V3) (v : Velocities) : V3 :=
  add (add (cross x1 (scale m1 v.v1)) (i1.transform v.w1)) (add (cross x2 (scale m2 v.v2)) (i2.transform v.w2))

theorem push_linear {b1 b2 : Body} {m1 m2 : Rat} (h1 : m1 * b1.invMass = 1) (h2 : m2 * b2.invMass = 1) (r1 r2 : V3)
    (v : Velocities) (impulse : V3) :
    linearMomentum m1 m2 (push b1 b2 r1 r2 v impulse) = linearMomentum m1 m2 v := by
  simp only [linearMomentum, push]
  components

theorem transform_add (m : M3) (a b : V3) : m.transform (add a b) = add (m.transform a) (m.transform b) := by
  components

theorem transform_sub (m : M3) (a b : V3) : m.transform (sub a b) = sub (m.transform a) (m.transform b) := by
  components

theorem push_angular {b1 b2 : Body} {m1 m2 : Rat} {i1 i2 : M3} (h1 : m1 * b1.invMass = 1) (h2 : m2 * b2.invMass = 1)
    (hi1 : Inverse i1 b1.invInertia) (hi2 : Inverse i2 b2.invInertia)
    {x1 x2 r1 r2 : V3} (point : add x1 r1 = add x2 r2) (v : Velocities) (impulse : V3) :
    angularMomentum m1 m2 i1 i2 x1 x2 (push b1 b2 r1 r2 v impulse) = angularMomentum m1 m2 i1 i2 x1 x2 v := by
  simp only [Inverse] at hi1 hi2
  simp only [angularMomentum, push, transform_add, transform_sub, hi1, hi2]
  generalize i1.transform v.w1 = l1
  generalize i2.transform v.w2 = l2
  clear hi1 hi2
  components

/-! The spring part -/

structure Spring where
  bias : Rat
  softness : Rat

/-- `get_bias` -/
def Spring.getBias (s : Spring) (total : Rat) : Rat := s.softness * total + s.bias

/-- `calculate_spring_properties_with_bias` -/
def hard (bias : Rat) : Spring := ⟨bias, 0⟩

/-- `calculate_spring_properties_with_stiffness_and_damping` -/
def soft (dt bias c stiffness damping : Rat) : Spring :=
  let softness := 1 / (dt * (damping + dt * stiffness))
  ⟨bias + dt * stiffness * softness * c, softness⟩

/-! The axis part -/

structure AxisPart where
  axis : V3
  r1 : V3
  r2 : V3
  /-- `r_x_axis` multiplied with the inverse inertia -/
  i1 : V3
  i2 : V3
  invMass1 : Rat
  invMass2 : Rat
  effectiveMass : Rat
  spring : Spring

/-- `K` in `calculate_with` -/
def invEffectiveMass (b1 b2 : Body) (r1 r2 axis : V3) : Rat :=
  b1.invMass + dot (b1.invInertia.transform (cross r1 axis)) (cross r1 axis) +
    (b2.invMass + dot (b2.invInertia.transform (cross r2 axis)) (cross r2 axis))

/-- `calculate_with` -/
def axisPart (b1 b2 : Body) (r1 r2 axis : V3) (spring : Spring) : AxisPart :=
  ⟨axis, cross r1 axis, cross r2 axis,
    b1.invInertia.transform (cross r1 axis), b2.invInertia.transform (cross r2 axis),
    b1.invMass, b2.invMass, 1 / (invEffectiveMass b1 b2 r1 r2 axis + spring.softness), spring⟩

/-- `apply_velocity_step` -/
def AxisPart.apply (p : AxisPart) (v : Velocities) (lambda : Rat) : Velocities :=
  if lambda = 0 then v
  else ⟨sub v.v1 (scale p.invMass1 (scale lambda p.axis)), sub v.w1 (scale lambda p.i1),
    add v.v2 (scale p.invMass2 (scale lambda p.axis)), add v.w2 (scale lambda p.i2)⟩

/-- How fast the bodies come together along the axis: `-J v`. -/
def AxisPart.speed (p : AxisPart) (v : Velocities) : Rat :=
  dot p.axis (sub v.v1 v.v2) - dot p.r2 v.w2 + dot p.r1 v.w1

def clamp (v low high : Rat) : Rat :=
  let v := if v < low then low else v
  if high < v then high else v

structure State where
  total : Rat
  velocities : Velocities

/-- The impulse of one iteration before the limits. -/
def AxisPart.lambda (p : AxisPart) (s : State) : Rat :=
  p.effectiveMass * (p.speed s.velocities - p.spring.getBias s.total)

/-- `solve_velocity_constraint` -/
def AxisPart.solve (p : AxisPart) (s : State) (limits : Rat × Rat) : State :=
  let total := clamp (s.total + p.lambda s) limits.1 limits.2
  ⟨total, p.apply s.velocities (total - s.total)⟩

/-- `warm_start` -/
def AxisPart.warmStart (p : AxisPart) (s : State) (ratio : Rat) : State :=
  ⟨s.total * ratio, p.apply s.velocities (s.total * ratio)⟩

theorem apply_eq (p : AxisPart) (v : Velocities) (lambda : Rat) : p.apply v lambda =
    ⟨sub v.v1 (scale p.invMass1 (scale lambda p.axis)), sub v.w1 (scale lambda p.i1),
      add v.v2 (scale p.invMass2 (scale lambda p.axis)), add v.w2 (scale lambda p.i2)⟩ := by
  unfold AxisPart.apply
  split
  · next h =>
    subst h
    simp only [Velocities.ext_iff]
    components
  · rfl

theorem apply_apply (p : AxisPart) (v : Velocities) (a b : Rat) : p.apply (p.apply v a) b = p.apply v (a + b) := by
  simp only [apply_eq, Velocities.ext_iff]
  components

theorem axis_push (b1 b2 : Body) (r1 r2 axis : V3) (spring : Spring) (v : Velocities) (lambda : Rat) :
    (axisPart b1 b2 r1 r2 axis spring).apply v lambda = push b1 b2 r1 r2 v (scale lambda axis) := by
  simp only [apply_eq, axisPart, push, Velocities.ext_iff]
  components

theorem speed_apply {b1 b2 : Body} {r1 r2 axis : V3} {spring : Spring} (unit : dot axis axis = 1) (v : Velocities)
    (lambda : Rat) : (axisPart b1 b2 r1 r2 axis spring).speed ((axisPart b1 b2 r1 r2 axis spring).apply v lambda) =
      (axisPart b1 b2 r1 r2 axis spring).speed v - lambda * invEffectiveMass b1 b2 r1 r2 axis := by
  simp only [apply_eq, axisPart, AxisPart.speed, invEffectiveMass]
  generalize b1.invInertia.transform (cross r1 axis) = i1
  generalize b2.invInertia.transform (cross r2 axis) = i2
  generalize cross r1 axis = c1
  generalize cross r2 axis = c2
  components

theorem clamp_inside {v low high : Rat} (h1 : low ≤ v) (h2 : v ≤ high) : clamp v low high = v := by
  unfold clamp
  grind

/-- After an iteration that no limit stops, the speed along the axis is the wanted one. With a hard constraint the
softness is 0, so it is the bias: 0, or the target of a motor. -/
theorem axis_solved {b1 b2 : Body} {r1 r2 axis : V3} {spring : Spring} (unit : dot axis axis = 1)
    (movable : invEffectiveMass b1 b2 r1 r2 axis + spring.softness ≠ 0) {s : State} {limits : Rat × Rat}
    (h1 : limits.1 ≤ s.total + (axisPart b1 b2 r1 r2 axis spring).lambda s)
    (h2 : s.total + (axisPart b1 b2 r1 r2 axis spring).lambda s ≤ limits.2) :
    let p := axisPart b1 b2 r1 r2 axis spring
    p.speed (p.solve s limits).velocities = spring.getBias (p.solve s limits).total := by
  simp only [AxisPart.solve, clamp_inside h1 h2, speed_apply unit]
  clear h1 h2
  have same : (axisPart b1 b2 r1 r2 axis spring).spring = spring := rfl
  have mass : (axisPart b1 b2 r1 r2 axis spring).effectiveMass =
    1 / (invEffectiveMass b1 b2 r1 r2 axis + spring.softness) := rfl
  simp only [AxisPart.lambda, Spring.getBias, same, mass]
  generalize (axisPart b1 b2 r1 r2 axis spring).speed s.velocities = speed
  have one := inverse_mul movable
  generalize 1 / (invEffectiveMass b1 b2 r1 r2 axis + spring.softness) = m at one ⊢
  clear same mass movable
  grind

/-- With a spring, the sum of the impulses is `-dt * (stiffness * c' + damping * v')`: `dt` times the force of the spring
and damper at the end of the step. Here `v'` is the new speed of `c`, with the bias, and `c' = c + dt * v'` its new value.
This is the implicit Euler method. -/
theorem spring_is_implicit_euler {b1 b2 : Body} {r1 r2 axis : V3} {dt bias c stiffness damping : Rat}
    (unit : dot axis axis = 1) (spring : dt * (damping + dt * stiffness) ≠ 0)
    (movable : invEffectiveMass b1 b2 r1 r2 axis + (soft dt bias c stiffness damping).softness ≠ 0) {s : State}
    {limits : Rat × Rat}
    (h1 : limits.1 ≤ s.total + (axisPart b1 b2 r1 r2 axis (soft dt bias c stiffness damping)).lambda s)
    (h2 : s.total + (axisPart b1 b2 r1 r2 axis (soft dt bias c stiffness damping)).lambda s ≤ limits.2) :
    let p := axisPart b1 b2 r1 r2 axis (soft dt bias c stiffness damping)
    let v' := bias - p.speed (p.solve s limits).velocities
    (p.solve s limits).total = -dt * (stiffness * (c + dt * v') + damping * v') := by
  have h := axis_solved unit movable h1 h2
  simp only at h ⊢
  generalize (axisPart b1 b2 r1 r2 axis (soft dt bias c stiffness damping)).solve s limits = after at h ⊢
  generalize (axisPart b1 b2 r1 r2 axis (soft dt bias c stiffness damping)).speed after.velocities = speed at h ⊢
  simp only [Spring.getBias, soft] at h
  have one := inverse_mul spring
  generalize 1 / (dt * (damping + dt * stiffness)) = softness at h one
  clear h1 h2 movable
  grind

/-- Two dynamic bodies keep their momentum when the lever arms go to the same point. -/
theorem axis_momentum {b1 b2 : Body} {m1 m2 : Rat} {i1 i2 : M3} (h1 : m1 * b1.invMass = 1) (h2 : m2 * b2.invMass = 1)
    (hi1 : Inverse i1 b1.invInertia) (hi2 : Inverse i2 b2.invInertia)
    {x1 x2 r1 r2 : V3} (point : add x1 r1 = add x2 r2) (axis : V3) (spring : Spring) (s : State) (limits : Rat × Rat) :
    let after := ((axisPart b1 b2 r1 r2 axis spring).solve s limits).velocities
    linearMomentum m1 m2 after = linearMomentum m1 m2 s.velocities ∧
      angularMomentum m1 m2 i1 i2 x1 x2 after = angularMomentum m1 m2 i1 i2 x1 x2 s.velocities := by
  simp only [AxisPart.solve, axis_push]
  exact ⟨push_linear h1 h2 _ _ _ _, push_angular h1 h2 hi1 hi2 point _ _⟩

theorem clamp_limits (v : Rat) {low high : Rat} (h : low ≤ high) :
    low ≤ clamp v low high ∧ clamp v low high ≤ high := by
  unfold clamp
  grind

/-- The sum of the impulses stays inside the limits. -/
theorem total_in_limits (p : AxisPart) (s : State) {limits : Rat × Rat} (h : limits.1 ≤ limits.2) :
    limits.1 ≤ (p.solve s limits).total ∧ (p.solve s limits).total ≤ limits.2 := clamp_limits _ h

/-- The new sum is the wanted one, or the limit that it is beyond. -/
theorem total_is_nearest (p : AxisPart) (s : State) {limits : Rat × Rat} (h : limits.1 ≤ limits.2) :
    let wanted := s.total + p.lambda s
    let total := (p.solve s limits).total
    wanted < limits.1 ∧ total = limits.1 ∨ limits.1 ≤ wanted ∧ wanted ≤ limits.2 ∧ total = wanted ∨
      limits.2 < wanted ∧ total = limits.2 := by
  simp only [AxisPart.solve, clamp]
  generalize s.total + p.lambda s = wanted
  grind

/-- After a warm start and any iterations, the bodies got exactly the impulse that the part has stored, also when limits
stopped it. -/
theorem total_is_applied (p : AxisPart) (s : State) (ratio : Rat) (iterations : List (Rat × Rat)) :
    let after := iterations.foldl p.solve (p.warmStart s ratio)
    after.velocities = p.apply s.velocities after.total := by
  have step : ∀ (l : List (Rat × Rat)) (t : State), t.velocities = p.apply s.velocities t.total →
      (l.foldl p.solve t).velocities = p.apply s.velocities (l.foldl p.solve t).total := by
    intro l
    induction l with
    | nil => exact fun _ h => h
    | cons limits l ih =>
      refine fun t h => ih _ ?_
      simp only [AxisPart.solve, h, apply_apply]
      exact congrArg (p.apply s.velocities) (by grind)
  exact step iterations _ rfl

/-! The point part -/

structure PointPart where
  r1 : V3
  r2 : V3
  /-- The inverse inertia multiplied with the matrix of `r ×` -/
  i1 : M3
  i2 : M3
  invMass1 : Rat
  invMass2 : Rat
  effectiveMass : M3

/-- `add_body` -/
def angularPart (b : Body) (r : V3) : M3 := ((crossMatrix r).mul b.invInertia).mul (crossMatrix r).transposed

/-- `K` in `calculate` -/
def pointInvEffectiveMass (b1 b2 : Body) (r1 r2 : V3) : M3 :=
  ((angularPart b1 r1).plus (angularPart b2 r2)).plus
    (diagonal ⟨b1.invMass + b2.invMass, b1.invMass + b2.invMass, b1.invMass + b2.invMass⟩)

/-- `calculate` -/
def pointPart (b1 b2 : Body) (r1 r2 : V3) : PointPart :=
  ⟨r1, r2, b1.invInertia.mul (crossMatrix r1), b2.invInertia.mul (crossMatrix r2), b1.invMass, b2.invMass,
    (pointInvEffectiveMass b1 b2 r1 r2).inversed⟩

/-- `apply_velocity_step` -/
def PointPart.apply (p : PointPart) (v : Velocities) (lambda : V3) : Velocities :=
  ⟨sub v.v1 (scale p.invMass1 lambda), sub v.w1 (p.i1.transform lambda),
    add v.v2 (scale p.invMass2 lambda), add v.w2 (p.i2.transform lambda)⟩

/-- The velocity of the point on the first body, without that on the second. -/
def PointPart.speed (p : PointPart) (v : Velocities) : V3 :=
  add (sub (sub v.v1 (cross p.r1 v.w1)) v.v2) (cross p.r2 v.w2)

structure PointState where
  total : V3
  velocities : Velocities

/-- `solve_velocity_constraint` -/
def PointPart.solve (p : PointPart) (s : PointState) : PointState :=
  let lambda := p.effectiveMass.transform (p.speed s.velocities)
  ⟨add s.total lambda, p.apply s.velocities lambda⟩

/-- `warm_start` -/
def PointPart.warmStart (p : PointPart) (s : PointState) (ratio : Rat) : PointState :=
  ⟨scale ratio s.total, p.apply s.velocities (scale ratio s.total)⟩

theorem point_push (b1 b2 : Body) (r1 r2 : V3) (v : Velocities) (lambda : V3) :
    (pointPart b1 b2 r1 r2).apply v lambda = push b1 b2 r1 r2 v lambda := by
  simp only [PointPart.apply, pointPart, push, Velocities.ext_iff]
  components

theorem transform_inversed {m : M3} (h : m.det ≠ 0) (v : V3) : m.transform (m.inversed.transform v) = v := by
  have one := inverse_mul h
  simp only [M3.inversed]
  generalize 1 / m.det = d at one ⊢
  clear h
  components

theorem angularPart_transform (b : Body) (r v : V3) :
    (angularPart b r).transform v = sub ⟨0, 0, 0⟩ (cross r (b.invInertia.transform (cross r v))) := by
  unfold angularPart
  components

theorem point_speed_apply (b1 b2 : Body) (r1 r2 : V3) (v : Velocities) (lambda : V3) :
    (pointPart b1 b2 r1 r2).speed ((pointPart b1 b2 r1 r2).apply v lambda) =
      sub ((pointPart b1 b2 r1 r2).speed v) ((pointInvEffectiveMass b1 b2 r1 r2).transform lambda) := by
  have sum : (pointInvEffectiveMass b1 b2 r1 r2).transform lambda =
      add (add ((angularPart b1 r1).transform lambda) ((angularPart b2 r2).transform lambda))
        (scale (b1.invMass + b2.invMass) lambda) := by
    unfold pointInvEffectiveMass
    generalize angularPart b1 r1 = a1
    generalize angularPart b2 r2 = a2
    components
  rw [sum, angularPart_transform, angularPart_transform, point_push]
  simp only [push, PointPart.speed, pointPart]
  generalize b1.invInertia.transform (cross r1 lambda) = l1
  generalize b2.invInertia.transform (cross r2 lambda) = l2
  components

/-- After an iteration the point has the same velocity on both bodies. -/
theorem point_solved {b1 b2 : Body} {r1 r2 : V3} (movable : (pointInvEffectiveMass b1 b2 r1 r2).det ≠ 0)
    (s : PointState) :
    (pointPart b1 b2 r1 r2).speed ((pointPart b1 b2 r1 r2).solve s).velocities = ⟨0, 0, 0⟩ := by
  simp only [PointPart.solve, point_speed_apply]
  rw [show (pointPart b1 b2 r1 r2).effectiveMass = (pointInvEffectiveMass b1 b2 r1 r2).inversed from rfl,
    transform_inversed movable]
  generalize (pointPart b1 b2 r1 r2).speed s.velocities = speed
  components

/-- As `axis_momentum`. -/
theorem point_momentum {b1 b2 : Body} {m1 m2 : Rat} {i1 i2 : M3} (h1 : m1 * b1.invMass = 1) (h2 : m2 * b2.invMass = 1)
    (hi1 : Inverse i1 b1.invInertia) (hi2 : Inverse i2 b2.invInertia)
    {x1 x2 r1 r2 : V3} (point : add x1 r1 = add x2 r2) (s : PointState) :
    let after := ((pointPart b1 b2 r1 r2).solve s).velocities
    linearMomentum m1 m2 after = linearMomentum m1 m2 s.velocities ∧
      angularMomentum m1 m2 i1 i2 x1 x2 after = angularMomentum m1 m2 i1 i2 x1 x2 s.velocities := by
  simp only [PointPart.solve, point_push]
  exact ⟨push_linear h1 h2 _ _ _ _, push_angular h1 h2 hi1 hi2 point _ _⟩

/-- As `total_is_applied`: a warm start, then `n` iterations. -/
theorem point_total_is_applied (p : PointPart) (s : PointState) (ratio : Rat) (n : Nat) :
    let after := (List.range n).foldl (fun t _ => p.solve t) (p.warmStart s ratio)
    after.velocities = p.apply s.velocities after.total := by
  have both : ∀ (v : Velocities) (a b : V3), p.apply (p.apply v a) b = p.apply v (add a b) := by
    intro v a b
    simp only [PointPart.apply, Velocities.ext_iff]
    components
  have step : ∀ (l : List Nat) (t : PointState), t.velocities = p.apply s.velocities t.total →
      (l.foldl (fun t _ => p.solve t) t).velocities =
        p.apply s.velocities (l.foldl (fun t _ => p.solve t) t).total := by
    intro l
    induction l with
    | nil => exact fun _ h => h
    | cons _ l ih =>
      refine fun t h => ih _ ?_
      simp only [PointPart.solve, h, both]
  exact step _ _ rfl

end Constraints
