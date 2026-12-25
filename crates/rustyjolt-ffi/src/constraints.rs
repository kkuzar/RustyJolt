// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Constraints between two bodies.

use crate::types::*;
use crate::world::World;
use rustyjolt::math;
use rustyjolt::physics as jolt;
use rustyjolt::physics::{
    BodyID, BodyRef, EConstraintSpace, EMotorState, ESpringMode, PhysicsStepListener, TwoBodyConstraint,
};
use std::any::Any;
use std::collections::{BTreeMap, BTreeSet};
use std::f32::consts::PI;
use std::sync::{Arc, PoisonError};

/// For the position of a path and its points (m).
const MAX_PATH: f32 = 1.0e3;
/// For a matrix of 3 by 3 numbers with a trace of 1 that the solver inverts: the determinant has an error of about 1e-8.
const MIN_DETERMINANT: f32 = 1.0e-7;
/// The same for its smallest eigenvalue: the numbers of the matrix have an error of about 1e-6.
const MIN_EIGENVALUE: f32 = 2.0e-5;
/// The product of 3 of these numbers must fit into an `f32` (1/kg, and 1/(kg m²) for the inertia). This is also so when the
/// points move apart in a step.
const MAX_INVERSE_MASS: f32 = 1.0e12;
/// For body 1 of a slider or a path (1/(kg m²)).
const MAX_INVERSE_INERTIA: f32 = 1.0e8;
/// How far apart the two points can be in a step, relative to the radius of gyration of a body.
const MAX_DISTANCE_RATIO: f32 = 1.0e6;
/// The same in m.
const MAX_DISTANCE: f32 = 1.0e5;
/// For the change of a velocity by the impulse of a constraint in one step (m/s, rad/s).
const MAX_IMPULSE: f32 = 1.0e8;
/// For limits and targets (m).
const MAX_LENGTH: f32 = 1.0e4;

/// What the world knows about its constraints.
#[derive(Default)]
pub(crate) struct Constraints {
    entries: BTreeMap<u64, Entry>,
    /// Each body with its constraints.
    of_body: BTreeSet<(BodyID, u64)>,
    num_added: u32,
}

#[derive(Clone)]
pub(crate) struct Entry {
    id: jolt::ConstraintId,
    /// Body 1 and 2, then body 1 of the two hinges of a gear. The world has an invalid ID.
    bodies: [BodyID; 4],
    /// What the user wants. The engine has `false` also while the constraint pauses.
    enabled: bool,
    /// The engine has it only while the constraint is enabled.
    listener: Arc<dyn PhysicsStepListener>,
}

/// Turns a constraint off before a collision step when the solver cannot calculate it, and on again. With a listener, the
/// engine also makes a full step when all bodies sleep.
struct Check {
    id: jolt::ConstraintId,
    bodies: [BodyID; 2],
    /// The fixed points and the ratio of a pulley.
    pulley: Option<([math::RVec3; 2], f32)>,
}

impl PhysicsStepListener for Check {
    fn on_step(&self, context: &jolt::StepListenerContext) {
        let body =
            |id: BodyID| if id.is_invalid() { Some(jolt::Body::fixed_to_world()) } else { context.step.body(id) };
        let [Some(body1), Some(body2)] = self.bodies.map(body) else { return };
        // The engine does not solve it when both sleep
        if !body1.is_active() && !body2.is_active() {
            return;
        }
        context.with_constraint(self.id, |constraint| {
            let bodies = [body1, body2];
            let is_near = is_near(constraint, bodies, self.pulley);
            constraint.base_mut().enabled = is_near;
            if !is_near || !has_good_impulses(constraint, bodies) {
                constraint.reset_warm_start();
            }
        });
    }
}

/// Where a constraint holds a body.
#[derive(Clone, Copy, Debug, uniffi::Record)]
pub struct ConstraintFrame {
    /// The point.
    pub point: RVec3,
    /// The axis with length 1: of a hinge, a slider, or the twist. X of a fixed or six-DOF constraint.
    pub axis: Vec3,
    /// Perpendicular to `axis`, with length 1: where the angle is 0, the plane axis of a swing-twist constraint, or Y of a
    /// fixed or six-DOF constraint. Without it, it is any.
    #[uniffi(default)]
    pub normal: Option<Vec3>,
}

/// A minimum and a maximum.
#[derive(Clone, Copy, Debug, PartialEq, uniffi::Record)]
#[allow(missing_docs)]
pub struct Limits {
    pub min: f32,
    pub max: f32,
}

/// What the numbers of a [`Spring`] are.
#[derive(Clone, Copy, Debug, PartialEq, Eq, uniffi::Enum)]
pub enum SpringMode {
    /// The frequency (Hz) and the ratio of damping, 1 is critical.
    Frequency,
    /// N/m and N s/m, or N m/rad and N m s/rad.
    Stiffness,
    /// As `Stiffness`, divided by the mass or inertia.
    MassNormalizedStiffness,
}

/// Makes a limit or a motor soft. A limit with a stiffness of 0 is hard, and a motor for a position then does nothing.
#[derive(Clone, Copy, Debug, uniffi::Record)]
pub struct Spring {
    /// What the numbers are.
    pub mode: SpringMode,
    /// The frequency or stiffness: 0, or from 0.01 to 1e3 Hz or 1e12.
    pub stiffness: f32,
    /// 0, or from 0.01 to 1e3 for a ratio or 1e12.
    pub damping: f32,
}

/// The strength of a motor.
#[derive(Clone, Copy, Debug, Default, uniffi::Record)]
pub struct MotorSettings {
    /// How it goes to a position: by default 2 Hz with critical damping.
    #[uniffi(default)]
    pub spring: Option<Spring>,
    /// The force (N) or torque (N m): the minimum is at most 0 and the maximum at least 0. By default it has no limits.
    #[uniffi(default)]
    pub force: Option<Limits>,
}

/// What a motor does.
#[derive(Clone, Copy, Debug, PartialEq, Eq, uniffi::Enum)]
#[allow(missing_docs)]
pub enum MotorState {
    /// Nothing, then the friction works.
    Off,
    Velocity,
    Position,
    PositionAndVelocity,
}

/// Holds two bodies together as they are, or so that the two frames are equal.
#[derive(Clone, Copy, Debug, uniffi::Record)]
#[allow(missing_docs)]
pub struct FixedSettings {
    #[uniffi(default)]
    pub frame1: Option<ConstraintFrame>,
    /// By default `frame1`. With `is_local` it must be there.
    #[uniffi(default)]
    pub frame2: Option<ConstraintFrame>,
}

/// Holds two points together.
#[derive(Clone, Copy, Debug, uniffi::Record)]
#[allow(missing_docs)]
pub struct PointSettings {
    pub point1: RVec3,
    /// By default `point1`.
    #[uniffi(default)]
    pub point2: Option<RVec3>,
}

/// Limits the distance of two points.
#[derive(Clone, Copy, Debug, uniffi::Record)]
#[allow(missing_docs)]
pub struct DistanceSettings {
    pub point1: RVec3,
    pub point2: RVec3,
    /// By default the distance at the start.
    #[uniffi(default)]
    pub limits: Option<Limits>,
    #[uniffi(default)]
    pub limits_spring: Option<Spring>,
}

/// Holds two points together and limits the angle between the axes.
#[derive(Clone, Copy, Debug, uniffi::Record)]
#[allow(missing_docs)]
pub struct ConeSettings {
    pub frame1: ConstraintFrame,
    /// By default `frame1`. With `is_local` it must be there.
    #[uniffi(default)]
    pub frame2: Option<ConstraintFrame>,
    /// From 0 to π.
    pub half_angle: f32,
}

/// A hinge, which only turns around the axis (rad, N m), or a slider, which only moves along it (m, N).
#[derive(Clone, Copy, Debug, uniffi::Record)]
#[allow(missing_docs)]
pub struct AxisSettings {
    pub frame1: ConstraintFrame,
    /// By default `frame1`, so that the constraint starts at 0. With `is_local` it must be there.
    #[uniffi(default)]
    pub frame2: Option<ConstraintFrame>,
    /// 0 must be inside. By default it has no limits.
    #[uniffi(default)]
    pub limits: Option<Limits>,
    #[uniffi(default)]
    pub limits_spring: Option<Spring>,
    /// When the motor is off.
    #[uniffi(default = 0.0)]
    pub max_friction: f32,
    #[uniffi(default)]
    pub motor: Option<MotorSettings>,
}

/// Holds two points together and limits the swing and the twist: for shoulders and hips.
#[derive(Clone, Copy, Debug, uniffi::Record)]
#[allow(missing_docs)]
pub struct SwingTwistSettings {
    pub frame1: ConstraintFrame,
    /// By default `frame1`. With `is_local` it must be there.
    #[uniffi(default)]
    pub frame2: Option<ConstraintFrame>,
    /// The swing around the plane axis, from 0 to π.
    pub normal_half_angle: f32,
    /// The swing around the third axis, which is perpendicular to the twist and the plane axis, from 0 to π.
    pub plane_half_angle: f32,
    /// The twist, from -π to π.
    pub twist: Limits,
    /// If the limits of the swing are a pyramid and not a cone.
    #[uniffi(default = false)]
    pub is_pyramid: bool,
    /// In N m, when a motor is off.
    #[uniffi(default = 0.0)]
    pub max_friction: f32,
    #[uniffi(default)]
    pub twist_motor: Option<MotorSettings>,
    #[uniffi(default)]
    pub swing_motor: Option<MotorSettings>,
}

/// Limits each axis on its own. The lists have the 3 axes of the translation (m, N) and then those of the rotation (rad,
/// N m).
#[derive(Clone, Debug, uniffi::Record)]
#[allow(missing_docs)]
pub struct SixDofSettings {
    pub frame1: ConstraintFrame,
    /// By default `frame1`. With `is_local` it must be there.
    #[uniffi(default)]
    pub frame2: Option<ConstraintFrame>,
    /// 6 limits. An axis without limits is free, and one with 0 and 0 is fixed. With a cone the last two are symmetric.
    pub limits: Vec<Option<Limits>>,
    /// None, or 3 for the translation.
    #[uniffi(default = [])]
    pub limit_springs: Vec<Option<Spring>>,
    /// If the limits of the swing are a pyramid and not a cone.
    #[uniffi(default = false)]
    pub is_pyramid: bool,
    /// None or 6, when the motor of the axis is off.
    #[uniffi(default = [])]
    pub max_friction: Vec<f32>,
    /// None or 6.
    #[uniffi(default = [])]
    pub motors: Vec<MotorSettings>,
}

/// A point of a path, which is a Hermite spline.
#[derive(Clone, Copy, Debug, uniffi::Record)]
pub struct PathPoint {
    /// The position.
    pub position: Vec3,
    /// The direction. Its length is about the distance of the points: a longer one makes a wider curve.
    pub tangent: Vec3,
    /// Perpendicular to the path, with any length.
    pub normal: Vec3,
}

/// How a path limits the rotation of body 2.
#[derive(Clone, Copy, Debug, PartialEq, Eq, uniffi::Enum)]
pub enum PathRotation {
    /// It does not.
    Free,
    /// It turns only around the tangent.
    AroundTangent,
    /// It turns only around the normal.
    AroundNormal,
    /// It turns only around the third axis.
    AroundBinormal,
    /// It turns with the path.
    FollowsPath,
    /// It turns only with body 1.
    Fixed,
}

/// Moves body 2 along a path that body 1 has. `is_local` changes nothing here.
#[derive(Clone, Debug, uniffi::Record)]
pub struct PathSettings {
    /// 2 to 10000 points.
    pub points: Vec<PathPoint>,
    /// If the last point goes on to the first. They must be different.
    #[uniffi(default = false)]
    pub is_looping: bool,
    /// Where the path is relative to the origin of body 1.
    #[uniffi(default)]
    pub position: Vec3,
    /// Its rotation relative to body 1.
    #[uniffi(default)]
    pub rotation: Quat,
    /// Where body 2 is now: 1.5 is between the points 1 and 2, counted from 0.
    #[uniffi(default = 0.0)]
    pub fraction: f32,
    /// How it limits the rotation.
    pub rotation_type: PathRotation,
    /// In N, when the motor is off.
    #[uniffi(default = 0.0)]
    pub max_friction: f32,
    /// Along the path.
    #[uniffi(default)]
    pub motor: Option<MotorSettings>,
}

/// A rope over two fixed points. Its length is `distance1 + ratio * distance2`.
#[derive(Clone, Copy, Debug, uniffi::Record)]
#[allow(missing_docs)]
pub struct PulleySettings {
    pub point1: RVec3,
    /// Always in the world.
    pub fixed_point1: RVec3,
    pub point2: RVec3,
    /// Always in the world.
    pub fixed_point2: RVec3,
    /// From 0.01 to 100.
    #[uniffi(default = 1.0)]
    pub ratio: f32,
    /// By default from 0 to the length at the start.
    #[uniffi(default)]
    pub limits: Option<Limits>,
}

/// Two gears, or a gear (body 1) and a rack (body 2). Both bodies must be dynamic, and each needs its own hinge or slider.
#[derive(Clone, Copy, Debug, uniffi::Record)]
pub struct GearSettings {
    /// The axis of the first gear, with length 1.
    pub axis1: Vec3,
    /// The axis of the second gear, or the direction of the rack.
    pub axis2: Vec3,
    /// From 1e-3 to 1e3, or negative. Gears: `rotation1 = -ratio * rotation2`. Rack: `rotation1 = ratio * translation2`.
    pub ratio: f32,
    /// The ID of the hinge of body 1. With both IDs the teeth do not drift. Body 2 of each must be the one of the gear or
    /// rack, and its body 1 must not be dynamic.
    #[uniffi(default)]
    pub constraint1: Option<u64>,
    /// The ID of the hinge or slider of body 2.
    #[uniffi(default)]
    pub constraint2: Option<u64>,
}

/// The 12 constraints.
#[derive(Clone, Debug, uniffi::Enum)]
#[allow(missing_docs)]
pub enum ConstraintKind {
    Fixed(FixedSettings),
    Point(PointSettings),
    Distance(DistanceSettings),
    Cone(ConeSettings),
    Hinge(AxisSettings),
    Slider(AxisSettings),
    SwingTwist(SwingTwistSettings),
    SixDof(SixDofSettings),
    Path(PathSettings),
    Pulley(PulleySettings),
    Gear(GearSettings),
    RackAndPinion(GearSettings),
}

/// The arguments of [`World::add_constraint`].
#[derive(Clone, Debug, uniffi::Record)]
pub struct ConstraintSettings {
    /// What it does.
    pub kind: ConstraintKind,
    /// The first body, or none for the world. One of the two must be dynamic.
    pub body1: Option<u64>,
    /// The second body, or none for the world.
    pub body2: Option<u64>,
    /// If points and axes are relative to the center of mass of their body, and not in the world. Then both frames or points
    /// must be there.
    #[uniffi(default = false)]
    pub is_local: bool,
    /// If it works.
    #[uniffi(default = true)]
    pub is_enabled: bool,
    /// The step solves a higher one later, so it wins.
    #[uniffi(default = 0)]
    pub priority: u32,
    /// The iterations for the velocity of all bodies that are connected: 0 is the default, 10. More is stiffer and slower.
    #[uniffi(default = 0)]
    pub num_velocity_steps: u8,
    /// The iterations for the position: 0 is the default, 2.
    #[uniffi(default = 0)]
    pub num_position_steps: u8,
}

/// All motors of a swing-twist or six-DOF constraint. The axes are those of the frame of body 1 for the translation, and of
/// body 2 for the rotation.
#[derive(Clone, Debug, uniffi::Record)]
pub struct MotorTargets {
    /// Six-DOF: 6, in the order of its lists. Swing-twist: 2, the twist and the swing.
    pub states: Vec<MotorState>,
    /// In m, at most 1e4. Not for swing-twist.
    #[uniffi(default)]
    pub position: Vec3,
    /// From the frame of body 1 to that of body 2. It is moved into the limits.
    #[uniffi(default)]
    pub rotation: Quat,
    /// In m/s, at most 1e5. Not for swing-twist.
    #[uniffi(default)]
    pub velocity: Vec3,
    /// In rad/s, at most 1e5.
    #[uniffi(default)]
    pub angular_velocity: Vec3,
}

/// What a constraint is doing. The impulses (N s, N m s) are those of the last step: divided by its time they are the force,
/// for example to break the constraint when it is too large. A number that the constraint does not have is 0.
#[derive(Clone, Copy, Debug, Default, PartialEq, uniffi::Record)]
pub struct ConstraintState {
    /// What the settings or [`World::set_constraint_enabled`] say.
    pub is_enabled: bool,
    /// If it did nothing in the last step, because its bodies were too far apart, or because [`World::set_limits`] locked a body that is too thin for it.
    pub is_paused: bool,
    /// Hinge: the angle. Slider: the position. Path: the fraction. Distance and pulley: the length.
    pub value: f32,
    /// Six-DOF: the position of body 2 in the frame of body 1.
    pub position: Vec3,
    /// Six-DOF and swing-twist: the rotation from the frame of body 1 to that of body 2.
    pub rotation: Quat,
    /// What holds the points together. Slider and path: X and Y are the two directions beside the axis.
    pub linear_impulse: Vec3,
    /// What holds the rotation. Hinge: X and Y. One axis, and also gears: X.
    pub angular_impulse: Vec3,
    /// What the limits of a hinge (N m s), a slider or a path (N s) do.
    pub limit_impulse: f32,
    /// The motor or friction of a slider or path (X), or a six-DOF constraint (each axis).
    pub motor_impulse: Vec3,
    /// The motor or friction of the rotation of a hinge (X), six-DOF (each axis) or swing-twist constraint (twist, then
    /// swing).
    pub motor_angular_impulse: Vec3,
}

impl Default for Quat {
    fn default() -> Self {
        math::Quat::identity().into()
    }
}

/// The axis, with exactly the length 1.
pub(crate) fn axis(axis: Vec3) -> Result<math::Vec3> {
    let axis = axis.checked(2.0, "an axis")?;
    check(axis.is_normalized(1.0e-4), "the length of an axis is not 1")?;
    Ok(axis.normalized())
}

impl ConstraintFrame {
    fn checked(self) -> Result<(math::RVec3, math::Vec3, math::Vec3)> {
        let x = axis(self.axis)?;
        let Some(normal) = self.normal else {
            return Ok((self.point.checked("point")?, x, x.get_normalized_perpendicular()));
        };
        let y = axis(normal)?;
        check(x.dot(y).abs() < 1.0e-3, "a normal is not perpendicular to its axis")?;
        Ok((self.point.checked("point")?, x, (y - x.dot(y) * x).normalized()))
    }
}

impl Limits {
    fn checked(self, range: Limits) -> Result<Self> {
        let Limits { min, max } = self;
        let is_valid = range.min <= min && min <= max && max <= range.max;
        check(is_valid, &format!("limits: not {} <= min <= max <= {}", range.min, range.max))?;
        Ok(self)
    }

    /// For a hinge or a slider.
    fn around_zero(limits: Option<Self>, max: f32, free: f32) -> Result<Self> {
        let Some(limits) = limits else { return Ok(symmetric(free)) };
        check(limits.min <= 0.0 && limits.max >= 0.0, "0 is not inside of the limits")?;
        limits.checked(symmetric(max))
    }

    /// For one axis of a six-DOF constraint.
    fn of_axis(limits: Option<Self>, i: usize, is_pyramid: bool) -> Result<Self> {
        let Some(limits) = limits else { return Ok(symmetric(f32::MAX)) };
        check(i < 4 || is_pyramid || limits.min == -limits.max, "the limits of a cone are not symmetric")?;
        limits.checked(symmetric(if i < 3 { MAX_LENGTH } else { PI }))
    }
}

fn symmetric(max: f32) -> Limits {
    Limits { min: -max, max }
}

const LENGTHS: Limits = Limits { min: 0.0, max: MAX_LENGTH };

pub(crate) fn spring(spring: Option<Spring>) -> Result<jolt::SpringSettings> {
    let Some(Spring { mode, stiffness, damping }) = spring else { return Ok(jolt::SpringSettings::default()) };
    let (mode, max) = match mode {
        SpringMode::Frequency => (ESpringMode::FrequencyAndDamping, 1.0e3),
        SpringMode::Stiffness => (ESpringMode::StiffnessAndDamping, 1.0e12),
        SpringMode::MassNormalizedStiffness => (ESpringMode::MassNormalizedStiffnessAndDamping, 1.0e12),
    };
    for value in [stiffness, damping].into_iter().filter(|&value| value != 0.0) {
        check_range(value, 0.01..=max, "a number of a spring")?;
    }
    Ok(jolt::SpringSettings::new(mode, stiffness, damping))
}

fn motor(motor: Option<MotorSettings>) -> Result<jolt::MotorSettings> {
    let motor = motor.unwrap_or_default();
    let mut settings = jolt::MotorSettings::default();
    if motor.spring.is_some() {
        settings.spring_settings = spring(motor.spring)?;
    }
    let Limits { min, max } = Limits::around_zero(motor.force, f32::MAX, f32::MAX)?;
    settings.set_force_limits(min, max);
    settings.set_torque_limits(min, max);
    Ok(settings)
}

fn friction(friction: f32) -> Result<f32> {
    check_range(friction, 0.0..=f32::MAX, "max_friction")
}

fn half_angle(angle: f32) -> Result<f32> {
    check_range(angle, 0.0..=PI, "a half angle")
}

fn ratio(ratio: f32) -> Result<f32> {
    check_range(ratio.abs(), 1.0e-3..=1.0e3, "ratio")?;
    Ok(ratio)
}

impl From<MotorState> for EMotorState {
    fn from(state: MotorState) -> Self {
        match state {
            MotorState::Off => Self::Off,
            MotorState::Velocity => Self::Velocity,
            MotorState::Position => Self::Position,
            MotorState::PositionAndVelocity => Self::PositionAndVelocity,
        }
    }
}

impl PathSettings {
    /// Checks that the path has a direction everywhere, and that the normal is never parallel to it.
    fn path(&self) -> Result<jolt::PathConstraintPathHermite> {
        let n = self.points.len();
        check((2..=10_000).contains(&n), "a path has fewer than 2 or more than 10000 points")?;
        let mut path = jolt::PathConstraintPathHermite { is_looping: self.is_looping, ..Default::default() };
        for point in &self.points {
            let position = point.position.checked(MAX_PATH.into(), "the position of a point of a path")?;
            let tangent = point.tangent.checked(MAX_LENGTH.into(), "the tangent of a point of a path")?;
            let normal = point.normal.checked(MAX_LENGTH.into(), "the normal of a point of a path")?;
            path.add_point(position, tangent, normal.normalized_or(math::Vec3::zero()));
        }
        for i in 0..if self.is_looping { n } else { n - 1 } {
            let (p1, p2) = (&path.points[i], &path.points[(i + 1) % n]);
            // The direction of the segment is a Bezier curve with these 3 points, and its product with the normal is one
            // with the 4 points of `products`. Such a curve is inside of the hull of its points.
            let middle = 3.0 * (p2.position - p1.position) - p1.tangent - p2.tangent;
            let products = [
                p1.normal.cross(p1.tangent),
                (2.0 * p1.normal.cross(middle) + p2.normal.cross(p1.tangent)) / 3.0,
                (p1.normal.cross(p2.tangent) + 2.0 * p2.normal.cross(middle)) / 3.0,
                p2.normal.cross(p2.tangent),
            ];
            let sum = products[0] + products[1] + products[2] + products[3];
            let direction = sum.normalized_or(math::Vec3::zero());
            let is_valid = products.iter().all(|p| p.dot(direction) > 1.0e-3 * sum.length());
            check(is_valid, &format!("the path or its normal turns too far after point {i}: add points there"))?;
        }
        Ok(path)
    }
}

/// Two frames, the second is by default the first.
fn frames(
    frame1: ConstraintFrame,
    frame2: Option<ConstraintFrame>,
    is_local: bool,
) -> Result<[(math::RVec3, math::Vec3, math::Vec3); 2]> {
    Ok([frame1.checked()?, second(frame1, frame2, is_local)?.checked()?])
}

fn second<T>(first: T, second: Option<T>, is_local: bool) -> Result<T> {
    check(second.is_some() || !is_local, "is_local needs a second frame or point")?;
    Ok(second.unwrap_or(first))
}

/// The list, or `n` times the default when it is empty.
fn list<const N: usize, T: Copy, U>(list: &[T], default: T, check: impl Fn(T) -> Result<U>) -> Result<[U; N]> {
    let list = if list.is_empty() { &[default; N][..] } else { list };
    let values = list.iter().map(|&value| check(value)).collect::<Result<Vec<U>>>()?;
    values.try_into().map_err(|_| invalid(format!("a list of a constraint does not have {N} entries")))
}

impl ConstraintSettings {
    fn checked(&self) -> Result<Box<dyn jolt::TwoBodyConstraintSettings>> {
        let base = jolt::TwoBodyConstraintSettingsBase {
            base: jolt::ConstraintSettingsBase {
                enabled: self.is_enabled,
                constraint_priority: self.priority,
                num_velocity_steps_override: self.num_velocity_steps.into(),
                num_position_steps_override: self.num_position_steps.into(),
                ..Default::default()
            },
        };
        let space = if self.is_local { EConstraintSpace::LocalToBodyCOM } else { EConstraintSpace::WorldSpace };
        Ok(match &self.kind {
            ConstraintKind::Fixed(FixedSettings { frame1: None, frame2 }) => {
                check(!self.is_local && frame2.is_none(), "frame1 is not there")?;
                Box::new(jolt::FixedConstraintSettings { base, auto_detect_point: true, ..Default::default() })
            }
            &ConstraintKind::Fixed(FixedSettings { frame1: Some(frame1), frame2 }) => {
                let [(point1, axis_x1, axis_y1), (point2, axis_x2, axis_y2)] = frames(frame1, frame2, self.is_local)?;
                Box::new(jolt::FixedConstraintSettings {
                    base,
                    space,
                    auto_detect_point: false,
                    point1,
                    axis_x1,
                    axis_y1,
                    point2,
                    axis_x2,
                    axis_y2,
                })
            }
            ConstraintKind::Point(s) => {
                let (point1, point2) =
                    (s.point1.checked("point1")?, second(s.point1, s.point2, self.is_local)?.checked("point2")?);
                Box::new(jolt::PointConstraintSettings { base, space, point1, point2 })
            }
            ConstraintKind::Distance(s) => {
                // The engine takes the distance for a negative number
                let limits = s.limits.map_or(Ok(Limits { min: -1.0, max: -1.0 }), |limits| limits.checked(LENGTHS))?;
                Box::new(jolt::DistanceConstraintSettings {
                    base,
                    space,
                    point1: s.point1.checked("point1")?,
                    point2: s.point2.checked("point2")?,
                    min_distance: limits.min,
                    max_distance: limits.max,
                    limits_spring_settings: spring(s.limits_spring)?,
                })
            }
            ConstraintKind::Cone(s) => {
                let [(point1, twist_axis1, _), (point2, twist_axis2, _)] = frames(s.frame1, s.frame2, self.is_local)?;
                let half_cone_angle = half_angle(s.half_angle)?;
                Box::new(jolt::ConeConstraintSettings {
                    base,
                    space,
                    point1,
                    twist_axis1,
                    point2,
                    twist_axis2,
                    half_cone_angle,
                })
            }
            ConstraintKind::Hinge(s) => {
                let [(point1, hinge_axis1, normal_axis1), (point2, hinge_axis2, normal_axis2)] =
                    frames(s.frame1, s.frame2, self.is_local)?;
                let limits = Limits::around_zero(s.limits, PI, PI)?;
                let limits_spring_settings = spring(s.limits_spring)?;
                check(limits.min < limits.max || limits_spring_settings.has_stiffness(), "use a fixed constraint")?;
                Box::new(jolt::HingeConstraintSettings {
                    base,
                    space,
                    point1,
                    hinge_axis1,
                    normal_axis1,
                    point2,
                    hinge_axis2,
                    normal_axis2,
                    limits_min: limits.min,
                    limits_max: limits.max,
                    limits_spring_settings,
                    max_friction_torque: friction(s.max_friction)?,
                    motor_settings: motor(s.motor)?,
                })
            }
            ConstraintKind::Slider(s) => {
                let [(point1, slider_axis1, normal_axis1), (point2, slider_axis2, normal_axis2)] =
                    frames(s.frame1, s.frame2, self.is_local)?;
                let limits = Limits::around_zero(s.limits, MAX_LENGTH, f32::MAX)?;
                let limits_spring_settings = spring(s.limits_spring)?;
                check(limits.min < limits.max || limits_spring_settings.has_stiffness(), "use a fixed constraint")?;
                Box::new(jolt::SliderConstraintSettings {
                    base,
                    space,
                    auto_detect_point: false,
                    point1,
                    slider_axis1,
                    normal_axis1,
                    point2,
                    slider_axis2,
                    normal_axis2,
                    limits_min: limits.min,
                    limits_max: limits.max,
                    limits_spring_settings,
                    max_friction_force: friction(s.max_friction)?,
                    motor_settings: motor(s.motor)?,
                })
            }
            ConstraintKind::SwingTwist(s) => {
                let [(position1, twist_axis1, plane_axis1), (position2, twist_axis2, plane_axis2)] =
                    frames(s.frame1, s.frame2, self.is_local)?;
                let twist = s.twist.checked(symmetric(PI))?;
                Box::new(jolt::SwingTwistConstraintSettings {
                    base,
                    space,
                    position1,
                    twist_axis1,
                    plane_axis1,
                    position2,
                    twist_axis2,
                    plane_axis2,
                    swing_type: swing_type(s.is_pyramid),
                    normal_half_cone_angle: half_angle(s.normal_half_angle)?,
                    plane_half_cone_angle: half_angle(s.plane_half_angle)?,
                    twist_min_angle: twist.min,
                    twist_max_angle: twist.max,
                    max_friction_torque: friction(s.max_friction)?,
                    swing_motor_settings: motor(s.swing_motor)?,
                    twist_motor_settings: motor(s.twist_motor)?,
                })
            }
            ConstraintKind::SixDof(s) => {
                let [(position1, axis_x1, axis_y1), (position2, axis_x2, axis_y2)] =
                    frames(s.frame1, s.frame2, self.is_local)?;
                check(s.limits.len() == 6, "a six-DOF constraint does not have 6 limits")?;
                let limits = (0..6).map(|i| Limits::of_axis(s.limits[i], i, s.is_pyramid));
                let limits = limits.collect::<Result<Vec<_>>>()?;
                Box::new(jolt::SixDOFConstraintSettings {
                    base,
                    space,
                    position1,
                    axis_x1,
                    axis_y1,
                    position2,
                    axis_x2,
                    axis_y2,
                    max_friction: list(&s.max_friction, 0.0, friction)?,
                    swing_type: swing_type(s.is_pyramid),
                    limit_min: std::array::from_fn(|i| limits[i].min),
                    limit_max: std::array::from_fn(|i| limits[i].max),
                    limits_spring_settings: list(&s.limit_springs, None, spring)?,
                    motor_settings: list(&s.motors, MotorSettings::default(), |settings| motor(Some(settings)))?,
                })
            }
            ConstraintKind::Path(s) => {
                let path = s.path()?;
                let max_fraction = jolt::PathConstraintPath::get_path_max_fraction(&path);
                Box::new(jolt::PathConstraintSettings {
                    base,
                    path_position: s.position.checked(MAX_PATH.into(), "position")?,
                    path_rotation: s.rotation.checked()?.normalized(),
                    path_fraction: check_range(s.fraction, 0.0..=max_fraction, "fraction")?,
                    path: Some(Arc::new(path)),
                    max_friction_force: friction(s.max_friction)?,
                    position_motor_settings: motor(s.motor)?,
                    rotation_constraint_type: match s.rotation_type {
                        PathRotation::Free => jolt::EPathRotationConstraintType::Free,
                        PathRotation::AroundTangent => jolt::EPathRotationConstraintType::ConstrainAroundTangent,
                        PathRotation::AroundNormal => jolt::EPathRotationConstraintType::ConstrainAroundNormal,
                        PathRotation::AroundBinormal => jolt::EPathRotationConstraintType::ConstrainAroundBinormal,
                        PathRotation::FollowsPath => jolt::EPathRotationConstraintType::ConstrainToPath,
                        PathRotation::Fixed => jolt::EPathRotationConstraintType::FullyConstrained,
                    },
                })
            }
            ConstraintKind::Pulley(s) => {
                let limits = s.limits.map_or(Ok(Limits { min: 0.0, max: -1.0 }), |limits| limits.checked(LENGTHS))?;
                Box::new(jolt::PulleyConstraintSettings {
                    base,
                    space,
                    body_point1: s.point1.checked("point1")?,
                    fixed_point1: s.fixed_point1.checked("fixed_point1")?,
                    body_point2: s.point2.checked("point2")?,
                    fixed_point2: s.fixed_point2.checked("fixed_point2")?,
                    ratio: check_range(s.ratio, 0.01..=100.0, "ratio")?,
                    min_length: limits.min,
                    max_length: limits.max,
                })
            }
            ConstraintKind::Gear(s) => Box::new(jolt::GearConstraintSettings {
                base,
                space,
                hinge_axis1: axis(s.axis1)?,
                hinge_axis2: axis(s.axis2)?,
                ratio: ratio(s.ratio)?,
            }),
            ConstraintKind::RackAndPinion(s) => Box::new(jolt::RackAndPinionConstraintSettings {
                base,
                space,
                hinge_axis: axis(s.axis1)?,
                slider_axis: axis(s.axis2)?,
                ratio: ratio(s.ratio)?,
            }),
        })
    }
}

fn swing_type(is_pyramid: bool) -> jolt::ESwingType {
    if is_pyramid { jolt::ESwingType::Pyramid } else { jolt::ESwingType::Cone }
}

/// Runs the arm for the class of a constraint. A constraint of another class is an error.
macro_rules! match_class {
    ($any:expr, { $($class:ident $c:ident => $arm:expr),+ $(,)? }) => {{
        let any: &mut dyn Any = $any;
        $(if let Some($c) = any.downcast_mut::<jolt::$class>() { $arm } else)+ {
            return Err(invalid("this kind of constraint does not have this"));
        }
        Ok(())
    }};
}

/// Only two kinds have more than one axis: a six-DOF constraint `six_dof`, and a swing-twist constraint `swing_twist`.
fn check_index(any: &dyn Any, index: u32, six_dof: u32, swing_twist: u32) -> Result<usize> {
    let num = match any {
        any if any.is::<jolt::SixDOFConstraint>() => six_dof,
        any if any.is::<jolt::SwingTwistConstraint>() => swing_twist,
        _ => 1,
    };
    check(index < num, "this constraint does not have this index")?;
    Ok(index as usize)
}

/// How easily an impulse at an arm from the center of mass of a dynamic body moves that point, in world space (1/kg).
pub(crate) fn movement(body: BodyRef, arm: math::Vec3) -> math::Mat44 {
    let arm = math::Mat44::cross_product(arm);
    let turn = arm.multiply_3x3_mat(body.get_inverse_inertia()).multiply_3x3_right_transposed(arm);
    math::Mat44::scale_uniform(body.get_inverse_mass()) + turn
}

fn trace(matrix: math::Mat44) -> f32 {
    matrix.get_axis_x().get_x() + matrix.get_axis_y().get_y() + matrix.get_axis_z().get_z()
}

/// If the solver can multiply the numbers of a matrix, and invert it when that `is_inverted`. `tolerance` is as in
/// [`is_solvable`].
pub(crate) fn is_good(matrix: math::Mat44, is_inverted: bool, tolerance: f32) -> bool {
    let max = MAX_INVERSE_MASS * tolerance;
    (1.0 / max..=max).contains(&trace(matrix)) && (!is_inverted || is_exact(matrix, tolerance))
}

/// If the solver can invert a matrix, which is symmetric and positive.
fn is_exact(matrix: math::Mat44, tolerance: f32) -> bool {
    let matrix = matrix * (1.0 / trace(matrix));
    let determinant = matrix.get_determinant_3x3();
    // The quotient is about the smallest eigenvalue
    let determinant = determinant * tolerance;
    determinant >= MIN_DETERMINANT && determinant >= MIN_EIGENVALUE * trace(matrix.adjointed_3x3())
}

/// If the solver can invert the matrix that fixes the rotation of bodies with locked turns: the sum of their inverse inertias.
/// It leaves out an axis of the world around which no body turns, where its numbers are exactly 0. The matrix changes when the
/// bodies turn, so this uses the smallest and the largest number that it can have on each axis.
fn is_locked_rotation_exact(bodies: [BodyRef; 2], tolerance: f32) -> bool {
    let (mut low, mut high) = ([0.0; 3], [0.0; 3]);
    for body in bodies.iter().filter(|body| body.is_dynamic()) {
        let (turns, all) = (body.get_inverse_inertia().get_diagonal3(), body.get_inverse_inertia_diagonal());
        let is_free = |axis: usize| turns[axis] > 0.0;
        let is_one_free = (0..3).filter(|&axis| is_free(axis)).count() == 1;
        for axis in (0..3).filter(|&axis| is_free(axis)) {
            // With one free axis its number does not change
            let (min, max) =
                if is_one_free { (turns[axis], turns[axis]) } else { (all.reduce_min(), all.reduce_max()) };
            low[axis] += min;
            high[axis] += max;
        }
    }
    let sum = bodies
        .iter()
        .filter(|body| body.is_dynamic())
        .fold(math::Mat44::zero(), |sum, body| sum + body.get_inverse_inertia());
    if low.iter().all(|&low| low > 0.0) && !is_exact(sum, tolerance) {
        return false;
    }
    let max = high.into_iter().fold(0.0, math::std_max);
    low.into_iter().filter(|&low| low > 0.0).all(|low| low * tolerance >= MIN_EIGENVALUE * max)
}

/// If the solver can calculate a constraint. It inverts a matrix for the points, and one for the rotation when that is fixed.
/// The one for the points of a pair is the sum of those of the bodies, so it is not worse than the worse one of them. The
/// `tolerance` is 1 for a new constraint, and more later, so that a small change of the numbers does not turn it off.
#[allow(clippy::useless_conversion)] // `RVec3` can be `Vec3`
fn is_solvable(constraint: &dyn jolt::Constraint, bodies: [BodyRef; 2], tolerance: f32) -> bool {
    let Some(two_bodies) = constraint.as_two_body_constraint() else { return true };
    let any = constraint as &dyn Any;
    let frames = [two_bodies.get_constraint_to_body1_matrix(), two_bodies.get_constraint_to_body2_matrix()];
    let mut arms = [0, 1].map(|i| bodies[i].get_rotation() * frames[i].get_translation());
    let is_line = any.is::<jolt::DistanceConstraint>()
        || any.is::<jolt::PulleyConstraint>()
        || any.is::<jolt::GearConstraint>()
        || any.is::<jolt::RackAndPinionConstraint>();
    let (mut is_point_fixed, mut is_rotation_fixed) = (!is_line, any.is::<jolt::FixedConstraint>());
    let mut axis = None;
    if let Some(c) = any.downcast_ref::<jolt::SixDOFConstraint>() {
        let min = c.get_translation_limits_min();
        is_point_fixed = min == c.get_translation_limits_max();
        is_rotation_fixed = c.get_rotation_limits_min() == c.get_rotation_limits_max();
        if is_point_fixed {
            arms[0] = bodies[0].get_rotation() * (frames[0] * min);
        }
    } else if any.is::<jolt::SliderConstraint>() {
        axis = Some(frames[0].get_axis_x());
    } else if let Some(c) = any.downcast_ref::<jolt::PathConstraint>() {
        let tangent = c.get_path().map(|path| path.get_point_on_path(c.get_path_fraction()).tangent);
        axis = tangent.map(|tangent| frames[0].multiply_3x3(tangent));
    }
    if axis.is_some() {
        is_rotation_fixed = true;
        // The arm of body 1 goes to the point of body 2
        arms[0] = arms[1]
            + math::Vec3::from(bodies[1].get_center_of_mass_position() - bodies[0].get_center_of_mass_position());
    }
    // A small error of the arm of body 1, which is long when the points move apart, turns it too much
    if axis.is_some()
        && bodies[0].is_dynamic()
        && trace(bodies[0].get_inverse_inertia()) > MAX_INVERSE_INERTIA * tolerance
    {
        return false;
    }
    let has_locked_turns = bodies.iter().filter(|body| body.is_dynamic()).any(|body| {
        let turns = body.get_inverse_inertia().get_diagonal3();
        turns.reduce_min() == 0.0 && turns.reduce_max() > 0.0
    });
    if is_rotation_fixed && has_locked_turns {
        if !is_locked_rotation_exact(bodies, tolerance) {
            return false;
        }
        is_rotation_fixed = false;
    }
    bodies.into_iter().zip(arms).filter(|(body, _)| body.is_dynamic()).all(|(body, arm)| {
        let mut matrix = movement(body, arm);
        if let Some(axis) = axis {
            // The solver uses only the two directions perpendicular to the axis
            let axis = bodies[0].get_rotation() * axis;
            let along = math::Mat44::outer_product(axis, axis);
            let across = math::Mat44::identity() + along * -1.0;
            matrix = across.multiply_3x3_mat(matrix).multiply_3x3_mat(across);
            matrix = matrix + along * (0.5 * trace(matrix));
        }
        let inertia = body.get_inverse_inertia();
        // A body that cannot turn, as a character, adds nothing to the matrix for the rotation
        (trace(inertia) == 0.0 || is_good(inertia, is_rotation_fixed, tolerance))
            && is_good(matrix, is_point_fixed, tolerance)
    })
}

/// If the solver can calculate a constraint in the next step. When the points are too far apart, the correction of the
/// positions is a rotation by so large an angle that its sine is NaN.
#[allow(clippy::useless_conversion)] // `RVec3` can be `Vec3`
fn is_near(constraint: &dyn jolt::Constraint, bodies: [BodyRef; 2], pulley: Option<([math::RVec3; 2], f32)>) -> bool {
    let Some(two_bodies) = constraint.as_two_body_constraint() else { return true };
    let point1 =
        bodies[0].get_center_of_mass_transform() * two_bodies.get_constraint_to_body1_matrix().get_translation();
    let point2 =
        bodies[1].get_center_of_mass_transform() * two_bodies.get_constraint_to_body2_matrix().get_translation();
    let distance = |from: math::RVec3, to: math::RVec3| math::Vec3::from(to - from).length();
    let distance = match pulley {
        // The solver divides the length of the rope by a ratio below 1
        Some(([fixed1, fixed2], ratio)) => {
            let length = distance(point1, fixed1) + ratio * distance(point2, fixed2);
            if ratio < 1.0 { length / ratio } else { length }
        }
        None => distance(point1, point2),
    };
    let is_too_far = |body: &BodyRef| {
        let inertia = body.get_inverse_inertia_diagonal().reduce_max();
        distance * distance * inertia > MAX_DISTANCE_RATIO * MAX_DISTANCE_RATIO * body.get_inverse_mass()
    };
    if distance > MAX_DISTANCE || bodies.iter().any(|body| body.is_dynamic() && is_too_far(body)) {
        return false;
    }
    // Only the matrices of these change
    let any = constraint as &dyn Any;
    let can_change = any.is::<jolt::SliderConstraint>() || any.is::<jolt::PathConstraint>();
    !(can_change || any.is::<jolt::SixDOFConstraint>()) || is_solvable(constraint, bodies, 2.0)
}

/// If the impulses of the last step are a good start for the next one. Constraints that contradict each other, for example
/// two hinges at two places, can make them larger in each step, until they are infinite.
fn has_good_impulses(constraint: &mut dyn jolt::Constraint, bodies: [BodyRef; 2]) -> bool {
    let Ok(s) = impulses(constraint) else { return true };
    let length = |v: Vec3| math::Vec3::new(v.x, v.y, v.z).length();
    let mut linear = length(s.linear_impulse) + length(s.motor_impulse);
    let mut angular = length(s.angular_impulse) + length(s.motor_angular_impulse);
    let is_hinge = (constraint as &dyn Any).is::<jolt::HingeConstraint>();
    *(if is_hinge { &mut angular } else { &mut linear }) += s.limit_impulse.abs();
    bodies.iter().filter(|body| body.is_dynamic()).all(|body| {
        linear * body.get_inverse_mass() <= MAX_IMPULSE
            && angular * body.get_inverse_inertia_diagonal().reduce_max() <= MAX_IMPULSE
    })
}

/// The part of [`ConstraintState`] that needs no positions.
fn impulses(constraint: &mut dyn jolt::Constraint) -> Result<ConstraintState> {
    let mut s = ConstraintState { is_enabled: constraint.base().enabled, ..Default::default() };
    let x = |x: f32| Vec3 { x, ..Default::default() };
    let xy = |v: math::Vector<2>| Vec3 { x: v[0], y: v[1], z: 0.0 };
    match_class!(constraint, {
        FixedConstraint c => {
            s.linear_impulse = c.get_total_lambda_position().into();
            s.angular_impulse = c.get_total_lambda_rotation().into();
        },
        PointConstraint c => s.linear_impulse = c.get_total_lambda_position().into(),
        DistanceConstraint c => {
            s.linear_impulse = x(c.get_total_lambda_position());
        },
        ConeConstraint c => {
            s.linear_impulse = c.get_total_lambda_position().into();
            s.angular_impulse = x(c.get_total_lambda_rotation());
        },
        HingeConstraint c => {
            s.linear_impulse = c.get_total_lambda_position().into();
            s.angular_impulse = xy(c.get_total_lambda_rotation());
            s.limit_impulse = c.get_total_lambda_rotation_limits();
            s.motor_angular_impulse = x(c.get_total_lambda_motor());
        },
        SliderConstraint c => {
            s.linear_impulse = xy(c.get_total_lambda_position());
            s.angular_impulse = c.get_total_lambda_rotation().into();
            s.limit_impulse = c.get_total_lambda_position_limits();
            s.motor_impulse = x(c.get_total_lambda_motor());
        },
        SwingTwistConstraint c => {
            s.linear_impulse = c.get_total_lambda_position().into();
            let (y, z) = (c.get_total_lambda_swing_y(), c.get_total_lambda_swing_z());
            s.angular_impulse = Vec3 { x: c.get_total_lambda_twist(), y, z };
            s.motor_angular_impulse = c.get_total_lambda_motor().into();
        },
        SixDOFConstraint c => {
            s.linear_impulse = c.get_total_lambda_position().into();
            s.angular_impulse = c.get_total_lambda_rotation().into();
            s.motor_impulse = c.get_total_lambda_motor_translation().into();
            s.motor_angular_impulse = c.get_total_lambda_motor_rotation().into();
        },
        PathConstraint c => {
            s.linear_impulse = xy(c.get_total_lambda_position());
            // Only one of the two is not 0
            let hinge = c.get_total_lambda_rotation_hinge();
            s.angular_impulse = (c.get_total_lambda_rotation() + math::Vec3::new(hinge[0], hinge[1], 0.0)).into();
            s.limit_impulse = c.get_total_lambda_position_limits();
            s.motor_impulse = x(c.get_total_lambda_motor());
        },
        PulleyConstraint c => {
            s.linear_impulse = x(c.get_total_lambda_position());
        },
        GearConstraint c => s.angular_impulse = x(c.get_total_lambda()),
        RackAndPinionConstraint c => s.angular_impulse = x(c.get_total_lambda()),
    })
    .map(|()| s)
}

/// Reads what [`ConstraintState`] has.
fn state(constraint: &mut dyn jolt::Constraint, [body1, body2]: [BodyRef; 2]) -> Result<ConstraintState> {
    let mut s = impulses(constraint)?;
    // The points of the two bodies, relative to the first one
    let two_bodies = constraint.as_two_body_constraint().ok_or_else(|| invalid("not between two bodies"))?;
    let frame1 = body1.get_center_of_mass_transform() * two_bodies.get_constraint_to_body1_matrix();
    let frame2 = body2.get_center_of_mass_transform() * two_bodies.get_constraint_to_body2_matrix();
    #[allow(clippy::useless_conversion)] // `RVec3` can be `Vec3`
    let position = math::Vec3::from(frame1.inversed_rotation_translation() * frame2.get_translation());
    let any = constraint as &dyn Any;
    if any.is::<jolt::DistanceConstraint>() {
        s.value = position.length();
    } else if let Some(c) = any.downcast_ref::<jolt::HingeConstraint>() {
        s.value = c.get_current_angle(body1, body2);
    } else if let Some(c) = any.downcast_ref::<jolt::SliderConstraint>() {
        s.value = c.get_current_position(body1, body2);
    } else if let Some(c) = any.downcast_ref::<jolt::PathConstraint>() {
        s.value = c.get_path_fraction();
    } else if let Some(c) = any.downcast_ref::<jolt::PulleyConstraint>() {
        s.value = c.get_current_length();
    } else if let Some(c) = any.downcast_ref::<jolt::SwingTwistConstraint>() {
        s.rotation = c.get_rotation_in_constraint_space(body1, body2).into();
    } else if let Some(c) = any.downcast_ref::<jolt::SixDOFConstraint>() {
        s.position = position.into();
        s.rotation = c.get_rotation_in_constraint_space(body1, body2).into();
    }
    Ok(s)
}

impl World {
    /// The bodies of a constraint keep this from its creation to its end.
    pub(crate) fn check_constraints(&self, body: BodyID, for_removal: bool) -> Result<()> {
        let constraints = self.constraints();
        let mut ids = constraints.of_body.range((body, 0)..=(body, u64::MAX)).map(|&(_, id)| id);
        let is_used = ids.any(|id| !for_removal || constraints.entries[&id].enabled);
        check(!is_used, "a constraint uses the body: remove the constraint first, or disable it to remove the body")
    }

    fn constraints_of(&self, body: BodyID) -> Vec<u64> {
        self.constraints().of_body.range((body, 0)..=(body, u64::MAX)).map(|&(_, id)| id).collect()
    }

    /// Runs `set_shape`, which says if it changed the shape of the body. The points of the constraints of the body are
    /// relative to its center of mass, so they move with it.
    pub(crate) fn change_shape(&self, body: BodyID, set_shape: impl FnOnce() -> bool) -> Result<bool> {
        let lock = self.system()?.get_body_lock_interface();
        let center = || lock.read(body).map(|lock| lock.body().get_shape().get_center_of_mass());
        let _changes = self.lock_changes();
        let old = center();
        let is_changed = set_shape();
        if let (true, Some(old), Some(new)) = (is_changed, old, center()) {
            for id in self.constraints_of(body) {
                self.with(id, |constraint| {
                    constraint.notify_shape_changed(body, new - old);
                    Ok(())
                })?;
            }
        }
        Ok(is_changed)
    }

    /// For the body of a character that ends. The caller has the lock of the changes.
    pub(crate) fn remove_constraints_of(&self, body: BodyID) {
        for id in self.constraints_of(body) {
            let result = self.remove_constraint_locked(id);
            debug_assert!(result.is_ok(), "{result:?}");
        }
    }

    /// The caller has the lock of the changes.
    pub(crate) fn remove_constraint_locked(&self, id: u64) -> Result<()> {
        let entry = self.constraint(id)?;
        self.enable(id, false)?;
        self.system()?.remove_constraint(entry.id).ok_or(JoltError::NoSuchConstraint)?;
        let mut constraints = self.constraints();
        constraints.entries.remove(&id);
        for body in entry.bodies {
            constraints.of_body.remove(&(body, id));
        }
        Ok(())
    }

    /// Do not lock bodies or the engine while this is locked.
    fn constraints(&self) -> std::sync::MutexGuard<'_, Constraints> {
        self.constraints.lock().unwrap_or_else(PoisonError::into_inner)
    }

    pub(crate) fn constraint(&self, id: u64) -> Result<Entry> {
        self.constraints().entries.get(&id).cloned().ok_or(JoltError::NoSuchConstraint)
    }

    /// Reads or changes a constraint.
    pub(crate) fn with<R>(&self, id: u64, f: impl FnOnce(&mut dyn jolt::Constraint) -> Result<R>) -> Result<R> {
        let id = self.constraint(id)?.id;
        self.system()?.with_constraint(id, f).ok_or(JoltError::NoSuchConstraint)?
    }

    /// As [`Self::with`], also with body 1 and 2.
    pub(crate) fn with_bodies<R>(
        &self,
        Entry { id, bodies: [id1, id2, ..], .. }: Entry,
        f: impl FnOnce(&mut dyn jolt::Constraint, [BodyRef; 2]) -> R,
    ) -> Result<R> {
        let system = self.system()?;
        let ids = [id1, id2];
        let lock = system.get_body_lock_interface().read_multi(&ids);
        let body = |i: usize| if ids[i].is_invalid() { Some(jolt::Body::fixed_to_world()) } else { lock.body(i) };
        let (body1, body2) = body(0).zip(body(1)).ok_or(JoltError::NoSuchConstraint)?;
        system.with_constraint(id, |c| f(c, [body1, body2])).ok_or(JoltError::NoSuchConstraint)
    }

    /// The bodies must be in the world while a constraint works.
    fn check_added(&self, bodies: &[BodyID]) -> Result<()> {
        let lock = self.system()?.get_body_lock_interface().read_multi(bodies);
        let is_added =
            |(i, id): (usize, &BodyID)| id.is_invalid() || lock.body(i).is_some_and(|b| b.is_in_broad_phase());
        check(
            bodies.iter().enumerate().all(is_added),
            "add the bodies to the world first, or do not enable the constraint",
        )
    }

    /// The hinge or slider of a gear. Also returns its body 1.
    fn gear_reference<C: TwoBodyConstraint, R>(
        &self,
        id: u64,
        body2: BodyID,
        reference: impl FnOnce(&C) -> R,
    ) -> Result<(BodyID, R)> {
        let (body1, of_body2, reference) = self.with(id, |constraint| {
            let constraint: Option<&C> = (constraint as &dyn Any).downcast_ref();
            let constraint = constraint.ok_or_else(|| invalid("a constraint of a gear has the wrong kind"))?;
            Ok((constraint.get_body1(), constraint.get_body2(), reference(constraint)))
        })?;
        check(of_body2 == body2, "body 2 of a constraint of a gear is not the body of the gear")?;
        // The result would change with the number of threads
        let lock = self.system()?.get_body_lock_interface().read(body1);
        check(
            lock.is_none_or(|lock| !lock.body().is_dynamic()),
            "body 1 of a hinge or slider of a gear is dynamic: leave constraint1 and constraint2 out",
        )?;
        Ok((body1, reference))
    }

    /// Adds a constraint with the listener that it needs. The caller has the lock of the changes.
    pub(crate) fn insert_constraint(
        &self,
        mut constraint: Box<dyn jolt::Constraint>,
        bodies: [BodyID; 4],
        is_enabled: bool,
        listener: impl FnOnce(jolt::ConstraintId) -> Arc<dyn PhysicsStepListener>,
    ) -> Result<u64> {
        let system = self.system()?;
        let num_added = self.constraints().num_added;
        // The highest bit, so that it is never the ID of a body
        check(num_added < 1 << 31, "the world had too many constraints")?;
        let id = self.user_id(BodyID::new(num_added)) | u64::from(BodyID::BROAD_PHASE_BIT);
        constraint.base_mut().enabled = false;
        let constraint = system.add_constraint(constraint);
        let entry = Entry { id: constraint, bodies, enabled: false, listener: listener(constraint) };
        let mut constraints = self.constraints();
        constraints.num_added += 1;
        let used = bodies.into_iter().filter(|body| !body.is_invalid());
        constraints.of_body.extend(used.map(|body| (body, id)));
        constraints.entries.insert(id, entry);
        drop(constraints);
        self.enable(id, is_enabled)?;
        Ok(id)
    }

    /// The caller has the lock of the changes.
    fn enable(&self, id: u64, is_enabled: bool) -> Result<()> {
        let system = self.system()?;
        let Entry { enabled, listener, .. } = self.constraint(id)?;
        if is_enabled == enabled {
            return Ok(());
        }
        // The listener is there first, so that no step solves the constraint without its check
        if is_enabled {
            system.add_step_listener(listener);
        } else {
            system.remove_step_listener(&listener);
        }
        self.with(id, |constraint| {
            constraint.base_mut().enabled = is_enabled;
            Ok(())
        })?;
        self.constraints().entries.get_mut(&id).ok_or(JoltError::NoSuchConstraint)?.enabled = is_enabled;
        Ok(())
    }

    /// As [`Self::add_constraint`] for a caller that has the lock of the changes.
    pub(crate) fn add_constraint_locked(&self, settings: ConstraintSettings) -> Result<u64> {
        let system = self.system()?;
        let checked = settings.checked()?;
        let id = |id: Option<u64>| id.map_or(Ok(BodyID::INVALID), |id| self.body_id(id));
        let mut bodies = [id(settings.body1)?, id(settings.body2)?, BodyID::INVALID, BodyID::INVALID];
        check(bodies[0] != bodies[1], "body1 and body2 are the same")?;

        let lock = system.get_body_lock_interface().read_multi(&bodies[..2]);
        let body = |i: usize| {
            let world = bodies[i].is_invalid().then(jolt::Body::fixed_to_world);
            world.or_else(|| lock.body(i)).ok_or(JoltError::NoSuchBody)
        };
        let pair = [body(0)?, body(1)?];
        check(!pair.iter().any(|body| body.is_soft_body()), "a soft body cannot have a constraint: pin its vertices")?;
        let num_dynamic = pair.iter().filter(|body| body.is_dynamic()).count();
        check(num_dynamic > 0, "body1 or body2 must be dynamic")?;
        let mut constraint = checked.create(pair[0], pair[1]);
        check(
            is_solvable(&*constraint, pair, 1.0),
            "a body is too small, too large or too thin for this constraint, or its point is too far from it: see \
             `What add_constraint refuses` in the README",
        )?;
        // How easily the bodies turn around X, Y and Z
        let turns = pair
            .iter()
            .filter(|body| body.is_dynamic())
            .fold(math::Vec3::zero(), |sum, body| sum + body.get_inverse_inertia().get_diagonal3());
        let is_free = [turns.get_x(), turns.get_y(), turns.get_z()].map(|turn| turn > 0.0);
        let num_free = is_free.into_iter().filter(|&is_free| is_free).count();
        if let ConstraintKind::Path(path) = &settings.kind {
            use PathRotation::{AroundBinormal, AroundNormal, AroundTangent};
            check(
                matches!(num_free, 0 | 3)
                    || !matches!(path.rotation_type, AroundTangent | AroundNormal | AroundBinormal),
                "turns of the bodies are locked, and the path is a hinge: its axis would not stay along the free one",
            )?;
        }
        if let Some(hinge) = (&*constraint as &dyn Any).downcast_ref::<jolt::HingeConstraint>() {
            let axis1 = pair[0].get_rotation() * hinge.get_constraint_to_body1_matrix().get_axis_x();
            let axis2 = pair[1].get_rotation() * hinge.get_constraint_to_body2_matrix().get_axis_x();
            check(axis1.dot(axis2).abs() > 0.01, "the two axes of the hinge are perpendicular")?;
            let axis = [axis1.get_x(), axis1.get_y(), axis1.get_z()];
            // With locked turns the matrix of the solver has no inverse: it is 0, or only errors of rounding when the axis
            // is not exactly along the free one
            let is_along = is_free.into_iter().zip(axis).all(|(is_free, axis)| is_free || axis == 0.0);
            check(
                matches!((num_free, is_along), (0 | 3, _) | (1, true)),
                "turns of the bodies are locked, and the hinge is not exactly along the only free one",
            )?;
        }
        let mut pulley = None;
        if let ConstraintKind::Pulley(s) = settings.kind {
            check(!pair.iter().any(|body| body.is_kinematic()), "a pulley cannot have a kinematic body")?;
            pulley =
                Some(([s.fixed_point1.checked("fixed_point1")?, s.fixed_point2.checked("fixed_point2")?], s.ratio));
        }
        drop(lock);
        if settings.is_enabled {
            self.check_added(&bodies)?;
        }
        if let ConstraintKind::Gear(s) | ConstraintKind::RackAndPinion(s) = settings.kind {
            check(num_dynamic == 2, "both bodies of a gear must be dynamic")?;
            check(
                s.constraint1.is_some() == s.constraint2.is_some(),
                "constraint1 and constraint2 must both be there",
            )?;
            if let (Some(id1), Some(id2)) = (s.constraint1, s.constraint2) {
                let (body1, hinge1) = self.gear_reference(id1, bodies[0], jolt::HingeConstraint::get_reference)?;
                let any = &mut *constraint as &mut dyn Any;
                let body2 = if let Some(gear) = any.downcast_mut::<jolt::GearConstraint>() {
                    let (body, hinge2) = self.gear_reference(id2, bodies[1], jolt::HingeConstraint::get_reference)?;
                    gear.set_constraints(hinge1, hinge2);
                    body
                } else {
                    let (body, slider) = self.gear_reference(id2, bodies[1], jolt::SliderConstraint::get_reference)?;
                    let rack: &mut jolt::RackAndPinionConstraint = any.downcast_mut().expect("the only other kind");
                    rack.set_constraints(hinge1, slider);
                    body
                };
                [bodies[2], bodies[3]] = [body1, body2];
            }
        }

        self.insert_constraint(constraint, bodies, settings.is_enabled, |id| {
            Arc::new(Check { id, bodies: [bodies[0], bodies[1]], pulley })
        })
    }
}

#[uniffi::export]
impl World {
    /// Adds a constraint and returns its ID, which is never used again. It does not wake the bodies up.
    pub fn add_constraint(&self, settings: ConstraintSettings) -> Result<u64> {
        self.system()?;
        let _changes = self.lock_changes();
        self.add_constraint_locked(settings)
    }

    /// Removes a constraint. It does not wake the bodies up.
    pub fn remove_constraint(&self, id: u64) -> Result<()> {
        self.system()?;
        let _changes = self.lock_changes();
        self.remove_constraint_locked(id)
    }

    /// Turns a constraint on or off. Only while it is off, its bodies can be out of the world.
    pub fn set_constraint_enabled(&self, id: u64, is_enabled: bool) -> Result<()> {
        self.system()?;
        let _changes = self.lock_changes();
        if is_enabled {
            self.check_added(&self.constraint(id)?.bodies)?;
        }
        self.enable(id, is_enabled)
    }

    /// What a constraint is doing.
    pub fn constraint_state(&self, id: u64) -> Result<ConstraintState> {
        let entry = self.constraint(id)?;
        let enabled = entry.enabled;
        let state = self.with_bodies(entry, state)??;
        Ok(ConstraintState { is_enabled: enabled, is_paused: enabled && !state.is_enabled, ..state })
    }

    /// Changes the limits of a constraint. Hinge and slider: without limits it is free. Distance and pulley: the length.
    /// Cone: from -angle to angle. Swing-twist: index 0 is the twist, and 1 and 2 are the swing around the plane and the
    /// third axis, from -angle to angle. Six-DOF: the index is that in its lists, and without limits the axis is free.
    #[uniffi::method(default(index = 0))]
    pub fn set_limits(&self, id: u64, limits: Option<Limits>, index: u32) -> Result<()> {
        let needed = || limits.ok_or_else(|| invalid("this constraint needs limits"));
        let half_cone = || {
            let limits = needed()?;
            check(limits.min == -limits.max, "the limits of a cone are not symmetric")?;
            half_angle(limits.max)
        };
        self.with(id, |any| {
            let i = check_index(any, index, 6, 3)?;
            match_class!(any, {
                HingeConstraint c => {
                    let Limits { min, max } = Limits::around_zero(limits, PI, PI)?;
                    c.set_limits(min, max);
                },
                SliderConstraint c => {
                    let Limits { min, max } = Limits::around_zero(limits, MAX_LENGTH, f32::MAX)?;
                    c.set_limits(min, max);
                },
                DistanceConstraint c => {
                    let Limits { min, max } = needed()?.checked(LENGTHS)?;
                    c.set_distance(min, max);
                },
                PulleyConstraint c => {
                    let Limits { min, max } = needed()?.checked(LENGTHS)?;
                    c.set_length(min, max);
                },
                ConeConstraint c => c.set_half_cone_angle(half_cone()?),
                SwingTwistConstraint c => match i {
                    0 => {
                        let Limits { min, max } = needed()?.checked(symmetric(PI))?;
                        // The minimum must not be above the maximum, also not between two calls
                        c.set_twist_min_angle(-PI);
                        c.set_twist_max_angle(max);
                        c.set_twist_min_angle(min);
                    }
                    1 => c.set_normal_half_cone_angle(half_cone()?),
                    _ => c.set_plane_half_cone_angle(half_cone()?),
                },
                SixDOFConstraint c => {
                    let settings = jolt::Constraint::get_constraint_settings(c);
                    let settings = settings.as_deref().map(|settings| settings as &dyn Any);
                    let settings: Option<&jolt::SixDOFConstraintSettings> = settings.and_then(|s| s.downcast_ref());
                    let is_pyramid = settings.is_some_and(|s| s.swing_type == jolt::ESwingType::Pyramid);
                    let limits = Limits::of_axis(limits, i, is_pyramid)?;
                    let (mut min, mut max) = match i {
                        0..3 => (c.get_translation_limits_min(), c.get_translation_limits_max()),
                        _ => (c.get_rotation_limits_min(), c.get_rotation_limits_max()),
                    };
                    min.set_component(i % 3, limits.min);
                    max.set_component(i % 3, limits.max);
                    if i < 3 { c.set_translation_limits(min, max) } else { c.set_rotation_limits(min, max) }
                },
            })
        })
    }

    /// Changes the spring of the limits of a hinge, slider, distance or six-DOF constraint (index 0 to 2: the
    /// translation). Without a spring they are hard.
    #[uniffi::method(default(index = 0))]
    pub fn set_limits_spring(&self, id: u64, spring: Option<Spring>, index: u32) -> Result<()> {
        let spring = self::spring(spring)?;
        self.with(id, |any| {
            let i = check_index(any, index, 3, 1)?;
            match_class!(any, {
                HingeConstraint c => c.set_limits_spring_settings(spring),
                SliderConstraint c => c.set_limits_spring_settings(spring),
                DistanceConstraint c => c.set_limits_spring_settings(spring),
                SixDOFConstraint c => c.set_limits_spring_settings(jolt::EAxis::ALL[i], spring),
            })
        })
    }

    /// Changes the friction (N or N m) of a hinge, slider, path, swing-twist or six-DOF constraint (index as in its lists).
    /// It works while the motor is off.
    #[uniffi::method(default(index = 0))]
    pub fn set_max_friction(&self, id: u64, max_friction: f32, index: u32) -> Result<()> {
        let friction = friction(max_friction)?;
        self.with(id, |any| {
            let i = check_index(any, index, 6, 1)?;
            match_class!(any, {
                HingeConstraint c => c.set_max_friction_torque(friction),
                SliderConstraint c => c.set_max_friction_force(friction),
                PathConstraint c => c.set_max_friction_force(friction),
                SwingTwistConstraint c => c.set_max_friction_torque(friction),
                SixDOFConstraint c => c.set_max_friction(jolt::EAxis::ALL[i], friction),
            })
        })
    }

    /// Changes the strength of a motor. The index is that in [`MotorTargets::states`].
    #[uniffi::method(default(index = 0))]
    pub fn set_motor_settings(&self, id: u64, settings: MotorSettings, index: u32) -> Result<()> {
        let motor = motor(Some(settings))?;
        self.with(id, |any| {
            let i = check_index(any, index, 6, 2)?;
            match_class!(any, {
                HingeConstraint c => *c.get_motor_settings_mut() = motor,
                SliderConstraint c => *c.get_motor_settings_mut() = motor,
                PathConstraint c => *c.get_position_motor_settings_mut() = motor,
                SwingTwistConstraint c => {
                    *(if i == 0 { c.get_twist_motor_settings_mut() } else { c.get_swing_motor_settings_mut() }) = motor
                },
                SixDOFConstraint c => *c.get_motor_settings_mut(jolt::EAxis::ALL[i]) = motor,
            })
        })
    }

    /// Runs the motor of a hinge (rad, from -π to π, and rad/s), a slider (m and m/s) or a path (the fraction and m/s). The
    /// limits also limit the position. It does not wake the bodies up.
    #[uniffi::method(default(position = 0.0, velocity = 0.0))]
    pub fn set_motor(&self, id: u64, state: MotorState, position: f32, velocity: f32) -> Result<()> {
        check_range(velocity, -MAX_SPEED as f32..=MAX_SPEED as f32, "velocity")?;
        self.with(id, |any| {
            match_class!(any, {
                HingeConstraint c => {
                    c.set_target_angle(check_range(position, -PI..=PI, "position")?);
                    c.set_target_angular_velocity(velocity);
                    c.set_motor_state(state.into());
                },
                SliderConstraint c => {
                    c.set_target_position(check_range(position, -MAX_LENGTH..=MAX_LENGTH, "position")?);
                    c.set_target_velocity(velocity);
                    c.set_motor_state(state.into());
                },
                PathConstraint c => {
                    let max = c.get_path().map_or(0.0, |path| path.get_path_max_fraction());
                    c.set_target_path_fraction(check_range(position, 0.0..=max, "position")?);
                    c.set_target_velocity(velocity);
                    c.set_position_motor_state(state.into());
                },
            })
        })
    }

    /// Runs the motors of a swing-twist or six-DOF constraint. It does not wake the bodies up.
    pub fn set_motors(&self, id: u64, targets: MotorTargets) -> Result<()> {
        let position = targets.position.checked(MAX_LENGTH.into(), "position")?;
        let rotation = targets.rotation.checked()?.normalized();
        let velocity = targets.velocity.checked(MAX_SPEED, "velocity")?;
        let angular_velocity = targets.angular_velocity.checked(MAX_SPEED, "angular_velocity")?;
        let wrong_states = |_| invalid("the number of states is not that of the motors");
        self.with(id, |any| {
            match_class!(any, {
                SwingTwistConstraint c => {
                    let [twist, swing]: [MotorState; 2] = targets.states.try_into().map_err(wrong_states)?;
                    c.set_target_orientation_cs(rotation);
                    c.set_target_angular_velocity_cs(angular_velocity);
                    c.set_twist_motor_state(twist.into());
                    c.set_swing_motor_state(swing.into());
                },
                SixDOFConstraint c => {
                    let states: [MotorState; 6] = targets.states.try_into().map_err(wrong_states)?;
                    c.set_target_position_cs(position);
                    c.set_target_orientation_cs(rotation);
                    c.set_target_velocity_cs(velocity);
                    c.set_target_angular_velocity_cs(angular_velocity);
                    for (axis, state) in jolt::EAxis::ALL.into_iter().zip(states) {
                        c.set_motor_state(axis, state.into());
                    }
                },
            })
        })
    }
}
