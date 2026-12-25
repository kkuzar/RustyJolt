// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! What crosses the border, and the checks of it.

use rustyjolt::math;
use rustyjolt::physics::{
    self as jolt, BoxShape, CapsuleShape, CreateBodyError, EAllowedDOFs, EMotionType, GroupFilterTable, ShapeError,
    SphereShape,
};
use std::ops::RangeInclusive;
use std::sync::Arc;

// The simulation multiplies these numbers and squares the result, which must fit into an `f32` (3.4e38). The largest
// product is the friction of a contact: 4 points * friction * mass * restitution * 2 bodies * speed. The speed is that of
// the edge of a body (47 rad/s * size) or of the forces (acceleration * gravity factor * 1 s), so the product is below
// 1e19. `tests/world.rs` has the corners.

/// For positions (m).
const MAX_POSITION: f64 = 1.0e12;
/// For speeds and accelerations (m/s, rad/s, m/s²).
pub(crate) const MAX_SPEED: f64 = 1.0e5;
/// For friction, restitution and the gravity factor.
pub(crate) const MAX_FACTOR: f32 = 10.0;
pub(crate) const MAX_DAMPING: f32 = 1000.0;
/// For the mass of a dynamic body (kg).
pub(crate) const MAX_MASS: f32 = 1.0e9;
/// A sphere with the smallest radius has a bit more.
pub(crate) const MIN_MASS: f32 = 4.0e-9;
/// For the moments of inertia of a dynamic body. The error of an `f32` (1e-7) times this ratio must stay below 1, or the
/// solver gets a negative mass.
pub(crate) const MAX_INERTIA_RATIO: f32 = 2.0e6;
/// For radii and half extents (m).
pub(crate) const SIZES: RangeInclusive<f32> = 1.0e-4..=1.0e5;

/// What went wrong.
#[derive(Clone, Debug, PartialEq, Eq, uniffi::Error)]
pub enum JoltError {
    /// No body has this ID: it was destroyed, or it is from another world.
    NoSuchBody,
    /// No constraint has this ID: it was removed, or it is from another world.
    NoSuchConstraint,
    /// A value is not allowed, or the function is not allowed for this body now.
    InvalidArgument {
        /// Which one.
        text: String,
    },
    /// The world has the maximum number of bodies, or its broad phase is full.
    TooManyBodies,
    /// The step is done, but it ignored some collisions: the limits in [`WorldSettings`] are too low.
    StepIncomplete {
        /// The bits of `EPhysicsUpdateError`: 1 and 4 for the contacts, 2 for the pairs of bodies.
        flags: u32,
    },
    /// A contact listener used a `World` or a character, or another thread uses the character now.
    Busy,
    /// The step is done, but the contact listener gave an error.
    Callback {
        /// The message of one of the errors.
        text: String,
        /// As in `StepIncomplete`, or 0.
        flags: u32,
    },
    /// The system gave no thread.
    System {
        /// Its message.
        text: String,
    },
}

impl std::fmt::Display for JoltError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{self:?}")
    }
}

impl std::error::Error for JoltError {}

impl From<std::io::Error> for JoltError {
    fn from(error: std::io::Error) -> Self {
        Self::System { text: error.to_string() }
    }
}

impl From<ShapeError> for JoltError {
    fn from(error: ShapeError) -> Self {
        invalid(error)
    }
}

impl From<CreateBodyError> for JoltError {
    fn from(error: CreateBodyError) -> Self {
        match error {
            CreateBodyError::Full | CreateBodyError::OutOfNodes => Self::TooManyBodies,
            error => invalid(error),
        }
    }
}

pub(crate) type Result<T> = std::result::Result<T, JoltError>;

pub(crate) fn invalid(text: impl ToString) -> JoltError {
    JoltError::InvalidArgument { text: text.to_string() }
}

pub(crate) fn check(is_valid: bool, text: &str) -> Result<()> {
    if is_valid { Ok(()) } else { Err(invalid(text)) }
}

/// NaN is not in a range.
pub(crate) fn check_range(value: f32, range: RangeInclusive<f32>, name: &str) -> Result<f32> {
    if range.contains(&value) {
        Ok(value)
    } else {
        Err(invalid(format!("{name} is not from {:e} to {:e}", range.start(), range.end())))
    }
}

fn check_max(values: &[f64], max: f64, name: &str) -> Result<()> {
    if values.iter().all(|v| v.abs() <= max) {
        Ok(())
    } else {
        Err(invalid(format!("{name}: a number is not finite or above {max:e}")))
    }
}

/// A vector.
#[derive(Clone, Copy, Debug, Default, PartialEq, uniffi::Record)]
#[allow(missing_docs)]
pub struct Vec3 {
    #[uniffi(default)]
    pub x: f32,
    #[uniffi(default)]
    pub y: f32,
    #[uniffi(default)]
    pub z: f32,
}

impl Vec3 {
    pub(crate) fn checked(self, max: f64, name: &str) -> Result<math::Vec3> {
        check_max(&[self.x, self.y, self.z].map(f64::from), max, name)?;
        Ok(math::Vec3::new(self.x, self.y, self.z))
    }
}

impl From<math::Vec3> for Vec3 {
    fn from(v: math::Vec3) -> Self {
        Self { x: v[0], y: v[1], z: v[2] }
    }
}

/// A position in the world. The library with single precision rounds it to `f32`.
#[derive(Clone, Copy, Debug, Default, PartialEq, uniffi::Record)]
#[allow(missing_docs)]
pub struct RVec3 {
    #[uniffi(default)]
    pub x: f64,
    #[uniffi(default)]
    pub y: f64,
    #[uniffi(default)]
    pub z: f64,
}

impl RVec3 {
    pub(crate) fn checked(self, name: &str) -> Result<math::RVec3> {
        check_max(&[self.x, self.y, self.z], MAX_POSITION, name)?;
        Ok(math::RVec3::new(self.x as math::Real, self.y as math::Real, self.z as math::Real))
    }
}

#[allow(clippy::useless_conversion)] // `Real` can be `f64`
impl From<math::RVec3> for RVec3 {
    fn from(v: math::RVec3) -> Self {
        Self { x: v[0].into(), y: v[1].into(), z: v[2].into() }
    }
}

/// A rotation. Its length must be 1.
#[derive(Clone, Copy, Debug, PartialEq, uniffi::Record)]
#[allow(missing_docs)]
pub struct Quat {
    #[uniffi(default)]
    pub x: f32,
    #[uniffi(default)]
    pub y: f32,
    #[uniffi(default)]
    pub z: f32,
    #[uniffi(default = 1.0)]
    pub w: f32,
}

impl Quat {
    pub(crate) fn checked(self) -> Result<math::Quat> {
        check_max(&[self.x, self.y, self.z, self.w].map(f64::from), 2.0, "rotation")?;
        let q = math::Quat::new(self.x, self.y, self.z, self.w);
        check(q.is_normalized(1.0e-5), "the length of the rotation is not 1")?;
        Ok(q)
    }
}

impl From<math::Quat> for Quat {
    fn from(q: math::Quat) -> Self {
        Self { x: q.get_x(), y: q.get_y(), z: q.get_z(), w: q.get_w() }
    }
}

/// How a body moves.
#[derive(Clone, Copy, Debug, PartialEq, Eq, uniffi::Enum)]
pub enum MotionType {
    /// It does not move.
    Static,
    /// Only its velocity moves it.
    Kinematic,
    /// Forces move it.
    Dynamic,
}

impl From<MotionType> for EMotionType {
    fn from(motion_type: MotionType) -> Self {
        match motion_type {
            MotionType::Static => Self::Static,
            MotionType::Kinematic => Self::Kinematic,
            MotionType::Dynamic => Self::Dynamic,
        }
    }
}

/// Two object layers that collide. They can be the same.
#[derive(Clone, Copy, Debug, uniffi::Record)]
#[allow(missing_docs)]
pub struct LayerPair {
    pub layer1: u16,
    pub layer2: u16,
}

/// The arguments of [`World::new`]. The memory for the maximum numbers is taken at once.
#[derive(Clone, Debug, uniffi::Record)]
pub struct WorldSettings {
    /// The broad phase layer of each object layer: at least 1 and at most 1024 layers, with numbers below 254. Give static
    /// and moving bodies different ones.
    pub broad_phase_layers: Vec<u16>,
    /// The object layers that collide. All others do not.
    pub colliding_layers: Vec<LayerPair>,
    /// The threads of a step, with the one that calls it: at most 64, and 0 for the number of CPUs.
    #[uniffi(default)]
    pub num_threads: u32,
    /// At most 1000000.
    #[uniffi(default = 65536)]
    pub max_bodies: u32,
    /// The pairs of bodies in a step whose bounding boxes touch: at most 1000000.
    #[uniffi(default = 65536)]
    pub max_body_pairs: u32,
    /// The contacts in a step: at most 250000.
    #[uniffi(default = 10240)]
    pub max_contact_constraints: u32,
    /// If [`Event::ContactPersisted`](crate::Event::ContactPersisted) is in the list of events: one for each contact in each
    /// step.
    #[uniffi(default = false)]
    pub persisted_events: bool,
}

/// Which sub groups of a [`CollisionGroup`] do not collide. It never changes, and all worlds can share it.
#[derive(uniffi::Object)]
pub struct GroupFilter {
    table: Arc<GroupFilterTable>,
    num_sub_groups: u32,
}

/// Two different sub groups.
#[derive(Clone, Copy, Debug, uniffi::Record)]
#[allow(missing_docs)]
pub struct SubGroupPair {
    pub sub_group1: u32,
    pub sub_group2: u32,
}

#[uniffi::export]
impl GroupFilter {
    /// For the sub groups from 0 to `num_sub_groups` - 1, from 1 to 4096 of them. All collide, but not these pairs, and not
    /// two bodies of one sub group.
    #[uniffi::constructor(default(ignored_pairs = []))]
    pub fn new(num_sub_groups: u32, ignored_pairs: Vec<SubGroupPair>) -> Result<Self> {
        check((1..=4096).contains(&num_sub_groups), "num_sub_groups is not from 1 to 4096")?;
        let mut table = GroupFilterTable::new(num_sub_groups);
        for SubGroupPair { sub_group1, sub_group2 } in ignored_pairs {
            check(sub_group1.max(sub_group2) < num_sub_groups, "a sub group of a pair does not exist")?;
            check(sub_group1 != sub_group2, "the sub groups of a pair are equal")?;
            table.disable_collision(sub_group1, sub_group2);
        }
        Ok(Self { table: Arc::new(table), num_sub_groups })
    }
}

/// Lets bodies ignore each other, for example those that a constraint connects. Bodies of different groups collide.
#[derive(Clone, uniffi::Record)]
pub struct CollisionGroup {
    /// The same object for all bodies of the group: with different ones they never collide.
    pub filter: Arc<GroupFilter>,
    /// For example a number for each door. All filters and ragdolls share these numbers. `u32::MAX` is not allowed.
    pub group: u32,
    /// Its number in the filter.
    #[uniffi(default = 0)]
    pub sub_group: u32,
}

/// In the engine the last number is for bodies without a group, which collide with all.
pub(crate) fn check_group(group: u32) -> Result<()> {
    check(group != u32::MAX, "a group cannot be u32::MAX")
}

impl CollisionGroup {
    pub(crate) fn checked(self) -> Result<jolt::CollisionGroup> {
        check(self.sub_group < self.filter.num_sub_groups, "the sub group does not exist")?;
        check_group(self.group)?;
        let group_filter = Some(self.filter.table.clone() as _);
        Ok(jolt::CollisionGroup { group_filter, group_id: self.group, sub_group_id: self.sub_group })
    }
}

/// The axes of the world on which a dynamic or kinematic body can move and turn. At least one of the first three is free:
/// to turn a body around a fixed point, use a constraint.
#[derive(Clone, Copy, Debug, PartialEq, Eq, uniffi::Record)]
#[allow(missing_docs)]
pub struct Freedom {
    #[uniffi(default = true)]
    pub move_x: bool,
    #[uniffi(default = true)]
    pub move_y: bool,
    #[uniffi(default = true)]
    pub move_z: bool,
    #[uniffi(default = true)]
    pub turn_x: bool,
    #[uniffi(default = true)]
    pub turn_y: bool,
    #[uniffi(default = true)]
    pub turn_z: bool,
}

impl Default for Freedom {
    fn default() -> Self {
        Self { move_x: true, move_y: true, move_z: true, turn_x: true, turn_y: true, turn_z: true }
    }
}

impl Freedom {
    pub(crate) fn checked(self) -> Result<EAllowedDOFs> {
        // A body that can only turn gets a velocity of NaN from a character, as in C++
        check(self.move_x || self.move_y || self.move_z, "freedom: the body cannot move on any axis")?;
        let axes = [self.move_x, self.move_y, self.move_z, self.turn_x, self.turn_y, self.turn_z];
        Ok(EAllowedDOFs(axes.into_iter().rev().fold(0, |bits, is_free| bits << 1 | u8::from(is_free))))
    }
}

/// The arguments of [`World::create_body`].
#[derive(Clone, uniffi::Record)]
pub struct BodySettings {
    /// Many bodies can have the same shape.
    pub shape: Arc<Shape>,
    /// How it moves. A dynamic body is less than about 1000 times longer than thick.
    pub motion_type: MotionType,
    /// The index in [`WorldSettings::broad_phase_layers`].
    pub object_layer: u16,
    /// Where the origin of the shape is.
    #[uniffi(default)]
    pub position: RVec3,
    #[uniffi(default)]
    #[allow(missing_docs)]
    pub rotation: Quat,
    /// In m/s.
    #[uniffi(default)]
    pub linear_velocity: Vec3,
    /// In rad/s.
    #[uniffi(default)]
    pub angular_velocity: Vec3,
    /// Usually from 0 to 1, at most 10.
    #[uniffi(default = 0.2)]
    pub friction: f32,
    /// 0 does not bounce, 1 keeps the speed. At most 10.
    #[uniffi(default = 0.0)]
    pub restitution: f32,
    /// A factor for the gravity, from -10 to 10.
    #[uniffi(default = 1.0)]
    pub gravity_factor: f32,
    /// It finds contacts, but nothing pushes it.
    #[uniffi(default = false)]
    pub is_sensor: bool,
    /// If it can go to sleep.
    #[uniffi(default = true)]
    pub allow_sleeping: bool,
    /// A value of the user.
    #[uniffi(default = 0)]
    pub user_data: u64,
    /// Without it, only the object layers decide with which bodies it collides.
    #[uniffi(default)]
    pub collision_group: Option<CollisionGroup>,
    /// The mass of a dynamic body, from 4e-9 to 1e9 kg. Without it the density is 1000 kg/m³. The shape gives the moments of
    /// inertia for this mass.
    #[uniffi(default = None)]
    pub mass: Option<f32>,
    /// The part of the velocity that a body loses in a second, for example by the air: from 0 to 1000, where a step can take
    /// all of it.
    #[uniffi(default = 0.05)]
    pub linear_damping: f32,
    /// The same for the angular velocity.
    #[uniffi(default = 0.05)]
    pub angular_damping: f32,
    /// The axes on which a dynamic or kinematic body can move and turn, for example for a game in 2D.
    #[uniffi(default)]
    pub freedom: Freedom,
    /// For small and fast dynamic bodies, such as a bullet: finds what is on the way of the body in a step, so that it does not
    /// go through a thin wall. It costs time, and other fast bodies do not need it. Not for a shape with a tip (a cone) or a
    /// negative scale. It does not find sensors on its way, and does nothing for a body that is a sensor.
    #[uniffi(default = false)]
    pub linear_cast: bool,
    /// Removes wrong contacts with the inner edges of a mesh, so that a body slides over it without bumps. It costs time.
    #[uniffi(default = false)]
    pub enhanced_internal_edge_removal: bool,
}

/// A copy of what a body is doing.
#[derive(Clone, Copy, Debug, PartialEq, uniffi::Record)]
pub struct BodyState {
    /// Where the origin of the shape is.
    pub position: RVec3,
    #[allow(missing_docs)]
    pub rotation: Quat,
    /// In m/s.
    pub linear_velocity: Vec3,
    /// In rad/s.
    pub angular_velocity: Vec3,
    /// False when it sleeps, is static or is not in the world.
    pub is_active: bool,
    /// If it is in the world.
    pub is_added: bool,
    /// The value of [`BodySettings::user_data`].
    pub user_data: u64,
}

/// A shape, with radii and half extents from 1e-4 to 1e5 m. It never changes, so all worlds and threads can share it.
#[derive(uniffi::Object)]
pub struct Shape(pub(crate) rustyjolt::physics::Shape);

#[uniffi::export]
impl Shape {
    /// A sphere around the origin.
    #[uniffi::constructor]
    pub fn sphere(radius: f32) -> Result<Self> {
        Ok(Self(SphereShape::new(check_range(radius, SIZES, "radius")?, None)?.into()))
    }

    /// A box around the origin. The convex radius rounds its edges for the collision, but the box does not grow.
    #[uniffi::constructor(name = "box", default(convex_radius = 0.05))]
    pub fn new_box(half_extent: Vec3, convex_radius: f32) -> Result<Self> {
        let Vec3 { x, y, z } = half_extent;
        for size in [x, y, z] {
            check_range(size, SIZES, "half_extent")?;
        }
        let convex_radius = check_range(convex_radius, 0.0..=*SIZES.end(), "convex_radius")?;
        Ok(Self(BoxShape::new(math::Vec3::new(x, y, z), convex_radius, None)?.into()))
    }

    /// A cylinder along Y with half spheres at its ends. `half_height` is without them.
    #[uniffi::constructor]
    pub fn capsule(half_height: f32, radius: f32) -> Result<Self> {
        check_range(half_height, SIZES, "half_height")?;
        check_range(radius, SIZES, "radius")?;
        Ok(Self(CapsuleShape::new(half_height, radius, None)?.into()))
    }
}
