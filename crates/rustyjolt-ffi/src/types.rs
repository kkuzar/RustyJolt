// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! What crosses the border, and the checks of it.

use rustyjolt::math;
use rustyjolt::physics::{BodyID, BoxShape, CapsuleShape, CreateBodyError, EMotionType, ShapeError, SphereShape};
use std::sync::Arc;

/// The greatest size of a number. Its square fits into `f32`, and more has no use in a simulation.
const LIMIT: f64 = 1.0e12;

/// What went wrong.
#[derive(Clone, Debug, PartialEq, Eq, uniffi::Error)]
pub enum JoltError {
    /// No body has this ID: it was destroyed, or it is from another world.
    NoSuchBody,
    /// A value is not allowed, or the function is not allowed for this body now.
    InvalidArgument {
        /// Which one.
        text: String,
    },
    /// The world has the maximum number of bodies.
    TooManyBodies,
    /// The step is done, but it ignored some collisions: the limits in [`WorldSettings`] are too low.
    StepIncomplete {
        /// The bits of `EPhysicsUpdateError`: 1 and 4 for the contacts, 2 for the pairs of bodies.
        flags: u32,
    },
    /// The system gave no thread or no memory.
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

/// Also false for NaN.
fn check_size(values: &[f64], name: &str) -> Result<()> {
    check(values.iter().all(|v| v.abs() <= LIMIT), &format!("{name}: a number is not finite or above 1e12"))
}

/// A number that must not be negative.
pub(crate) fn positive(value: f32, name: &str) -> Result<f32> {
    check_size(&[value.into()], name)?;
    check(value >= 0.0, &format!("{name} is negative"))?;
    Ok(value)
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
    pub(crate) fn checked(self, name: &str) -> Result<math::Vec3> {
        check_size(&[self.x, self.y, self.z].map(f64::from), name)?;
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
        check_size(&[self.x, self.y, self.z], name)?;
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
        check_size(&[self.x, self.y, self.z, self.w].map(f64::from), "rotation")?;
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
}

/// The arguments of [`World::create_body`].
#[derive(Clone, uniffi::Record)]
pub struct BodySettings {
    /// Many bodies can have the same shape.
    pub shape: Arc<Shape>,
    /// How it moves.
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
    /// Usually from 0 to 1.
    #[uniffi(default = 0.2)]
    pub friction: f32,
    /// 0 does not bounce, 1 keeps the speed.
    #[uniffi(default = 0.0)]
    pub restitution: f32,
    /// A factor for the gravity.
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

/// A shape. It never changes, so all worlds and threads can share it.
#[derive(uniffi::Object)]
pub struct Shape(pub(crate) rustyjolt::physics::Shape);

#[uniffi::export]
impl Shape {
    /// A sphere around the origin.
    #[uniffi::constructor]
    pub fn sphere(radius: f32) -> Result<Self> {
        Ok(Self(SphereShape::new(positive(radius, "radius")?, None)?.into()))
    }

    /// A box around the origin. The convex radius rounds its edges for the collision, but the box does not grow.
    #[uniffi::constructor(name = "box", default(convex_radius = 0.05))]
    pub fn new_box(half_extent: Vec3, convex_radius: f32) -> Result<Self> {
        let half_extent = half_extent.checked("half_extent")?;
        Ok(Self(BoxShape::new(half_extent, positive(convex_radius, "convex_radius")?, None)?.into()))
    }

    /// A cylinder along Y with half spheres at its ends. `half_height` is without them.
    #[uniffi::constructor]
    pub fn capsule(half_height: f32, radius: f32) -> Result<Self> {
        Ok(Self(CapsuleShape::new(positive(half_height, "half_height")?, positive(radius, "radius")?, None)?.into()))
    }
}

/// The ID in the engine, if a body can have it: the highest bit is only for the broad phase.
pub(crate) fn body_id(id: u64) -> Result<BodyID> {
    if id < BodyID::BROAD_PHASE_BIT.into() { Ok(BodyID::new(id as u32)) } else { Err(JoltError::NoSuchBody) }
}
