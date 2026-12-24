// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

// The conversions are for layers of 16 bits
#![cfg_attr(feature = "object-layer-32", allow(clippy::useless_conversion))]

//! What the jobs of a step read and write of all bodies: fixed arrays of atomics, by the index of the body.
//!
//! All accesses are relaxed: the edges between the jobs publish the data. A value of several words can be torn when
//! another thread writes it at that moment, but each word is one that was written.

use crate::{BroadPhaseLayer, EBodyType, EMotionQuality, EMotionType, ObjectLayer, lanes::Lanes};
use rustyjolt_core::sync::{AtomicU32, AtomicU64, Ordering::Relaxed};
use rustyjolt_geometry::{AABox, Sphere};
use rustyjolt_math::{Quat, RVec3, Vec3};

fn load2(word: &AtomicU64) -> [f32; 2] {
    let v = word.load(Relaxed);
    [f32::from_bits(v as u32), f32::from_bits((v >> 32) as u32)]
}

fn store2(word: &AtomicU64, [a, b]: [f32; 2]) {
    word.store(u64::from(a.to_bits()) | u64::from(b.to_bits()) << 32, Relaxed);
}

fn load(word: &AtomicU32) -> f32 {
    f32::from_bits(word.load(Relaxed))
}

fn store(word: &AtomicU32, v: f32) {
    word.store(v.to_bits(), Relaxed);
}

/// Four atomics that start at 0.
fn zeros<const N: usize>() -> [AtomicU64; N] {
    [(); N].map(|()| AtomicU64::new(0))
}

/// Linear velocity and angular velocity, each as XY and ZW. W is +0, because the solver calculates with four lanes.
/// Pairs
/// of 64 bits are the fastest to copy to the private velocities of the solver.
#[repr(C, align(32))]
struct Velocity([AtomicU64; 4]);

/// XY, Z and W of a vector.
#[cfg(not(feature = "double-precision"))]
#[repr(C, align(16))]
struct Mix4(AtomicU64, AtomicU32, AtomicU32);

#[cfg(not(feature = "double-precision"))]
impl Mix4 {
    fn new() -> Self {
        Self(AtomicU64::new(0), AtomicU32::new(0), AtomicU32::new(0))
    }

    fn load(&self) -> [f32; 4] {
        let [x, y] = load2(&self.0);
        [x, y, load(&self.1), load(&self.2)]
    }

    fn store(&self, [x, y, z, w]: [f32; 4]) {
        store2(&self.0, [x, y]);
        store(&self.1, z);
        store(&self.2, w);
    }
}

/// The center of mass, with W = +0, and the rotation as XY and ZW.
#[cfg(not(feature = "double-precision"))]
#[repr(C, align(32))]
struct Pose(Mix4, [AtomicU64; 2]);

#[cfg(not(feature = "double-precision"))]
impl Pose {
    fn new() -> Self {
        Self(Mix4::new(), zeros())
    }

    fn position(&self) -> RVec3 {
        let [x, y, z, _] = self.0.load();
        RVec3::new(x, y, z)
    }

    fn set_position(&self, v: RVec3) {
        self.0.store([v[0], v[1], v[2], 0.0]);
    }
}

/// The center of mass, and the rotation as XY and ZW.
#[cfg(feature = "double-precision")]
#[repr(C, align(16))]
struct Pose([AtomicU64; 3], [AtomicU64; 2]);

#[cfg(feature = "double-precision")]
impl Pose {
    fn new() -> Self {
        Self(zeros(), zeros())
    }

    fn position(&self) -> RVec3 {
        let [x, y, z] = [0, 1, 2].map(|i| f64::from_bits(self.0[i].load(Relaxed)));
        RVec3::new(x, y, z)
    }

    fn set_position(&self, v: RVec3) {
        (0..3).for_each(|i| self.0[i].store(v[i].to_bits(), Relaxed));
    }
}

/// XY and Z of the minimum, then of the maximum: min.xy, min.z max.x, max.yz.
struct Bounds([AtomicU64; 3]);

// The places in `Warm::words`
const FORCE: usize = 0;
const TORQUE: usize = 3;
const SLEEP_SPHERES: usize = 6;
const SLEEP_TIMER: usize = 18;
const INDEX_IN_ACTIVE_BODIES: usize = 19;
const ISLAND_INDEX: usize = 20;
const OBJECT_LAYER: usize = 21;
const FLAGS: usize = 22;
const FRICTION: usize = 23;
const RESTITUTION: usize = 24;
const GRAVITY_FACTOR: usize = 25;
const LINEAR_DAMPING: usize = 26;
const ANGULAR_DAMPING: usize = 27;
const MAX_LINEAR_VELOCITY: usize = 28;
const MAX_ANGULAR_VELOCITY: usize = 29;
const NUM_WORDS: usize = 30;

/// What a job or step listener can write, but the solver does not need.
#[repr(C, align(64))]
struct Warm {
    words: [AtomicU32; NUM_WORDS],
    user_data: AtomicU64,
    #[cfg(feature = "double-precision")]
    sleep_offset: [AtomicU64; 3],
}

#[cfg(not(loom))]
const _: () = {
    let double = cfg!(feature = "double-precision");
    assert!(size_of::<Velocity>() == 32 && size_of::<Bounds>() == 24);
    assert!(size_of::<Pose>() == if double { 48 } else { 32 });
    assert!(size_of::<Warm>() == if double { 192 } else { 128 });
};

/// Bits of the flags of a body, for [`BodyArrays::get_flag`].
#[allow(missing_docs)]
pub mod body_flags {
    pub(super) const MOTION_TYPE: u32 = 0b11;
    pub(super) const SOFT_BODY: u32 = 1 << 2;
    pub(super) const LINEAR_CAST: u32 = 1 << 3;
    pub const IS_IN_BROAD_PHASE: u32 = 1 << 4;
    pub const IS_SENSOR: u32 = 1 << 5;
    pub const COLLIDE_KINEMATIC_VS_NON_DYNAMIC: u32 = 1 << 6;
    pub const USE_MANIFOLD_REDUCTION: u32 = 1 << 7;
    pub const APPLY_GYROSCOPIC_FORCE: u32 = 1 << 8;
    pub const ENHANCED_INTERNAL_EDGE_REMOVAL: u32 = 1 << 9;
    pub const ALLOW_SLEEPING: u32 = 1 << 10;
    pub const INVALIDATE_CONTACT_CACHE: u32 = 1 << 11;
    /// The body can become kinematic or dynamic. In C++ `mMotionProperties` is not null.
    pub const HAS_MOTION_PROPERTIES: u32 = 1 << 12;
    /// The collision group has a filter, which is code of the user.
    pub const HAS_GROUP_FILTER: u32 = 1 << 13;
    pub(super) const BROAD_PHASE_LAYER_SHIFT: u32 = 24;
    pub(super) const BROAD_PHASE_LAYER: u32 = 0xff << BROAD_PHASE_LAYER_SHIFT;
}
use body_flags::*;

/// The hot and warm data of all bodies. In C++ these are members of `Body` and `MotionProperties`.
///
/// The functions do not know if an index is in use and do not lock.
pub struct BodyArrays {
    velocity: Box<[Velocity]>,
    pose: Box<[Pose]>,
    bounds: Box<[Bounds]>,
    warm: Box<[Warm]>,
    /// The renderer for the submerged volumes of the bodies of the system.
    #[cfg(feature = "debug-renderer")]
    submerged: rustyjolt_core::sync::RwLock<Option<std::sync::Arc<dyn rustyjolt_debug::DebugRenderer>>>,
}

macro_rules! values {
    ($($(#[$doc:meta])* $get:ident $set:ident $type:ty: $load:ident $store:ident $word:ident;)*) => {
        $(
            $(#[$doc])*
            pub fn $get(&self, index: u32) -> $type {
                self.$load(index, $word)
            }

            #[doc = concat!("See [`", stringify!($get), "`](Self::", stringify!($get), ").")]
            pub fn $set(&self, index: u32, v: $type) {
                self.$store(index, $word, v);
            }
        )*
    };
}

impl BodyArrays {
    /// The value of an index that is in no list, as `cInactiveIndex` in C++.
    pub const INACTIVE_INDEX: u32 = !0;

    /// Arrays for bodies that are static, at the origin and not active.
    pub fn new(max_bodies: u32) -> Self {
        fn fill<T>(length: u32, new: impl Fn() -> T) -> Box<[T]> {
            (0..length).map(|_| new()).collect()
        }
        let arrays = Self {
            velocity: fill(max_bodies, || Velocity(zeros())),
            pose: fill(max_bodies, Pose::new),
            bounds: fill(max_bodies, || Bounds(zeros())),
            warm: fill(max_bodies, || Warm {
                words: [(); NUM_WORDS].map(|()| AtomicU32::new(0)),
                user_data: AtomicU64::new(0),
                #[cfg(feature = "double-precision")]
                sleep_offset: zeros(),
            }),
            #[cfg(feature = "debug-renderer")]
            submerged: Default::default(),
        };
        for index in 0..max_bodies {
            arrays.set_rotation(index, Quat::identity());
            arrays.set_index_in_active_bodies(index, Self::INACTIVE_INDEX);
            arrays.set_island_index(index, Self::INACTIVE_INDEX);
        }
        arrays
    }

    /// The maximum number of bodies.
    pub fn len(&self) -> u32 {
        self.warm.len() as u32
    }

    /// If there is no place for a body.
    pub fn is_empty(&self) -> bool {
        self.warm.is_empty()
    }

    #[cfg(feature = "debug-renderer")]
    pub(crate) fn set_submerged_renderer(&self, renderer: Option<std::sync::Arc<dyn rustyjolt_debug::DebugRenderer>>) {
        let mut kept = self.submerged.write().unwrap_or_else(|e| e.into_inner());
        let old = std::mem::replace(&mut *kept, renderer);
        // The drop of a renderer is its code
        drop(kept);
        drop(old);
    }

    #[cfg(feature = "debug-renderer")]
    pub(crate) fn submerged_renderer(&self) -> Option<std::sync::Arc<dyn rustyjolt_debug::DebugRenderer>> {
        self.submerged.read().unwrap_or_else(|e| e.into_inner()).clone()
    }

    /// Copies all data of a body.
    pub fn copy(&self, index: u32, from: &Self, from_index: u32) {
        self.set_velocities(index, from.get_velocities(from_index));
        self.set_center_of_mass_position(index, from.get_center_of_mass_position(from_index));
        self.set_rotation(index, from.get_rotation(from_index));
        self.set_bounds(index, &from.get_bounds(from_index));
        let (to, from) = (&self.warm[index as usize], &from.warm[from_index as usize]);
        to.words.iter().zip(&from.words).for_each(|(to, from)| to.store(from.load(Relaxed), Relaxed));
        to.user_data.store(from.user_data.load(Relaxed), Relaxed);
        #[cfg(feature = "double-precision")]
        to.sleep_offset.iter().zip(&from.sleep_offset).for_each(|(to, from)| to.store(from.load(Relaxed), Relaxed));
    }

    /// The linear and the angular velocity with four lanes for the solver. W is +0.
    pub fn get_velocities(&self, index: u32) -> [[f32; 4]; 2] {
        let [a, b, c, d] = [0, 1, 2, 3].map(|i| load2(&self.velocity[index as usize].0[i]));
        [[a[0], a[1], b[0], b[1]], [c[0], c[1], d[0], d[1]]]
    }

    /// See [`get_velocities`](Self::get_velocities). W is not used.
    pub fn set_velocities(&self, index: u32, [l, a]: [[f32; 4]; 2]) {
        let words = &self.velocity[index as usize].0;
        store2(&words[0], [l[0], l[1]]);
        store2(&words[1], [l[2], 0.0]);
        store2(&words[2], [a[0], a[1]]);
        store2(&words[3], [a[2], 0.0]);
    }

    /// As [`get_velocities`](Self::get_velocities).
    #[inline(always)]
    pub(crate) fn get_velocity_lanes(&self, index: u32) -> [Lanes; 2] {
        let [a, b, c, d] = &self.velocity[index as usize].0;
        [Lanes::from([a.load(Relaxed), b.load(Relaxed)]), Lanes::from([c.load(Relaxed), d.load(Relaxed)])]
    }

    /// As [`set_velocities`](Self::set_velocities).
    #[inline(always)]
    pub(crate) fn set_velocity_lanes(&self, index: u32, [l, a]: [Lanes; 2]) {
        debug_assert!(l.to_array()[3].to_bits() == 0 && a.to_array()[3].to_bits() == 0);
        let (words, [xy, zw], [ab, cd]) = (&self.velocity[index as usize].0, l.into(), a.into());
        words.iter().zip([xy, zw, ab, cd]).for_each(|(word, v): (&AtomicU64, u64)| word.store(v, Relaxed));
    }

    fn velocity(&self, index: u32, at: usize) -> Vec3 {
        let words = &self.velocity[index as usize].0;
        let ([x, y], [z, _]) = (load2(&words[at]), load2(&words[at + 1]));
        Vec3::new(x, y, z)
    }

    fn set_velocity(&self, index: u32, at: usize, v: Vec3) {
        let words = &self.velocity[index as usize].0;
        store2(&words[at], [v[0], v[1]]);
        store2(&words[at + 1], [v[2], 0.0]);
    }

    /// The velocity of the center of mass.
    pub fn get_linear_velocity(&self, index: u32) -> Vec3 {
        self.velocity(index, 0)
    }

    /// See [`get_linear_velocity`](Self::get_linear_velocity).
    pub fn set_linear_velocity(&self, index: u32, v: Vec3) {
        self.set_velocity(index, 0, v);
    }

    /// The angular velocity.
    pub fn get_angular_velocity(&self, index: u32) -> Vec3 {
        self.velocity(index, 2)
    }

    /// See [`get_angular_velocity`](Self::get_angular_velocity).
    pub fn set_angular_velocity(&self, index: u32, v: Vec3) {
        self.set_velocity(index, 2, v);
    }

    /// The position of the center of mass.
    pub fn get_center_of_mass_position(&self, index: u32) -> RVec3 {
        self.pose[index as usize].position()
    }

    /// See [`get_center_of_mass_position`](Self::get_center_of_mass_position).
    pub fn set_center_of_mass_position(&self, index: u32, v: RVec3) {
        self.pose[index as usize].set_position(v);
    }

    /// The rotation.
    pub fn get_rotation(&self, index: u32) -> Quat {
        let [x, y, z, w] = self.get_rotation_lanes(index).to_array();
        Quat::new(x, y, z, w)
    }

    /// The rotation in a register.
    #[inline(always)]
    pub(crate) fn get_rotation_lanes(&self, index: u32) -> Lanes {
        let [xy, zw] = &self.pose[index as usize].1;
        Lanes::from([xy.load(Relaxed), zw.load(Relaxed)])
    }

    /// See [`get_rotation`](Self::get_rotation).
    pub fn set_rotation(&self, index: u32, v: Quat) {
        self.set_rotation_lanes(index, v.into());
    }

    /// See [`get_rotation`](Self::get_rotation).
    #[inline(always)]
    pub(crate) fn set_rotation_lanes(&self, index: u32, v: Lanes) {
        let (words, [xy, zw]) = (&self.pose[index as usize].1, v.into());
        words[0].store(xy, Relaxed);
        words[1].store(zw, Relaxed);
    }

    /// The bounding box in world space.
    pub fn get_bounds(&self, index: u32) -> AABox {
        let [[a, b], [c, d], [e, f]] = [0, 1, 2].map(|i| load2(&self.bounds[index as usize].0[i]));
        AABox { min: Vec3::new(a, b, c), max: Vec3::new(d, e, f) }
    }

    /// See [`get_bounds`](Self::get_bounds).
    pub fn set_bounds(&self, index: u32, v: &AABox) {
        let words = &self.bounds[index as usize].0;
        store2(&words[0], [v.min[0], v.min[1]]);
        store2(&words[1], [v.min[2], v.max[0]]);
        store2(&words[2], [v.max[1], v.max[2]]);
    }

    fn word(&self, index: u32, word: usize) -> &AtomicU32 {
        &self.warm[index as usize].words[word]
    }

    fn u32(&self, index: u32, word: usize) -> u32 {
        self.word(index, word).load(Relaxed)
    }

    fn set_u32(&self, index: u32, word: usize, v: u32) {
        self.word(index, word).store(v, Relaxed);
    }

    fn f32(&self, index: u32, word: usize) -> f32 {
        load(self.word(index, word))
    }

    fn set_f32(&self, index: u32, word: usize, v: f32) {
        store(self.word(index, word), v);
    }

    fn vec3(&self, index: u32, word: usize) -> Vec3 {
        Vec3::new(self.f32(index, word), self.f32(index, word + 1), self.f32(index, word + 2))
    }

    fn set_vec3(&self, index: u32, word: usize, v: Vec3) {
        (0..3).for_each(|i| self.set_f32(index, word + i, v[i]));
    }

    values! {
        /// The force of this step.
        get_force set_force Vec3: vec3 set_vec3 FORCE;
        /// The torque of this step.
        get_torque set_torque Vec3: vec3 set_vec3 TORQUE;
        /// How long the body was slow enough to sleep.
        get_sleep_timer set_sleep_timer f32: f32 set_f32 SLEEP_TIMER;
        /// The place in the list of active bodies, or [`INACTIVE_INDEX`](Self::INACTIVE_INDEX).
        get_index_in_active_bodies set_index_in_active_bodies u32: u32 set_u32 INDEX_IN_ACTIVE_BODIES;
        /// The island of the last step, or [`INACTIVE_INDEX`](Self::INACTIVE_INDEX).
        get_island_index set_island_index u32: u32 set_u32 ISLAND_INDEX;
        /// The friction.
        get_friction set_friction f32: f32 set_f32 FRICTION;
        /// The restitution.
        get_restitution set_restitution f32: f32 set_f32 RESTITUTION;
        /// The factor for gravity.
        get_gravity_factor set_gravity_factor f32: f32 set_f32 GRAVITY_FACTOR;
        /// The linear damping.
        get_linear_damping set_linear_damping f32: f32 set_f32 LINEAR_DAMPING;
        /// The angular damping.
        get_angular_damping set_angular_damping f32: f32 set_f32 ANGULAR_DAMPING;
        /// The maximum linear velocity.
        get_max_linear_velocity set_max_linear_velocity f32: f32 set_f32 MAX_LINEAR_VELOCITY;
        /// The maximum angular velocity.
        get_max_angular_velocity set_max_angular_velocity f32: f32 set_f32 MAX_ANGULAR_VELOCITY;
    }

    /// One of the 3 spheres around the paths of the points that decide if the body can sleep.
    pub fn get_sleep_sphere(&self, index: u32, sphere: usize) -> Sphere {
        let word = SLEEP_SPHERES + 4 * sphere;
        Sphere::new(self.vec3(index, word), self.f32(index, word + 3))
    }

    /// See [`get_sleep_sphere`](Self::get_sleep_sphere).
    pub fn set_sleep_sphere(&self, index: u32, sphere: usize, v: &Sphere) {
        let word = SLEEP_SPHERES + 4 * sphere;
        self.set_vec3(index, word, v.get_center());
        self.set_f32(index, word + 3, v.get_radius());
    }

    /// The origin of the sleep spheres.
    #[cfg(feature = "double-precision")]
    pub fn get_sleep_offset(&self, index: u32) -> RVec3 {
        let [x, y, z] = [0, 1, 2].map(|i| f64::from_bits(self.warm[index as usize].sleep_offset[i].load(Relaxed)));
        RVec3::new(x, y, z)
    }

    /// See [`get_sleep_offset`](Self::get_sleep_offset).
    #[cfg(feature = "double-precision")]
    pub fn set_sleep_offset(&self, index: u32, v: RVec3) {
        (0..3).for_each(|i| self.warm[index as usize].sleep_offset[i].store(v[i].to_bits(), Relaxed));
    }

    /// The value of the user.
    pub fn get_user_data(&self, index: u32) -> u64 {
        self.warm[index as usize].user_data.load(Relaxed)
    }

    /// See [`get_user_data`](Self::get_user_data).
    pub fn set_user_data(&self, index: u32, v: u64) {
        self.warm[index as usize].user_data.store(v, Relaxed);
    }

    /// If one of the bits of [`body_flags`] is set.
    pub fn get_flag(&self, index: u32, flag: u32) -> bool {
        self.u32(index, FLAGS) & flag != 0
    }

    /// Changes a bit of [`body_flags`] and returns its old value. Other bits can change at the same time.
    pub fn set_flag(&self, index: u32, flag: u32, v: bool) -> bool {
        let word = self.word(index, FLAGS);
        let old = if v { word.fetch_or(flag, Relaxed) } else { word.fetch_and(!flag, Relaxed) };
        old & flag != 0
    }

    /// Changes a field of several bits. Two threads must not change the same field.
    fn set_field(&self, index: u32, mask: u32, v: u32) {
        let word = self.word(index, FLAGS);
        let mut old = word.load(Relaxed);
        while let Err(now) = word.compare_exchange_weak(old, old & !mask | v, Relaxed, Relaxed) {
            old = now;
        }
    }

    /// How the body moves.
    pub fn get_motion_type(&self, index: u32) -> EMotionType {
        match self.u32(index, FLAGS) & MOTION_TYPE {
            0 => EMotionType::Static,
            1 => EMotionType::Kinematic,
            _ => EMotionType::Dynamic,
        }
    }

    /// See [`get_motion_type`](Self::get_motion_type).
    pub fn set_motion_type(&self, index: u32, v: EMotionType) {
        self.set_field(index, MOTION_TYPE, v as u32);
    }

    /// If the body is rigid or soft.
    pub fn get_body_type(&self, index: u32) -> EBodyType {
        if self.get_flag(index, SOFT_BODY) { EBodyType::SoftBody } else { EBodyType::RigidBody }
    }

    /// See [`get_body_type`](Self::get_body_type).
    pub fn set_body_type(&self, index: u32, v: EBodyType) {
        self.set_flag(index, SOFT_BODY, v == EBodyType::SoftBody);
    }

    /// How well collisions are found at a high velocity.
    pub fn get_motion_quality(&self, index: u32) -> EMotionQuality {
        if self.get_flag(index, LINEAR_CAST) { EMotionQuality::LinearCast } else { EMotionQuality::Discrete }
    }

    /// See [`get_motion_quality`](Self::get_motion_quality).
    pub fn set_motion_quality(&self, index: u32, v: EMotionQuality) {
        self.set_flag(index, LINEAR_CAST, v == EMotionQuality::LinearCast);
    }

    /// The object layer.
    pub fn get_object_layer(&self, index: u32) -> ObjectLayer {
        ObjectLayer(self.u32(index, OBJECT_LAYER) as _)
    }

    /// The broad phase layer.
    pub fn get_broad_phase_layer(&self, index: u32) -> BroadPhaseLayer {
        BroadPhaseLayer((self.u32(index, FLAGS) >> BROAD_PHASE_LAYER_SHIFT) as u8)
    }

    /// Changes the object layer and the broad phase layer that belongs to it.
    pub fn set_layers(&self, index: u32, object_layer: ObjectLayer, broad_phase_layer: BroadPhaseLayer) {
        self.set_u32(index, OBJECT_LAYER, object_layer.0.into());
        self.set_field(index, BROAD_PHASE_LAYER, u32::from(broad_phase_layer.0) << BROAD_PHASE_LAYER_SHIFT);
    }
}

#[cfg(all(test, not(loom)))]
mod tests {
    use super::*;
    use rustyjolt_math::Real;

    fn bits(v: Vec3) -> [u32; 3] {
        [v[0].to_bits(), v[1].to_bits(), v[2].to_bits()]
    }

    /// Different bits for each call, with -0, infinity, denormals and NaN.
    fn values() -> impl FnMut() -> f32 {
        let mut n = 0_u32;
        move || {
            n += 1;
            f32::from_bits(match n % 7 {
                0 => 0x8000_0000 | n,
                1 => 0x8000_0000,
                2 => 0x7f80_0000,
                3 => 0x7fc0_0000 | n,
                _ => n.wrapping_mul(0x9e37_79b9),
            })
        }
    }

    /// Calls a setter with a value and expects the same bits from the getter and from a copy.
    #[test]
    fn values_keep_their_bits_and_their_place() {
        let (a, other) = (BodyArrays::new(3), BodyArrays::new(2));
        let mut f = values();
        // Write everything of all bodies before the first read: no value may overwrite another
        let mut expected = Vec::new();
        for i in 0..3 {
            let mut v = || Vec3::new(f(), f(), f());
            let vectors: [Vec3; 4] = std::array::from_fn(|_| v());
            a.set_linear_velocity(i, vectors[0]);
            a.set_angular_velocity(i, vectors[1]);
            a.set_force(i, vectors[2]);
            a.set_torque(i, vectors[3]);
            let bounds = AABox { min: v(), max: v() };
            a.set_bounds(i, &bounds);
            let centers: [Vec3; 3] = std::array::from_fn(|_| v());
            for (s, center) in centers.into_iter().enumerate() {
                a.set_sleep_sphere(i, s, &Sphere::new(center, 10.0 * i as f32 + s as f32));
            }
            let position = [f(), f(), f()].map(Real::from);
            a.set_center_of_mass_position(i, RVec3::new(position[0], position[1], position[2]));
            #[cfg(feature = "double-precision")]
            a.set_sleep_offset(i, RVec3::new(position[2], position[0], position[1]));
            let rotation = [f(), f(), f(), f()];
            a.set_rotation(i, Quat::new(rotation[0], rotation[1], rotation[2], rotation[3]));
            let setters = [
                BodyArrays::set_sleep_timer,
                BodyArrays::set_friction,
                BodyArrays::set_restitution,
                BodyArrays::set_gravity_factor,
                BodyArrays::set_linear_damping,
                BodyArrays::set_angular_damping,
                BodyArrays::set_max_linear_velocity,
                BodyArrays::set_max_angular_velocity,
            ];
            let floats = setters.map(|set| {
                let v = f();
                set(&a, i, v);
                v.to_bits()
            });
            a.set_index_in_active_bodies(i, 100 + i);
            a.set_island_index(i, 200 + i);
            a.set_user_data(i, u64::MAX - u64::from(i));
            a.set_layers(i, ObjectLayer((300 + i).try_into().unwrap()), BroadPhaseLayer(250 + i as u8));
            expected.push((vectors, bounds, centers, position, rotation, floats));
        }
        for i in 0..3 {
            other.copy(1, &a, i);
            for (a, at) in [(&a, i), (&other, 1)] {
                let (vectors, bounds, centers, position, rotation, floats) = &expected[i as usize];
                let read = [a.get_linear_velocity(at), a.get_angular_velocity(at), a.get_force(at), a.get_torque(at)];
                assert_eq!(read.map(bits), vectors.map(bits));
                let [linear, angular] = a.get_velocities(at).map(|v| v.map(f32::to_bits));
                assert_eq!((&linear[..3], linear[3]), (&bits(vectors[0])[..], 0));
                assert_eq!((&angular[..3], angular[3]), (&bits(vectors[1])[..], 0));
                let read = a.get_bounds(at);
                assert_eq!([read.min, read.max].map(bits), [bounds.min, bounds.max].map(bits));
                for (s, center) in centers.iter().enumerate() {
                    let sphere = a.get_sleep_sphere(at, s);
                    assert_eq!(bits(sphere.get_center()), bits(*center));
                    assert_eq!(sphere.get_radius(), 10.0 * i as f32 + s as f32);
                }
                let read = a.get_center_of_mass_position(at);
                assert_eq!([0, 1, 2].map(|c| read[c].to_bits()), position.map(Real::to_bits));
                #[cfg(feature = "double-precision")]
                {
                    let read = a.get_sleep_offset(at);
                    assert_eq!([1, 2, 0].map(|c| read[c].to_bits()), position.map(Real::to_bits));
                }
                let read = a.get_rotation(at);
                let read = [read.get_x(), read.get_y(), read.get_z(), read.get_w()];
                assert_eq!(read.map(f32::to_bits), rotation.map(f32::to_bits));
                let getters = [
                    BodyArrays::get_sleep_timer,
                    BodyArrays::get_friction,
                    BodyArrays::get_restitution,
                    BodyArrays::get_gravity_factor,
                    BodyArrays::get_linear_damping,
                    BodyArrays::get_angular_damping,
                    BodyArrays::get_max_linear_velocity,
                    BodyArrays::get_max_angular_velocity,
                ];
                assert_eq!(&getters.map(|get| get(a, at).to_bits()), floats);
                assert_eq!((a.get_index_in_active_bodies(at), a.get_island_index(at)), (100 + i, 200 + i));
                assert_eq!(a.get_user_data(at), u64::MAX - u64::from(i));
                assert_eq!(a.get_object_layer(at), ObjectLayer((300 + i).try_into().unwrap()));
                assert_eq!(a.get_broad_phase_layer(at), BroadPhaseLayer(250 + i as u8));
            }
        }
    }

    #[test]
    fn velocities_of_the_solver_are_those_of_the_body() {
        let a = BodyArrays::new(1);
        a.set_velocities(0, [[1.0, -0.0, 3.0, 0.0], [4.0, 5.0, -6.0, 0.0]]);
        assert_eq!(bits(a.get_linear_velocity(0)), bits(Vec3::new(1.0, -0.0, 3.0)));
        assert_eq!(bits(a.get_angular_velocity(0)), bits(Vec3::new(4.0, 5.0, -6.0)));
    }

    #[test]
    fn new_bodies_do_nothing() {
        let a = BodyArrays::new(2);
        assert_eq!(a.len(), 2);
        assert!(!a.is_empty() && BodyArrays::new(0).is_empty());
        assert_eq!(a.get_rotation(1), Quat::identity());
        assert_eq!(a.get_center_of_mass_position(1), RVec3::zero());
        assert_eq!(a.get_index_in_active_bodies(1), BodyArrays::INACTIVE_INDEX);
        assert_eq!(a.get_island_index(1), BodyArrays::INACTIVE_INDEX);
        assert_eq!(a.get_motion_type(1), EMotionType::Static);
        assert_eq!(a.get_body_type(1), EBodyType::RigidBody);
        assert_eq!(a.get_motion_quality(1), EMotionQuality::Discrete);
    }

    #[test]
    fn flags_do_not_change_each_other() {
        let a = BodyArrays::new(1);
        let flags = [
            IS_IN_BROAD_PHASE,
            IS_SENSOR,
            COLLIDE_KINEMATIC_VS_NON_DYNAMIC,
            USE_MANIFOLD_REDUCTION,
            APPLY_GYROSCOPIC_FORCE,
            ENHANCED_INTERNAL_EDGE_REMOVAL,
            ALLOW_SLEEPING,
            INVALIDATE_CONTACT_CACHE,
            HAS_MOTION_PROPERTIES,
            HAS_GROUP_FILTER,
        ];
        let state = |a: &BodyArrays| {
            let kinds = (a.get_motion_type(0), a.get_body_type(0), a.get_motion_quality(0), a.get_broad_phase_layer(0));
            (flags.map(|flag| a.get_flag(0, flag)), kinds)
        };
        for on in [true, false] {
            let kinds =
                (EMotionType::Kinematic, EBodyType::SoftBody, EMotionQuality::LinearCast, BroadPhaseLayer(0xa5));
            flags.iter().for_each(|&flag| _ = a.set_flag(0, flag, !on));
            a.set_motion_type(0, kinds.0);
            a.set_body_type(0, kinds.1);
            a.set_motion_quality(0, kinds.2);
            a.set_layers(0, ObjectLayer(0), kinds.3);
            for i in 0..flags.len() {
                assert_eq!(a.set_flag(0, flags[i], on), !on);
                assert_eq!(a.set_flag(0, flags[i], on), on);
                assert_eq!(state(&a), (std::array::from_fn(|j| if j <= i { on } else { !on }), kinds));
            }
        }
        for motion_type in [EMotionType::Dynamic, EMotionType::Static, EMotionType::Kinematic] {
            a.set_motion_type(0, motion_type);
            assert_eq!(a.get_motion_type(0), motion_type);
        }
        a.set_body_type(0, EBodyType::RigidBody);
        a.set_motion_quality(0, EMotionQuality::Discrete);
        a.set_layers(0, ObjectLayer(0), BroadPhaseLayer(0));
        let kinds = (EMotionType::Kinematic, EBodyType::RigidBody, EMotionQuality::Discrete, BroadPhaseLayer(0));
        assert_eq!(state(&a), ([false; 10], kinds));
    }

    /// Threads that change different flags of one body do not undo each other.
    #[test]
    #[cfg_attr(target_family = "wasm", ignore = "needs threads")]
    fn flags_from_several_threads() {
        let a = BodyArrays::new(1);
        std::thread::scope(|scope| {
            for flag in [IS_SENSOR, ALLOW_SLEEPING, INVALIDATE_CONTACT_CACHE] {
                let a = &a;
                scope.spawn(move || {
                    for i in 0..20_000 {
                        assert_eq!(a.set_flag(0, flag, i % 2 == 0), i % 2 != 0);
                    }
                });
            }
            for i in 0..20_000_u32 {
                let motion_type = if i.is_multiple_of(2) { EMotionType::Dynamic } else { EMotionType::Kinematic };
                a.set_motion_type(0, motion_type);
                assert_eq!(a.get_motion_type(0), motion_type);
            }
        });
        assert!(!a.get_flag(0, IS_SENSOR | ALLOW_SLEEPING | INVALIDATE_CONTACT_CACHE));
    }
}
