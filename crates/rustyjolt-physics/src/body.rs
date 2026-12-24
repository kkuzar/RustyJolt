// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![allow(dead_code)] // Step 0: remove it when the callers exist
#![cfg_attr(not(feature = "double-precision"), allow(clippy::useless_conversion))] // `RVec3` to `Vec3`

use crate::bits::invalid;
use crate::body_flags::*;
use crate::soft_body::{SoftBodyCreationSettings, SoftBodyError, SoftBodyMotionProperties, SoftBodyMut, SoftBodyShape};
use crate::*;
use rustyjolt_geometry::{AABox, Plane, Sphere};
use rustyjolt_math::*;
use rustyjolt_stream::{BinaryState, StreamIn};
use std::borrow::Cow;
use std::io::Result;
use std::ops::Deref;
use std::sync::{Arc, OnceLock};

/// Reads a body. In C++ this is `const Body` with its `MotionProperties`.
///
/// A value of `MotionProperties` that the body does not have is a value that means nothing, and a debug build panics as
/// C++. See [`can_be_kinematic_or_dynamic`](Self::can_be_kinematic_or_dynamic).
#[derive(Clone, Copy)]
pub struct BodyRef<'a> {
    index: u32,
    arrays: &'a BodyArrays,
    cold: &'a ColdBody,
}

/// Changes what a job of the simulation or a step listener can change: velocities, forces and flags.
///
/// A step listener cannot move a body with it: the broad phase reads the position at that moment. As in C++ only a debug
/// build examines this.
#[derive(Clone, Copy)]
pub struct BodyStep<'a> {
    body: BodyRef<'a>,
    #[cfg(debug_assertions)]
    can_move: bool,
}

/// Changes everything in a body. For the functions of [`BodyRef`] and [`BodyStep`] use [`as_ref`](Self::as_ref) and
/// [`as_step`](Self::as_step).
pub struct BodyMut<'a> {
    index: u32,
    arrays: &'a BodyArrays,
    cold: &'a mut ColdBody,
}

/// A body that is not in a [`BodyManager`] and has no ID. See [`BodyInterface::create_body_without_id`].
pub struct Body(Box<(BodyArrays, ColdBody)>);

/// Why a body was not created.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum CreateBodyError {
    /// The maximum number of bodies is reached. It works again after a body is destroyed.
    Full,
    /// The ID is not valid, too high, or a body has its index.
    InvalidID,
    /// The settings have no shape or the shape has an error.
    Shape(ShapeError),
    /// The mass or inertia of a body that can be dynamic is not valid.
    Mass(Cow<'static, str>),
    /// A number is infinite or not a number, or the rotation is not normalized.
    NotFinite,
    /// The broad phase has no more nodes.
    OutOfNodes,
    /// The settings of a soft body cannot be used.
    SoftBody(SoftBodyError),
}

impl std::fmt::Display for CreateBodyError {
    fn fmt(&self, f: &mut std::fmt::Formatter) -> std::fmt::Result {
        match self {
            Self::Full => f.write_str("the maximum number of bodies is reached"),
            Self::InvalidID => f.write_str("the body ID is not valid or in use"),
            Self::Shape(error) => write!(f, "shape: {error}"),
            Self::Mass(text) => f.write_str(text),
            Self::NotFinite => f.write_str("a number is not finite, or the rotation is not normalized"),
            Self::OutOfNodes => OutOfNodes.fmt(f),
            Self::SoftBody(error) => write!(f, "soft body: {error}"),
        }
    }
}

impl std::error::Error for CreateBodyError {}

/// `R * D * R^-1` with the diagonal `D`.
fn rotated_inertia(rotation: Mat44, diagonal: Vec3) -> Mat44 {
    let scaled = Mat44::new(
        diagonal.splat_x() * rotation.get_column4(0),
        diagonal.splat_y() * rotation.get_column4(1),
        diagonal.splat_z() * rotation.get_column4(2),
        Vec4::new(0.0, 0.0, 0.0, 1.0),
    );
    rotation.multiply_3x3_right_transposed(scaled)
}

fn dofs_mask(allowed_dofs: EAllowedDOFs, axes: UVec4) -> UVec4 {
    UVec4::equals(UVec4::and(UVec4::replicate(allowed_dofs.0.into()), axes), axes)
}

/// Lowers the length to `max`.
fn clamped(v: Vec3, max: f32) -> Vec3 {
    let len_sq = v.length_sq();
    // NaN passes: C++ computes it for valid input, for example the push of a `CharacterVirtual` on a body without
    // translation
    debug_assert!(!len_sq.is_infinite());
    if len_sq > square(max) { v * (max / len_sq.sqrt()) } else { v }
}

/// The inverse inertia as C++ calculates it: an axis without inertia can give infinity.
fn invert_inertia(allowed_dofs: EAllowedDOFs, inv_mass: f32, mass_properties: &MassProperties) -> Inertia {
    if allowed_dofs.0 & 0b11_1000 == 0 {
        return Inertia::new(Vec3::zero(), Quat::identity());
    }
    // The inertia is proportional to the mass, so compare it relative to the mass
    match mass_properties.decompose_principal_moments_of_inertia() {
        Some((rotation, diagonal)) if !(diagonal / std_max(mass_properties.mass, 1.0e-12)).is_near_zero(1.0e-12) => {
            Inertia::new(diagonal.reciprocal(), rotation.get_quaternion())
        }
        // The inertia of a sphere with radius 1
        _ => Inertia::new(Vec3::replicate(2.5 * inv_mass), Quat::identity()),
    }
}

/// The inverse mass and inertia. The result can be used without a division by zero.
fn invert_mass(
    allowed_dofs: EAllowedDOFs,
    mass_properties: &MassProperties,
) -> std::result::Result<(f32, Inertia), CreateBodyError> {
    let error = |text: &'static str| Err(CreateBodyError::Mass(text.into()));
    let &MassProperties { mass, inertia } = mass_properties;
    if !mass.is_finite() || !(0..3).all(|i| (0..3).all(|j| inertia[(i, j)].is_finite())) {
        return error("The mass or inertia is infinite or not a number");
    }

    let inv_mass = if allowed_dofs.0 & 0b111 == 0 {
        0.0
    } else if mass > 0.0 {
        1.0 / mass
    } else {
        return error("The mass is not positive. Some shapes, such as meshes, cannot calculate it: provide it");
    };

    let inertia = invert_inertia(allowed_dofs, inv_mass, mass_properties);

    let diagonal = inertia.get_inverse_diagonal();
    if !inv_mass.is_finite() || !(0..3).all(|i| diagonal[i].is_finite()) {
        return error("The mass or inertia of an axis is too small");
    }
    // `get_body_creation_settings` gives the mass `f32::MAX` to a body that can only rotate. Relative to it each inertia is
    // zero, so that such a body cannot move. C++ does the same, with an assertion.
    let is_from_body = mass == f32::MAX && allowed_dofs.0 & 0b11_1000 != 0;
    if inv_mass == 0.0 && diagonal == Vec3::zero() && !is_from_body {
        return error("All axes are locked: use a static body");
    }
    Ok((inv_mass, inertia))
}

impl Body {
    /// The index of a body that is not active, or not in an island.
    pub const INACTIVE_INDEX: u32 = BodyArrays::INACTIVE_INDEX;

    /// A static body with this shape at the origin, in no layer and without friction.
    pub(crate) fn with_shape(shape: Shape) -> Self {
        let arrays = BodyArrays::new(1);
        arrays.set_layers(0, OBJECT_LAYER_INVALID, BROAD_PHASE_LAYER_INVALID);
        Self(Box::new((arrays, ColdBody::new(shape))))
    }

    /// Creates a body. C++ calls it `BodyManager::AllocateBody`.
    pub fn new(
        settings: &BodyCreationSettings,
        layer_interface: &dyn BroadPhaseLayerInterface,
    ) -> std::result::Result<Self, CreateBodyError> {
        let shape = settings.get_shape().map_err(CreateBodyError::Shape)?;
        let mut body = Self::with_shape(shape);
        body.0.0.set_flag(0, HAS_MOTION_PROPERTIES, settings.has_mass_properties());
        body.as_mut().apply_body_creation_settings(settings, layer_interface)?;
        Ok(body)
    }

    /// Creates a soft body. C++ calls it `BodyManager::AllocateSoftBody`.
    pub fn new_soft(
        settings: &SoftBodyCreationSettings,
        layer_interface: &dyn BroadPhaseLayerInterface,
    ) -> std::result::Result<Self, CreateBodyError> {
        let shape = Arc::new(SoftBodyShape::new(SoftBodyMotionProperties::default()));
        let mut body = Self::with_shape(shape.into());
        body.0.0.set_body_type(0, EBodyType::SoftBody);
        body.0.0.set_flag(0, HAS_MOTION_PROPERTIES, true);
        body.as_mut().apply_soft_body_creation_settings(settings, layer_interface)?;
        Ok(body)
    }

    /// The static body for constraints to the world. C++ calls it `sFixedToWorld`.
    pub fn fixed_to_world() -> BodyRef<'static> {
        static BODY: OnceLock<Body> = OnceLock::new();
        BODY.get_or_init(|| Self::with_shape(EmptyShape::empty().into())).as_ref()
    }

    /// Reads the body.
    pub fn as_ref(&self) -> BodyRef<'_> {
        BodyRef { index: 0, arrays: &self.0.0, cold: &self.0.1 }
    }

    /// Changes the body.
    pub fn as_mut(&mut self) -> BodyMut<'_> {
        let (arrays, cold) = &mut *self.0;
        BodyMut { index: 0, arrays, cold }
    }

    /// The data to put into a [`BodyManager`].
    pub(crate) fn into_parts(self) -> (BodyArrays, ColdBody) {
        *self.0
    }

    /// The opposite of [`into_parts`](Self::into_parts), for a body that was at `index`. It loses its ID.
    pub(crate) fn from_parts(arrays: &BodyArrays, index: u32, cold: ColdBody) -> Self {
        let own = BodyArrays::new(1);
        own.copy(0, arrays, index);
        Self(Box::new((own, ColdBody { id: BodyID::INVALID, ..cold })))
    }
}

impl<'a> BodyRef<'a> {
    pub(crate) fn new(index: u32, arrays: &'a BodyArrays, cold: &'a ColdBody) -> Self {
        Self { index, arrays, cold }
    }

    /// The index, for a value of `MotionProperties`.
    fn motion_index(self) -> u32 {
        debug_assert!(self.can_be_kinematic_or_dynamic());
        self.index
    }

    /// The cold data, for a value of `MotionProperties`.
    fn motion_cold(self) -> &'a ColdBody {
        debug_assert!(self.can_be_kinematic_or_dynamic());
        self.cold
    }

    fn relative_to_com(self, point: RVec3) -> Vec3 {
        Vec3::from(point - self.get_center_of_mass_position())
    }

    #[inline(always)]
    fn calculate_bounds(self) -> AABox {
        self.cold.shape.get_world_space_bounds_r(self.get_center_of_mass_transform(), Vec3::one())
    }

    /// The index in the arrays.
    pub fn get_index(self) -> u32 {
        self.index
    }

    /// The ID, invalid for a [`Body`].
    pub fn get_id(self) -> BodyID {
        self.cold.id
    }

    /// If the body is rigid or soft.
    pub fn get_body_type(self) -> EBodyType {
        self.arrays.get_body_type(self.index)
    }

    /// If the body is rigid.
    pub fn is_rigid_body(self) -> bool {
        self.get_body_type() == EBodyType::RigidBody
    }

    /// If the body is soft.
    pub fn is_soft_body(self) -> bool {
        self.get_body_type() == EBodyType::SoftBody
    }

    /// If the simulation moves the body now. A body that is not active sleeps.
    pub fn is_active(self) -> bool {
        self.get_index_in_active_bodies_internal() != Body::INACTIVE_INDEX
    }

    /// If the body never moves.
    pub fn is_static(self) -> bool {
        self.get_motion_type() == EMotionType::Static
    }

    /// If only its velocity moves the body.
    pub fn is_kinematic(self) -> bool {
        self.get_motion_type() == EMotionType::Kinematic
    }

    /// If forces move the body.
    pub fn is_dynamic(self) -> bool {
        self.get_motion_type() == EMotionType::Dynamic
    }

    /// If the motion type can change, see [`BodyCreationSettings::allow_dynamic_or_kinematic`].
    pub fn can_be_kinematic_or_dynamic(self) -> bool {
        self.arrays.get_flag(self.index, HAS_MOTION_PROPERTIES)
    }

    /// A sensor reports contacts but does not collide.
    pub fn is_sensor(self) -> bool {
        self.arrays.get_flag(self.index, IS_SENSOR)
    }

    /// If a kinematic body also gets contacts with kinematic and static bodies.
    pub fn get_collide_kinematic_vs_non_dynamic(self) -> bool {
        self.arrays.get_flag(self.index, COLLIDE_KINEMATIC_VS_NON_DYNAMIC)
    }

    /// If contacts with similar normals are combined.
    pub fn get_use_manifold_reduction(self) -> bool {
        self.arrays.get_flag(self.index, USE_MANIFOLD_REDUCTION)
    }

    /// If both bodies use manifold reduction.
    pub fn get_use_manifold_reduction_with_body(self, body2: BodyRef) -> bool {
        self.get_use_manifold_reduction() && body2.get_use_manifold_reduction()
    }

    /// If the gyroscopic force is applied (Dzhanibekov effect).
    pub fn get_apply_gyroscopic_force(self) -> bool {
        self.arrays.get_flag(self.index, APPLY_GYROSCOPIC_FORCE)
    }

    /// If the slower and better removal of internal edges is used.
    pub fn get_enhanced_internal_edge_removal(self) -> bool {
        self.arrays.get_flag(self.index, ENHANCED_INTERNAL_EDGE_REMOVAL)
    }

    /// If one of the bodies uses the enhanced internal edge removal.
    pub fn get_enhanced_internal_edge_removal_with_body(self, body2: BodyRef) -> bool {
        self.get_enhanced_internal_edge_removal() || body2.get_enhanced_internal_edge_removal()
    }

    /// How the body moves.
    pub fn get_motion_type(self) -> EMotionType {
        self.arrays.get_motion_type(self.index)
    }

    /// How well collisions are found at a high velocity.
    pub fn get_motion_quality(self) -> EMotionQuality {
        self.arrays.get_motion_quality(self.index)
    }

    /// The broad phase layer.
    pub fn get_broad_phase_layer(self) -> BroadPhaseLayer {
        self.arrays.get_broad_phase_layer(self.index)
    }

    /// The object layer.
    pub fn get_object_layer(self) -> ObjectLayer {
        self.arrays.get_object_layer(self.index)
    }

    /// The collision group.
    pub fn get_collision_group(self) -> &'a CollisionGroup {
        self.cold.collision_group.get()
    }

    /// If the body can go to sleep.
    pub fn get_allow_sleeping(self) -> bool {
        self.arrays.get_flag(self.motion_index(), ALLOW_SLEEPING)
    }

    /// The friction: 0 is none, and at 1 the friction force can be as large as the normal force.
    pub fn get_friction(self) -> f32 {
        self.arrays.get_friction(self.index)
    }

    /// The restitution: 0 is inelastic and 1 is elastic.
    pub fn get_restitution(self) -> f32 {
        self.arrays.get_restitution(self.index)
    }

    /// The arrays with the hot and warm data of this body.
    pub(crate) fn arrays(self) -> &'a BodyArrays {
        self.arrays
    }

    /// As [`get_allowed_dofs`](Self::get_allowed_dofs), also for a static body.
    #[inline]
    pub(crate) fn get_allowed_dofs_unchecked(self) -> EAllowedDOFs {
        self.cold.allowed_dofs
    }

    /// The velocity of the center of mass (unit: m/s).
    pub fn get_linear_velocity(self) -> Vec3 {
        if self.is_static() { Vec3::zero() } else { self.arrays.get_linear_velocity(self.motion_index()) }
    }

    /// The angular velocity (unit: rad/s).
    pub fn get_angular_velocity(self) -> Vec3 {
        if self.is_static() { Vec3::zero() } else { self.arrays.get_angular_velocity(self.motion_index()) }
    }

    /// The velocity of a point relative to the center of mass, in world space.
    pub fn get_point_velocity_com(self, point_relative_to_com: Vec3) -> Vec3 {
        if self.is_static() {
            return Vec3::zero();
        }
        let (arrays, index) = (self.arrays, self.motion_index());
        arrays.get_linear_velocity(index) + arrays.get_angular_velocity(index).cross(point_relative_to_com)
    }

    /// The velocity of a point in world space.
    pub fn get_point_velocity(self, point: RVec3) -> Vec3 {
        self.get_point_velocity_com(self.relative_to_com(point))
    }

    /// The force that was added since the last update (unit: N).
    pub fn get_accumulated_force(self) -> Vec3 {
        debug_assert!(self.is_dynamic());
        self.arrays.get_force(self.index)
    }

    /// The torque that was added since the last update (unit: N m).
    pub fn get_accumulated_torque(self) -> Vec3 {
        debug_assert!(self.is_dynamic());
        self.arrays.get_torque(self.index)
    }

    /// The inverse inertia in world space. The body must be dynamic.
    pub fn get_inverse_inertia(self) -> Mat44 {
        self.get_inverse_inertia_for_rotation(Mat44::rotation(self.get_rotation()))
    }

    /// The part of the shape below a surface of water.
    pub fn get_submerged_volume(self, surface_position: RVec3, surface_normal: Vec3) -> SubmergedVolume {
        // Relative to the body, for precision
        let point = surface_position - self.get_center_of_mass_position();
        let surface = Plane::from_point_and_normal_r(point, surface_normal);
        let volume =
            || self.cold.shape.get_submerged_volume(Mat44::rotation(self.get_rotation()), Vec3::one(), &surface);
        #[cfg(feature = "debug-renderer")]
        {
            let center = self.get_center_of_mass_position();
            crate::draw::submerged_of_body(self.arrays.submerged_renderer(), center, volume)
        }
        #[cfg(not(feature = "debug-renderer"))]
        volume()
    }

    /// If the body was added to the world.
    pub fn is_in_broad_phase(self) -> bool {
        self.arrays.get_flag(self.index, IS_IN_BROAD_PHASE)
    }

    /// If the contacts of the last step cannot be used again.
    pub fn is_collision_cache_invalid(self) -> bool {
        self.arrays.get_flag(self.index, INVALIDATE_CONTACT_CACHE)
    }

    /// The shape.
    pub fn get_shape(self) -> &'a Shape {
        &self.cold.shape
    }

    /// A snapshot of the state of a soft body, `None` for a rigid body.
    pub fn get_soft_body(self) -> Option<Arc<SoftBodyMotionProperties>> {
        self.soft_body_shape().map(|shape| shape.snapshot())
    }

    fn soft_body_shape(self) -> Option<&'a SoftBodyShape> {
        // A rigid body can have the shape of a soft body too
        if self.is_soft_body() { self.cold.shape.as_soft_body().map(|shape| &**shape) } else { None }
    }

    /// The settings that would create the soft body again. As in C++ `make_rotation_identity` is true, although the
    /// rotation of the body is returned: the vertices of the new body start at those of the shared settings.
    pub fn get_soft_body_creation_settings(self) -> Option<SoftBodyCreationSettings> {
        let motion = self.get_soft_body()?;
        Some(SoftBodyCreationSettings {
            settings: Some(motion.get_settings().clone()),
            position: self.get_position(),
            rotation: self.get_rotation(),
            user_data: self.get_user_data(),
            object_layer: self.get_object_layer(),
            collision_group: self.get_collision_group().clone(),
            friction: self.get_friction(),
            restitution: self.get_restitution(),
            num_iterations: motion.num_iterations,
            linear_damping: self.get_linear_damping(),
            max_linear_velocity: self.get_max_linear_velocity(),
            gravity_factor: self.get_gravity_factor(),
            pressure: motion.pressure,
            update_position: motion.update_position,
            vertex_radius: motion.vertex_radius,
            allow_sleeping: self.get_allow_sleeping(),
            faces_double_sided: motion.faces_double_sided,
            make_rotation_identity: true,
        })
    }

    /// The position of the origin of the shape.
    pub fn get_position(self) -> RVec3 {
        self.get_center_of_mass_position() - self.get_rotation() * self.cold.shape.get_center_of_mass()
    }

    /// The rotation.
    pub fn get_rotation(self) -> Quat {
        self.arrays.get_rotation(self.index)
    }

    /// The rotation in a register.
    #[inline(always)]
    pub(crate) fn get_rotation_lanes(self) -> Lanes {
        self.arrays.get_rotation_lanes(self.index)
    }

    /// The transform of the origin of the shape.
    pub fn get_world_transform(self) -> RMat44 {
        self.get_center_of_mass_transform().pre_translated(-self.cold.shape.get_center_of_mass())
    }

    /// The position of the center of mass.
    pub fn get_center_of_mass_position(self) -> RVec3 {
        self.arrays.get_center_of_mass_position(self.index)
    }

    /// The transform of the center of mass.
    pub fn get_center_of_mass_transform(self) -> RMat44 {
        RMat44::rotation_translation(self.get_rotation(), self.get_center_of_mass_position())
    }

    /// The inverse of [`get_center_of_mass_transform`](Self::get_center_of_mass_transform).
    pub fn get_inverse_center_of_mass_transform(self) -> RMat44 {
        RMat44::inverse_rotation_translation(self.get_rotation(), self.get_center_of_mass_position())
    }

    /// The bounding box in world space.
    pub fn get_world_space_bounds(self) -> AABox {
        self.arrays.get_bounds(self.index)
    }

    /// A value of the user.
    pub fn get_user_data(self) -> u64 {
        self.arrays.get_user_data(self.index)
    }

    /// The normal at a point on the surface.
    pub fn get_world_space_surface_normal(self, id: SubShapeID, position: RVec3) -> Vec3 {
        let inv_com = self.get_inverse_center_of_mass_transform();
        let normal = self.cold.shape.get_surface_normal(id, Vec3::from(inv_com * position));
        inv_com.multiply_3x3_transposed(normal).normalized()
    }

    /// The shape with the transform of the body, which can be used after the body changes.
    pub fn get_transformed_shape(self) -> TransformedShape {
        let shape = Some(self.cold.shape.clone());
        let (position, rotation) = (self.get_center_of_mass_position(), self.get_rotation());
        TransformedShape::new(position, rotation, shape, self.cold.id, SubShapeIDCreator::default())
    }

    /// The sleep timer, and the centers and radii of the spheres of the sleep test.
    #[cfg(feature = "debug-renderer")]
    pub(crate) fn get_sleep_state(self) -> (f32, [(RVec3, f32); 3]) {
        let index = self.motion_index();
        let spheres = std::array::from_fn(|i| {
            let sphere = self.arrays.get_sleep_sphere(index, i);
            #[cfg(feature = "double-precision")]
            let center = self.arrays.get_sleep_offset(index) + sphere.get_center();
            #[cfg(not(feature = "double-precision"))]
            let center = sphere.get_center();
            (center, sphere.get_radius())
        });
        (self.arrays.get_sleep_timer(index), spheres)
    }

    /// The points that decide if the body can sleep: the center of mass, and one on each of the two
    /// longest axes of the bounding box.
    pub fn get_sleep_test_points(self) -> [RVec3; 3] {
        let position = self.get_center_of_mass_position();
        let extent = self.cold.shape.get_local_bounds().get_extent();
        let (a, b) = [(1, 2), (0, 2), (0, 1)][extent.get_lowest_component_index()];
        let rotation = Mat44::rotation(self.get_rotation());
        [position, position + extent[a] * rotation.get_column3(a), position + extent[b] * rotation.get_column3(b)]
    }

    /// The settings that create this body again.
    pub fn get_body_creation_settings(self) -> BodyCreationSettings {
        debug_assert!(self.is_rigid_body());
        let (arrays, index, has_motion) = (self.arrays, self.index, self.can_be_kinematic_or_dynamic());
        let mass_properties_override = if has_motion {
            let inv_inertia = self.get_local_space_inverse_inertia_unchecked();
            MassProperties {
                mass: if self.cold.inv_mass != 0.0 { 1.0 / self.cold.inv_mass } else { f32::MAX },
                inertia: inv_inertia.try_inversed_3x3().unwrap_or_else(|| {
                    // Prevent a division by zero
                    let diagonal = Vec3::max(inv_inertia.get_diagonal3(), Vec3::replicate(f32::MIN_POSITIVE));
                    Mat44::scale(diagonal.reciprocal())
                }),
            }
        } else {
            MassProperties { mass: f32::MAX, inertia: Mat44::scale(Vec3::replicate(f32::MAX)) }
        };
        // The arrays have zeros for what a body without motion properties does not have
        BodyCreationSettings {
            position: self.get_position(),
            rotation: self.get_rotation(),
            linear_velocity: arrays.get_linear_velocity(index),
            angular_velocity: arrays.get_angular_velocity(index),
            user_data: self.get_user_data(),
            object_layer: self.get_object_layer(),
            collision_group: self.cold.collision_group.get().clone(),
            motion_type: self.get_motion_type(),
            allowed_dofs: self.cold.allowed_dofs,
            allow_dynamic_or_kinematic: has_motion,
            is_sensor: self.is_sensor(),
            collide_kinematic_vs_non_dynamic: self.get_collide_kinematic_vs_non_dynamic(),
            use_manifold_reduction: self.get_use_manifold_reduction(),
            apply_gyroscopic_force: self.get_apply_gyroscopic_force(),
            motion_quality: self.get_motion_quality(),
            enhanced_internal_edge_removal: self.get_enhanced_internal_edge_removal(),
            allow_sleeping: !has_motion || self.get_allow_sleeping(),
            friction: self.get_friction(),
            restitution: self.get_restitution(),
            linear_damping: arrays.get_linear_damping(index),
            angular_damping: arrays.get_angular_damping(index),
            max_linear_velocity: arrays.get_max_linear_velocity(index),
            max_angular_velocity: arrays.get_max_angular_velocity(index),
            gravity_factor: if has_motion { self.get_gravity_factor() } else { 1.0 },
            num_velocity_steps_override: self.cold.num_velocity_steps_override,
            num_position_steps_override: self.cold.num_position_steps_override,
            override_mass_properties: EOverrideMassProperties::MassAndInertiaProvided,
            mass_properties_override,
            shape_ptr: Some(self.cold.shape.clone()),
            ..BodyCreationSettings::default()
        }
    }

    /// The directions and axes in which the body can move.
    pub fn get_allowed_dofs(self) -> EAllowedDOFs {
        self.motion_cold().allowed_dofs
    }

    /// The maximum linear velocity (unit: m/s).
    pub fn get_max_linear_velocity(self) -> f32 {
        self.arrays.get_max_linear_velocity(self.motion_index())
    }

    /// The maximum angular velocity (unit: rad/s).
    pub fn get_max_angular_velocity(self) -> f32 {
        self.arrays.get_max_angular_velocity(self.motion_index())
    }

    /// The linear damping: `dv/dt = -c * v`.
    pub fn get_linear_damping(self) -> f32 {
        self.arrays.get_linear_damping(self.motion_index())
    }

    /// The angular damping: `dw/dt = -c * w`.
    pub fn get_angular_damping(self) -> f32 {
        self.arrays.get_angular_damping(self.motion_index())
    }

    /// The factor for gravity.
    pub fn get_gravity_factor(self) -> f32 {
        self.arrays.get_gravity_factor(self.motion_index())
    }

    /// One divided by the mass. The body must be dynamic.
    pub fn get_inverse_mass(self) -> f32 {
        debug_assert!(self.is_dynamic());
        self.cold.inv_mass
    }

    /// As [`get_inverse_mass`](Self::get_inverse_mass), also for a body that is not dynamic.
    pub fn get_inverse_mass_unchecked(self) -> f32 {
        self.motion_cold().inv_mass
    }

    /// The diagonal of the inverse inertia. The body must be dynamic.
    pub fn get_inverse_inertia_diagonal(self) -> Vec3 {
        debug_assert!(self.is_dynamic());
        self.cold.inertia.get_inverse_diagonal()
    }

    /// The rotation from the space of the diagonal to the space of the body.
    pub fn get_inertia_rotation(self) -> Quat {
        self.motion_cold().inertia.get_rotation()
    }

    /// The inverse inertia with the axes of its rotation.
    pub fn get_inertia(self) -> &'a Inertia {
        &self.motion_cold().inertia
    }

    /// The inverse inertia in the space of the body. The body must be dynamic.
    pub fn get_local_space_inverse_inertia(self) -> Mat44 {
        debug_assert!(self.is_dynamic());
        self.get_local_space_inverse_inertia_unchecked()
    }

    /// As [`get_local_space_inverse_inertia`](Self::get_local_space_inverse_inertia), also for a body that is not dynamic.
    pub fn get_local_space_inverse_inertia_unchecked(self) -> Mat44 {
        let inertia = self.get_inertia();
        rotated_inertia(inertia.get_rotation_matrix(), inertia.get_inverse_diagonal())
    }

    /// The inverse inertia for another rotation of the body.
    #[inline]
    pub fn get_inverse_inertia_for_rotation(self, rotation: Mat44) -> Mat44 {
        debug_assert!(self.is_dynamic());
        let m = contact_solver::inverse_inertia(self, &rotation.into(), 1.0, self.cold.allowed_dofs.0);
        let [x, y, z] = m.0.map(|column| {
            let [x, y, z, w] = column.to_array();
            Vec4::new(x, y, z, w)
        });
        Mat44::new(x, y, z, Vec4::new(0.0, 0.0, 0.0, 1.0))
    }

    /// Multiplies `v` with the inverse inertia in world space.
    #[inline(always)]
    pub fn multiply_world_space_inverse_inertia_by_vector(self, body_rotation: Quat, v: Vec3) -> Vec3 {
        debug_assert!(self.is_dynamic());
        let inertia = &self.cold.inertia;
        let v = self.lock_angular(v);
        let rotation = Mat44::rotation(body_rotation * inertia.get_rotation());
        let v = rotation.multiply_3x3(inertia.get_inverse_diagonal() * rotation.multiply_3x3_transposed(v));
        self.lock_angular(v)
    }

    /// All bits of a component are set when the body can move along that axis.
    pub fn get_linear_dofs_mask(self) -> UVec4 {
        dofs_mask(self.get_allowed_dofs(), UVec4::new(1, 2, 4, 0))
    }

    /// Sets the components to 0 along which the body cannot move.
    pub fn lock_translation(self, v: Vec3) -> Vec3 {
        Vec3::and(v, self.get_linear_dofs_mask().reinterpret_as_float().into())
    }

    /// All bits of a component are set when the body can rotate around that axis.
    pub fn get_angular_dofs_mask(self) -> UVec4 {
        dofs_mask(self.get_allowed_dofs(), UVec4::new(8, 16, 32, 0))
    }

    /// Sets the components to 0 around which the body cannot rotate.
    pub fn lock_angular(self, v: Vec3) -> Vec3 {
        Vec3::and(v, self.get_angular_dofs_mask().reinterpret_as_float().into())
    }

    /// The number of velocity iterations for the island of this body; 0 is the default.
    pub fn get_num_velocity_steps_override(self) -> u32 {
        self.motion_cold().num_velocity_steps_override
    }

    /// The number of position iterations for the island of this body; 0 is the default.
    pub fn get_num_position_steps_override(self) -> u32 {
        self.motion_cold().num_position_steps_override
    }

    /// If the pair must be tested. This body must be active. Only one order of the pair gives true.
    pub fn find_colliding_pairs_can_collide(self, body2: BodyRef) -> bool {
        debug_assert!(!self.is_soft_body());

        // One of the bodies must be dynamic, or a kinematic body meets a sensor, or the user wants these contacts
        let can_collide = self.get_collide_kinematic_vs_non_dynamic()
            || body2.get_collide_kinematic_vs_non_dynamic()
            || self.is_dynamic()
            || body2.is_dynamic()
            || (self.is_kinematic() && body2.is_sensor())
            || (body2.is_kinematic() && self.is_sensor());
        if !can_collide {
            return false;
        }

        let index = self.get_index_in_active_bodies_internal();
        debug_assert!(index != Body::INACTIVE_INDEX, "body 1 must be active");

        // The pair (A, B) must collide and (B, A) not, or the collision is handled twice. A is active. An inactive B
        // has the highest index, so A < B. When B becomes active now, it gets an index at the end of the list, so A < B
        // stays true. If both are active, also when one is static, one of the two orders has A < B. If A is B, neither has.
        const { assert!(Body::INACTIVE_INDEX == u32::MAX) };
        if !body2.is_soft_body() && index >= body2.get_index_in_active_bodies_internal() {
            return false;
        }
        debug_assert!(self.get_id() != body2.get_id());

        self.cold.collision_group.get().can_collide(body2.cold.collision_group.get())
    }

    /// The place in the list of active bodies, or [`Body::INACTIVE_INDEX`].
    pub fn get_index_in_active_bodies_internal(self) -> u32 {
        self.arrays.get_index_in_active_bodies(self.index)
    }

    /// The island of the last step, or [`Body::INACTIVE_INDEX`].
    pub fn get_island_index_internal(self) -> u32 {
        self.arrays.get_island_index(self.motion_index())
    }

    /// Saves what the simulation changes.
    pub fn save_state(self, stream: &mut StateRecorder) -> Result<()> {
        self.get_center_of_mass_position().save_binary_state(stream)?;
        self.get_rotation().save_binary_state(stream)?;
        if self.can_be_kinematic_or_dynamic() {
            let (arrays, index) = (self.arrays, self.index);
            arrays.get_linear_velocity(index).save_binary_state(stream)?;
            arrays.get_angular_velocity(index).save_binary_state(stream)?;
            arrays.get_force(index).save_binary_state(stream)?;
            arrays.get_torque(index).save_binary_state(stream)?;
            #[cfg(feature = "double-precision")]
            arrays.get_sleep_offset(index).save_binary_state(stream)?;
            for i in 0..3 {
                let sphere = arrays.get_sleep_sphere(index, i);
                sphere.get_center().save_binary_state(stream)?;
                sphere.get_radius().save_binary_state(stream)?;
            }
            arrays.get_sleep_timer(index).save_binary_state(stream)?;
            self.get_allow_sleeping().save_binary_state(stream)?;
        }
        if let Some(motion) = self.get_soft_body() {
            motion.save_state(stream)?;
        }
        Ok(())
    }

    /// For assertions: the bounding box belongs to the position.
    pub fn validate_cached_bounds(self) {
        debug_assert!(
            self.calculate_bounds() == self.get_world_space_bounds(),
            "the bounding box is not that of the position"
        );
    }

    /// For assertions: a body that does not move has no velocity.
    pub fn validate_motion(self) {
        debug_assert!(
            self.is_static()
                || self.is_active()
                || (self.get_linear_velocity().is_near_zero(1.0e-12)
                    && self.get_angular_velocity().is_near_zero(1.0e-12)),
            "a sleeping body has a velocity"
        );
    }
}

impl<'a> Deref for BodyStep<'a> {
    type Target = BodyRef<'a>;

    fn deref(&self) -> &BodyRef<'a> {
        &self.body
    }
}

/// Many functions read a value and write it back in two steps, such as `add_force`. As in C++ this is safe because
/// only one thread changes a body at a time: the jobs of a step own the bodies that they change. Only step listeners can
/// change one body from two threads at the same time. Then one of the two changes can be lost, but each word stays valid;
/// in C++ that is a data race. The flags have no such limit: they change with one atomic operation.
impl<'a> BodyStep<'a> {
    pub(crate) fn new(body: BodyRef<'a>) -> Self {
        Self {
            body,
            #[cfg(debug_assertions)]
            can_move: true,
        }
    }

    /// As [`BodyMut::set_collision_group`] in a step, without `&mut`. See [`GroupCell::push`].
    pub(crate) fn push_collision_group(self, group: CollisionGroup) -> bool {
        self.body.arrays.set_flag(self.body.index, HAS_GROUP_FILTER, group.group_filter.is_some());
        self.body.cold.collision_group.push(group)
    }

    /// See [`BodyMut::set_motion_type`].
    pub(crate) fn set_motion_type_internal(self, motion_type: EMotionType) {
        let (arrays, index, body) = (self.body.arrays, self.body.index, self.body);
        if body.get_motion_type() == motion_type {
            return;
        }
        debug_assert!(motion_type == EMotionType::Static || body.can_be_kinematic_or_dynamic());
        debug_assert!(motion_type != EMotionType::Static || !body.is_active(), "deactivate the body first");
        debug_assert!(motion_type == EMotionType::Dynamic || !body.is_soft_body());
        arrays.set_motion_type(index, motion_type);
        if motion_type == EMotionType::Static {
            arrays.set_linear_velocity(index, Vec3::zero());
            arrays.set_angular_velocity(index, Vec3::zero());
        }
        if motion_type != EMotionType::Dynamic {
            arrays.set_force(index, Vec3::zero());
            arrays.set_torque(index, Vec3::zero());
        }
    }

    /// See [`BodyMut::set_object_layer_internal`].
    pub(crate) fn set_object_layer_internal(self, layer: ObjectLayer, layer_interface: &dyn BroadPhaseLayerInterface) {
        let broad_phase_layer = layer_interface.get_broad_phase_layer(layer);
        self.body.arrays.set_layers(self.body.index, layer, broad_phase_layer);
    }

    /// For [`StepListenerContext::body_mut`]: position and rotation can only be read.
    pub(crate) fn for_listener(body: BodyRef<'a>) -> Self {
        Self {
            body,
            #[cfg(debug_assertions)]
            can_move: false,
        }
    }

    fn assert_can_move(self) {
        #[cfg(debug_assertions)]
        assert!(self.can_move, "a step listener cannot move a body");
    }

    /// [`BodyRef::lock_translation`], faster when no axis is locked.
    #[inline(always)]
    fn lock_step(self, v: Vec3) -> Vec3 {
        contact_solver::lock_translation(v.into(), self.cold.allowed_dofs.0).into()
    }

    #[inline(always)]
    fn set_position_step(self, position: RVec3) {
        self.assert_can_move();
        debug_assert!(!position.is_nan());
        self.arrays.set_center_of_mass_position(self.index, position);
    }

    /// Moves a soft body at the end of its update, and its bounding box. The sleep timer goes on.
    pub(crate) fn move_soft_body(self, delta_position: Vec3) {
        debug_assert!(self.is_soft_body());
        let position = self.get_position() + delta_position;
        self.set_position_step(position + self.get_rotation() * self.get_shape().get_center_of_mass());
        self.calculate_world_space_bounds_internal();
    }

    /// Rotates by the angle `sign * |step|` around `step`.
    #[inline(always)]
    fn rotation_step(self, step: Vec3, sign: f32) {
        self.assert_can_move();
        debug_assert!(self.is_rigid_body());
        let rotation = contact_solver::rotation_step(self.get_rotation_lanes(), step.into(), sign);
        debug_assert!(!rotation.is_nan());
        self.arrays.set_rotation_lanes(self.index, rotation);
    }

    /// See [`BodyRef::get_allow_sleeping`]. True also resets the sleep timer.
    pub fn set_allow_sleeping(self, allow: bool) {
        self.arrays.set_flag(self.motion_index(), ALLOW_SLEEPING, allow);
        if allow {
            self.reset_sleep_timer();
        }
    }

    /// The timer of [`accumulate_sleep_time`](Self::accumulate_sleep_time) alone, for a soft body. Unlike
    /// [`reset_sleep_timer`](Self::reset_sleep_timer) it keeps the spheres of the sleep test. C++:
    /// `MotionProperties::ResetSleepTestTimer`.
    pub fn reset_sleep_test_timer(self) {
        self.arrays.set_sleep_timer(self.motion_index(), 0.0);
    }

    /// Write access to the state of a soft body, `None` for a rigid body.
    pub fn get_soft_body_mut(self) -> Option<SoftBodyMut<'a>> {
        self.body.soft_body_shape().map(SoftBodyShape::write)
    }

    /// Lets the body stay awake for at least
    /// [`PhysicsSettings::time_before_sleep`](crate::PhysicsSettings::time_before_sleep).
    pub fn reset_sleep_timer(self) {
        self.reset_sleep_test_spheres(&self.get_sleep_test_points());
    }

    /// See [`BodyRef::get_friction`].
    pub fn set_friction(self, friction: f32) {
        self.arrays.set_friction(self.index, friction);
    }

    /// See [`BodyRef::get_restitution`].
    pub fn set_restitution(self, restitution: f32) {
        self.arrays.set_restitution(self.index, restitution);
    }

    /// See [`BodyRef::is_sensor`].
    pub fn set_is_sensor(self, is_sensor: bool) {
        debug_assert!(self.is_rigid_body());
        self.arrays.set_flag(self.index, IS_SENSOR, is_sensor);
    }

    /// See [`BodyRef::get_collide_kinematic_vs_non_dynamic`].
    pub fn set_collide_kinematic_vs_non_dynamic(self, collide: bool) {
        debug_assert!(self.is_rigid_body());
        self.arrays.set_flag(self.index, COLLIDE_KINEMATIC_VS_NON_DYNAMIC, collide);
    }

    /// See [`BodyRef::get_use_manifold_reduction`].
    pub fn set_use_manifold_reduction(self, use_reduction: bool) {
        debug_assert!(self.is_rigid_body());
        self.arrays.set_flag(self.index, USE_MANIFOLD_REDUCTION, use_reduction);
    }

    /// See [`BodyRef::get_apply_gyroscopic_force`].
    pub fn set_apply_gyroscopic_force(self, apply: bool) {
        debug_assert!(self.is_rigid_body());
        self.arrays.set_flag(self.index, APPLY_GYROSCOPIC_FORCE, apply);
    }

    /// See [`BodyRef::get_enhanced_internal_edge_removal`].
    pub fn set_enhanced_internal_edge_removal(self, apply: bool) {
        debug_assert!(self.is_rigid_body());
        self.arrays.set_flag(self.index, ENHANCED_INTERNAL_EDGE_REMOVAL, apply);
    }

    /// See [`BodyRef::get_linear_velocity`].
    pub fn set_linear_velocity(self, velocity: Vec3) {
        debug_assert!(!self.is_static() && velocity.length() <= self.get_max_linear_velocity());
        self.arrays.set_linear_velocity(self.index, self.lock_translation(velocity));
    }

    /// Sets the velocity, but at most the maximum.
    pub fn set_linear_velocity_clamped(self, velocity: Vec3) {
        debug_assert!(!self.is_static());
        let velocity = clamped(self.lock_translation(velocity), self.get_max_linear_velocity());
        self.arrays.set_linear_velocity(self.index, velocity);
    }

    /// See [`BodyRef::get_angular_velocity`].
    pub fn set_angular_velocity(self, velocity: Vec3) {
        debug_assert!(!self.is_static() && velocity.length() <= self.get_max_angular_velocity());
        self.arrays.set_angular_velocity(self.index, self.lock_angular(velocity));
    }

    /// Sets the angular velocity, but at most the maximum.
    pub fn set_angular_velocity_clamped(self, velocity: Vec3) {
        debug_assert!(!self.is_static());
        let velocity = clamped(self.lock_angular(velocity), self.get_max_angular_velocity());
        self.arrays.set_angular_velocity(self.index, velocity);
    }

    /// Adds a force at the center of mass for the next step (unit: N).
    pub fn add_force(self, force: Vec3) {
        self.arrays.set_force(self.index, self.get_accumulated_force() + force);
    }

    /// Adds a force at a point in world space. C++ calls it `AddForce`.
    pub fn add_force_at(self, force: Vec3, position: RVec3) {
        self.add_force(force);
        self.add_torque(self.relative_to_com(position).cross(force));
    }

    /// Adds a torque for the next step (unit: N m).
    pub fn add_torque(self, torque: Vec3) {
        self.arrays.set_torque(self.index, self.get_accumulated_torque() + torque);
    }

    /// Adds an impulse at the center of mass (unit: kg m/s).
    pub fn add_impulse(self, impulse: Vec3) {
        self.set_linear_velocity_clamped(self.get_linear_velocity() + impulse * self.get_inverse_mass());
    }

    /// Adds an impulse at a point in world space. C++ calls it `AddImpulse`.
    pub fn add_impulse_at(self, impulse: Vec3, position: RVec3) {
        self.add_impulse(impulse);
        self.add_angular_impulse(self.relative_to_com(position).cross(impulse));
    }

    /// Adds an angular impulse (unit: N m s).
    pub fn add_angular_impulse(self, angular_impulse: Vec3) {
        let change = self.multiply_world_space_inverse_inertia_by_vector(self.get_rotation(), angular_impulse);
        self.set_angular_velocity_clamped(self.get_angular_velocity() + change);
    }

    /// Removes the force of the next step.
    pub fn reset_force(self) {
        debug_assert!(self.is_dynamic());
        self.arrays.set_force(self.index, Vec3::zero());
    }

    /// Removes the torque of the next step.
    pub fn reset_torque(self) {
        debug_assert!(self.is_dynamic());
        self.arrays.set_torque(self.index, Vec3::zero());
    }

    /// Removes velocity, force and torque.
    pub fn reset_motion(self) {
        debug_assert!(!self.is_static());
        self.arrays.set_linear_velocity(self.index, Vec3::zero());
        self.arrays.set_angular_velocity(self.index, Vec3::zero());
        self.arrays.set_force(self.index, Vec3::zero());
        self.arrays.set_torque(self.index, Vec3::zero());
    }

    /// Sets the velocity that moves the body to the target in `delta_time`.
    pub fn move_kinematic(self, target_position: RVec3, target_rotation: Quat, delta_time: f32) {
        debug_assert!(self.is_rigid_body() && !self.is_static());
        let new_com = target_position + target_rotation * self.cold.shape.get_center_of_mass();
        let delta_position = Vec3::from(new_com - self.get_center_of_mass_position());
        let delta_rotation = target_rotation * self.get_rotation().conjugated();
        self.arrays.set_linear_velocity(self.index, self.lock_translation(delta_position / delta_time));
        let angular_velocity = delta_rotation.get_angular_velocity(delta_time);
        self.arrays.set_angular_velocity(self.index, self.lock_angular(angular_velocity));
    }

    /// Lets the body float. Returns false when it is not in the fluid. A buoyancy of 1 floats in the fluid, and more floats
    /// higher.
    pub fn apply_buoyancy_impulse(
        self,
        surface_position: RVec3,
        surface_normal: Vec3,
        buoyancy: f32,
        linear_drag: f32,
        angular_drag: f32,
        fluid_velocity: Vec3,
        gravity: Vec3,
        delta_time: f32,
    ) -> bool {
        let volume = self.get_submerged_volume(surface_position, surface_normal);
        self.apply_buoyancy_impulse_volume(
            &volume,
            buoyancy,
            linear_drag,
            angular_drag,
            fluid_velocity,
            gravity,
            delta_time,
        )
    }

    /// As [`apply_buoyancy_impulse`](Self::apply_buoyancy_impulse), with a known volume. The center of buoyancy is relative
    /// to the center of mass, in world space.
    pub fn apply_buoyancy_impulse_volume(
        self,
        volume: &SubmergedVolume,
        buoyancy: f32,
        linear_drag: f32,
        angular_drag: f32,
        fluid_velocity: Vec3,
        gravity: Vec3,
        delta_time: f32,
    ) -> bool {
        debug_assert!(self.is_rigid_body());
        let &SubmergedVolume { total_volume, submerged_volume, center_of_buoyancy } = volume;
        // C++ returns false for a NaN
        if submerged_volume.is_nan() || submerged_volume <= 0.0 {
            return false;
        }
        #[cfg(feature = "debug-renderer")]
        crate::draw::submerged_of_body(self.arrays.submerged_renderer(), self.get_center_of_mass_position(), || {
            crate::draw::submerged(|renderer, center_of_mass| {
                let center = center_of_mass + center_of_buoyancy;
                renderer.draw_marker(center, rustyjolt_math::Color::WHITE, 2.0);
                let text = format!("{submerged_volume:.3} / {total_volume:.3}");
                renderer.draw_text_3d(center, &text, rustyjolt_math::Color::WHITE, 0.5);
            });
        });

        // From 'Game Programming Gems 6' 2.5 Exact Buoyancy for Polyhedra. All values are in world space.
        // With a buoyancy of 1 the density of the fluid is that of the body.
        let inverse_mass = self.get_inverse_mass();
        let fluid_density = buoyancy / (total_volume * inverse_mass);

        // Force = density of the fluid * submerged volume * gravity, upwards (eq 2.5.1), and impulse = force * delta time
        let buoyancy_impulse = -fluid_density * submerged_volume * self.get_gravity_factor() * gravity * delta_time;

        let linear_velocity = self.get_linear_velocity();
        let angular_velocity = self.get_angular_velocity();
        let center_velocity = linear_velocity + angular_velocity.cross(center_of_buoyancy);
        let relative_velocity = fluid_velocity - center_velocity;

        // The area of the bounding box in the direction of the relative velocity
        let size = self.cold.shape.get_local_bounds().get_size();
        let relative_velocity_len_sq = relative_velocity.length_sq();
        let area = if relative_velocity_len_sq > 1.0e-12 {
            let local_velocity = self.get_rotation().inverse_rotate(relative_velocity);
            let areas =
                size.swizzle::<SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_X>() * size.swizzle::<SWIZZLE_Z, SWIZZLE_X, SWIZZLE_Y>();
            local_velocity.abs().dot(areas) / relative_velocity_len_sq.sqrt()
        } else {
            0.0
        };

        // Not eq 2.5.14 but a quadratic drag, see https://en.wikipedia.org/wiki/Drag_%28physics%29:
        // force = 0.5 * density of the fluid * relative velocity^2 * linear drag * area
        let mut drag_impulse =
            (0.5 * fluid_density * linear_drag * area * delta_time) * relative_velocity * relative_velocity.length();

        // The drag must not turn the velocity around
        let linear_velocity_len_sq = linear_velocity.length_sq();
        let drag_len_sq = (drag_impulse * inverse_mass).length_sq();
        if drag_len_sq > linear_velocity_len_sq {
            drag_impulse *= (linear_velocity_len_sq / drag_len_sq).sqrt();
        }
        self.add_linear_velocity_step((drag_impulse + buoyancy_impulse) * inverse_mass);

        // Torque = -angular drag * mass * submerged volume / total volume * average width^2 * angular velocity (eq 2.5.15)
        let width = (size.get_x() + size.get_y() + size.get_z()) / 3.0;
        let drag_angular_impulse = (-angular_drag * submerged_volume / total_volume * delta_time * square(width)
            / inverse_mass)
            * angular_velocity;
        let inv_inertia = self.get_inverse_inertia();
        let mut drag_change = inv_inertia * drag_angular_impulse;
        let angular_velocity_len_sq = angular_velocity.length_sq();
        let drag_len_sq = drag_change.length_sq();
        if drag_len_sq > angular_velocity_len_sq {
            drag_change *= (angular_velocity_len_sq / drag_len_sq).sqrt();
        }
        let buoyancy_change = inv_inertia * center_of_buoyancy.cross(buoyancy_impulse + drag_impulse);
        self.add_angular_velocity_step(drag_change + buoyancy_change);
        true
    }

    /// See [`BodyRef::get_user_data`].
    pub fn set_user_data(self, user_data: u64) {
        self.arrays.set_user_data(self.index, user_data);
    }

    /// See [`BodyRef::get_max_linear_velocity`].
    pub fn set_max_linear_velocity(self, velocity: f32) {
        debug_assert!(velocity >= 0.0);
        self.arrays.set_max_linear_velocity(self.motion_index(), velocity);
    }

    /// See [`BodyRef::get_max_angular_velocity`].
    pub fn set_max_angular_velocity(self, velocity: f32) {
        debug_assert!(velocity >= 0.0);
        self.arrays.set_max_angular_velocity(self.motion_index(), velocity);
    }

    /// Lowers the linear velocity to the maximum.
    pub fn clamp_linear_velocity(self) {
        let velocity = self.arrays.get_linear_velocity(self.index);
        self.arrays.set_linear_velocity(self.index, clamped(velocity, self.get_max_linear_velocity()));
    }

    /// Lowers the angular velocity to the maximum.
    pub fn clamp_angular_velocity(self) {
        let velocity = self.arrays.get_angular_velocity(self.index);
        self.arrays.set_angular_velocity(self.index, clamped(velocity, self.get_max_angular_velocity()));
    }

    /// See [`BodyRef::get_linear_damping`].
    pub fn set_linear_damping(self, damping: f32) {
        debug_assert!(damping >= 0.0);
        self.arrays.set_linear_damping(self.motion_index(), damping);
    }

    /// See [`BodyRef::get_angular_damping`].
    pub fn set_angular_damping(self, damping: f32) {
        debug_assert!(damping >= 0.0);
        self.arrays.set_angular_damping(self.motion_index(), damping);
    }

    /// See [`BodyRef::get_gravity_factor`].
    pub fn set_gravity_factor(self, factor: f32) {
        self.arrays.set_gravity_factor(self.motion_index(), factor);
    }

    /// Marks the contacts of the last step as not valid. Returns true the first time.
    pub fn invalidate_contact_cache_internal(self) -> bool {
        !self.arrays.set_flag(self.index, INVALIDATE_CONTACT_CACHE, true)
    }

    /// The opposite of [`invalidate_contact_cache_internal`](Self::invalidate_contact_cache_internal).
    pub fn validate_contact_cache_internal(self) {
        let was_invalid = self.arrays.set_flag(self.index, INVALIDATE_CONTACT_CACHE, false);
        debug_assert!(was_invalid);
    }

    /// For the simulation: moves the body along the axes that are not locked.
    #[inline(always)]
    pub fn add_position_step(self, linear_velocity_times_delta_time: Vec3) {
        self.set_position_step(self.get_center_of_mass_position() + self.lock_step(linear_velocity_times_delta_time));
    }

    /// For the simulation: the opposite of [`add_position_step`](Self::add_position_step).
    #[inline(always)]
    pub fn sub_position_step(self, linear_velocity_times_delta_time: Vec3) {
        self.set_position_step(self.get_center_of_mass_position() - self.lock_step(linear_velocity_times_delta_time));
    }

    /// For the simulation: rotates the body.
    #[inline(always)]
    pub fn add_rotation_step(self, angular_velocity_times_delta_time: Vec3) {
        self.rotation_step(angular_velocity_times_delta_time, 1.0);
    }

    /// For the simulation: the opposite of [`add_rotation_step`](Self::add_rotation_step).
    #[inline(always)]
    pub fn sub_rotation_step(self, angular_velocity_times_delta_time: Vec3) {
        self.rotation_step(angular_velocity_times_delta_time, -1.0);
    }

    /// For the simulation: sets the linear velocity along the axes that are not locked.
    pub fn apply_linear_velocity_step(self, velocity: Vec3) {
        debug_assert!(self.is_dynamic() && !velocity.is_nan());
        self.arrays.set_linear_velocity(self.index, self.lock_translation(velocity));
    }

    /// For the simulation: adds to the linear velocity.
    pub fn add_linear_velocity_step(self, change: Vec3) {
        self.apply_linear_velocity_step(self.arrays.get_linear_velocity(self.index) + change);
    }

    /// For the simulation: subtracts from the linear velocity.
    pub fn sub_linear_velocity_step(self, change: Vec3) {
        self.apply_linear_velocity_step(self.arrays.get_linear_velocity(self.index) - change);
    }

    /// For the simulation: sets the angular velocity.
    pub fn apply_angular_velocity_step(self, velocity: Vec3) {
        debug_assert!(self.is_dynamic() && !velocity.is_nan());
        self.arrays.set_angular_velocity(self.index, velocity);
    }

    /// For the simulation: adds to the angular velocity.
    pub fn add_angular_velocity_step(self, change: Vec3) {
        self.apply_angular_velocity_step(self.arrays.get_angular_velocity(self.index) + change);
    }

    /// For the simulation: subtracts from the angular velocity.
    pub fn sub_angular_velocity_step(self, change: Vec3) {
        self.apply_angular_velocity_step(self.arrays.get_angular_velocity(self.index) - change);
    }

    /// For the simulation: the gyroscopic force of one step.
    pub fn apply_gyroscopic_force_internal(self, body_rotation: Quat, delta_time: f32) {
        debug_assert!(self.is_rigid_body() && self.is_dynamic());
        let inertia = &self.cold.inertia;

        // The inertia in its own space is a diagonal. An axis with an inverse of 0 gets 0.
        let inv_diagonal = inertia.get_inverse_diagonal();
        let is_zero = Vec3::equals(inv_diagonal, Vec3::zero());
        let denominator = Vec3::select(inv_diagonal, Vec3::one(), is_zero);
        let nominator = Vec3::select(Vec3::one(), Vec3::zero(), is_zero);
        let local_inertia = nominator / denominator;

        let inertia_to_world = body_rotation * inertia.get_rotation();
        let local_velocity = inertia_to_world.inverse_rotate(self.arrays.get_angular_velocity(self.index));
        let local_momentum = local_inertia * local_velocity;

        // The torque is T = -w x I w. The new momentum gets the old length, so that the Euler step adds no energy.
        let new_momentum = local_momentum - delta_time * local_velocity.cross(local_momentum);
        let len_sq = new_momentum.length_sq();
        let new_momentum =
            if len_sq > 0.0 { new_momentum * (local_momentum.length_sq() / len_sq).sqrt() } else { Vec3::zero() };
        self.arrays.set_angular_velocity(self.index, inertia_to_world * (inv_diagonal * new_momentum));
    }

    /// For the simulation: force, torque, gravity and damping of one step.
    #[inline(always)]
    pub fn apply_force_torque_and_drag_internal(self, body_rotation: Quat, gravity: Vec3, delta_time: f32) {
        debug_assert!(self.is_rigid_body() && self.is_dynamic());
        let (arrays, index) = (self.arrays, self.index);
        let acceleration = self.get_gravity_factor() * gravity + self.cold.inv_mass * arrays.get_force(index);
        let mut linear = self.lock_translation(arrays.get_linear_velocity(index) + delta_time * acceleration);
        let acceleration = self.multiply_world_space_inverse_inertia_by_vector(body_rotation, arrays.get_torque(index));
        let mut angular = arrays.get_angular_velocity(index) + delta_time * acceleration;

        // The solution of dv/dt = -c * v is v(t) = v(0) * e^(-c * t), and e^(-c * dt) = 1 - c * dt + ...
        // This is good enough because dt and c are small
        linear *= std_max(0.0, 1.0 - self.get_linear_damping() * delta_time);
        angular *= std_max(0.0, 1.0 - self.get_angular_damping() * delta_time);

        arrays.set_linear_velocity(index, clamped(linear, self.get_max_linear_velocity()));
        arrays.set_angular_velocity(index, clamped(angular, self.get_max_angular_velocity()));
    }

    /// See [`BodyRef::get_island_index_internal`].
    pub fn set_island_index_internal(self, index: u32) {
        self.arrays.set_island_index(self.motion_index(), index);
    }

    /// For the simulation: updates the bounding box after a change of the position.
    #[inline(always)]
    pub fn calculate_world_space_bounds_internal(self) {
        self.assert_can_move();
        self.arrays.set_bounds(self.index, &self.calculate_bounds());
    }

    /// For the simulation: starts to measure the movement at these points again, which are relative to the sleep offset.
    pub fn reset_sleep_test_spheres(self, points: &[RVec3; 3]) {
        let index = self.motion_index();
        #[cfg(not(feature = "double-precision"))]
        let offset = RVec3::zero();
        #[cfg(feature = "double-precision")]
        let offset = points[0];
        #[cfg(feature = "double-precision")]
        self.arrays.set_sleep_offset(index, offset);
        for (i, &point) in points.iter().enumerate() {
            // `point - offset` is NaN when the first point is infinite
            let is_offset = cfg!(feature = "double-precision") && i == 0;
            let center = if is_offset { Vec3::zero() } else { Vec3::from(point - offset) };
            self.arrays.set_sleep_sphere(index, i, &Sphere::new(center, 0.0));
        }
        self.arrays.set_sleep_timer(index, 0.0);
    }

    /// For the simulation: adds to the sleep timer and compares it.
    pub fn accumulate_sleep_time(self, delta_time: f32, time_before_sleep: f32) -> ECanSleep {
        let index = self.motion_index();
        let time = self.arrays.get_sleep_timer(index) + delta_time;
        self.arrays.set_sleep_timer(index, time);
        if time >= time_before_sleep { ECanSleep::CanSleep } else { ECanSleep::CannotSleep }
    }

    /// For the simulation: measures if the body moves less than `max_movement`.
    pub fn update_sleep_state_internal(self, delta_time: f32, max_movement: f32, time_before_sleep: f32) -> ECanSleep {
        // A sensor that sleeps would not find other sleeping bodies
        if !self.get_allow_sleeping() || self.is_sensor() {
            return ECanSleep::CannotSleep;
        }

        #[cfg(not(feature = "double-precision"))]
        let offset = RVec3::zero();
        #[cfg(feature = "double-precision")]
        let offset = self.arrays.get_sleep_offset(self.index);
        let points = self.get_sleep_test_points();
        for (i, &point) in points.iter().enumerate() {
            let mut sphere = self.arrays.get_sleep_sphere(self.index, i);
            sphere.encapsulate_point(Vec3::from(point - offset));
            if sphere.get_radius() > max_movement {
                self.reset_sleep_test_spheres(&points);
                return ECanSleep::CannotSleep;
            }
            self.arrays.set_sleep_sphere(self.index, i, &sphere);
        }
        self.accumulate_sleep_time(delta_time, time_before_sleep)
    }
}

impl<'a> BodyMut<'a> {
    pub(crate) fn new(index: u32, arrays: &'a BodyArrays, cold: &'a mut ColdBody) -> Self {
        Self { index, arrays, cold }
    }

    /// For the functions that read.
    pub fn as_ref(&self) -> BodyRef<'_> {
        BodyRef { index: self.index, arrays: self.arrays, cold: self.cold }
    }

    /// For the functions that change velocities, forces and flags.
    pub fn as_step(&self) -> BodyStep<'_> {
        BodyStep::new(self.as_ref())
    }

    /// See [`BodyRef::get_motion_type`]. The body must have [`BodyRef::can_be_kinematic_or_dynamic`], and an active body
    /// cannot become static.
    pub fn set_motion_type(&mut self, motion_type: EMotionType) {
        self.as_step().set_motion_type_internal(motion_type);
    }

    /// See [`BodyRef::get_collision_group`].
    pub fn set_collision_group(&mut self, group: CollisionGroup) {
        self.arrays.set_flag(self.index, HAS_GROUP_FILTER, group.group_filter.is_some());
        self.cold.collision_group.set(group);
    }

    /// Changes everything. The body must not be in the broad phase. After an error the body did not change.
    pub fn apply_body_creation_settings(
        &mut self,
        settings: &BodyCreationSettings,
        layer_interface: &dyn BroadPhaseLayerInterface,
    ) -> std::result::Result<(), CreateBodyError> {
        let body = self.as_ref();
        debug_assert!(body.is_rigid_body() && !body.is_in_broad_phase());
        let has_motion = settings.has_mass_properties();
        if has_motion && !body.can_be_kinematic_or_dynamic() {
            return Err(CreateBodyError::Mass("The body was created without mass".into()));
        }
        if !settings.is_finite() || !settings.rotation.is_normalized(1.0e-5) {
            return Err(CreateBodyError::NotFinite);
        }
        let shape = settings.get_shape().map_err(CreateBodyError::Shape)?;
        if has_motion {
            let mass_properties = settings.get_mass_properties().map_err(CreateBodyError::Shape)?;
            self.set_mass_properties(settings.allowed_dofs, &mass_properties)?;
        }

        // From here there are no errors
        self.cold.shape = shape;
        self.set_collision_group(settings.collision_group.clone());
        self.set_object_layer_internal(settings.object_layer, layer_interface);
        let (arrays, index) = (self.arrays, self.index);
        arrays.set_user_data(index, settings.user_data);
        arrays.set_friction(index, settings.friction);
        arrays.set_restitution(index, settings.restitution);
        arrays.set_motion_type(index, settings.motion_type);
        arrays.set_flag(index, IS_SENSOR, settings.is_sensor);
        arrays.set_flag(index, COLLIDE_KINEMATIC_VS_NON_DYNAMIC, settings.collide_kinematic_vs_non_dynamic);
        arrays.set_flag(index, USE_MANIFOLD_REDUCTION, settings.use_manifold_reduction);
        arrays.set_flag(index, APPLY_GYROSCOPIC_FORCE, settings.apply_gyroscopic_force);
        arrays.set_flag(index, ENHANCED_INTERNAL_EDGE_REMOVAL, settings.enhanced_internal_edge_removal);
        if has_motion {
            let body = self.as_step();
            body.set_linear_damping(settings.linear_damping);
            body.set_angular_damping(settings.angular_damping);
            body.set_max_linear_velocity(settings.max_linear_velocity);
            body.set_max_angular_velocity(settings.max_angular_velocity);
            // `set_linear_velocity` is not for a body that is static now. A clamped velocity can be above its maximum by one
            // bit, so nothing asserts the maximum
            arrays.set_linear_velocity(index, body.lock_translation(settings.linear_velocity));
            arrays.set_angular_velocity(index, body.lock_angular(settings.angular_velocity));
            arrays.set_gravity_factor(index, settings.gravity_factor);
            arrays.set_motion_quality(index, settings.motion_quality);
            arrays.set_flag(index, ALLOW_SLEEPING, settings.allow_sleeping);
            self.cold.num_velocity_steps_override = settings.num_velocity_steps_override & 0xff;
            self.cold.num_position_steps_override = settings.num_position_steps_override & 0xff;
        }
        self.set_position_and_rotation_internal(settings.position, settings.rotation, true);
        Ok(())
    }

    /// Write access to the state of a soft body, `None` for a rigid body.
    pub fn get_soft_body_mut(&mut self) -> Option<SoftBodyMut<'_>> {
        self.as_ref().soft_body_shape().map(SoftBodyShape::write)
    }

    /// Puts the settings into a soft body that is not in the world. As C++, the local bounds keep the old ones. After an
    /// error nothing has changed.
    pub fn apply_soft_body_creation_settings(
        &mut self,
        settings: &SoftBodyCreationSettings,
        layer_interface: &dyn BroadPhaseLayerInterface,
    ) -> std::result::Result<(), CreateBodyError> {
        let body = self.as_ref();
        debug_assert!(body.is_soft_body() && !body.is_in_broad_phase());
        let error = |text: &'static str| CreateBodyError::SoftBody(SoftBodyError(text.into()));
        let numbers = [
            settings.restitution,
            settings.friction,
            settings.linear_damping,
            settings.pressure,
            settings.gravity_factor,
            settings.vertex_radius,
        ];
        if !(0..3).all(|i| settings.position[i].is_finite())
            || !settings.rotation.is_normalized(1.0e-5)
            || !numbers.into_iter().all(f32::is_finite)
            // Infinite is no maximum
            || settings.max_linear_velocity.is_nan()
        {
            return Err(CreateBodyError::NotFinite);
        }
        if settings.num_iterations == 0 {
            return Err(error("The number of iterations is 0"));
        }
        if settings.vertex_radius < 0.0 || settings.linear_damping < 0.0 || settings.max_linear_velocity < 0.0 {
            return Err(error("A radius, damping or maximum velocity is negative"));
        }
        let shared = settings.settings.clone().ok_or_else(|| error("No shared settings"))?;
        shared.validate().map_err(CreateBodyError::SoftBody)?;
        let shape = self.cold.shape.as_soft_body().expect("a soft body has its shape").clone();
        let mut motion = (*shape.snapshot()).clone();
        motion.initialize(settings, shared);

        // From here there are no errors
        shape.set_state(motion);
        self.cold.allowed_dofs = EAllowedDOFs::ALL;
        self.calculate_soft_body_mass_and_inertia();
        self.set_collision_group(settings.collision_group.clone());
        self.set_object_layer_internal(settings.object_layer, layer_interface);
        let (arrays, index) = (self.arrays, self.index);
        arrays.set_user_data(index, settings.user_data);
        arrays.set_friction(index, settings.friction);
        arrays.set_restitution(index, settings.restitution);
        arrays.set_motion_type(index, EMotionType::Dynamic);
        arrays.set_linear_damping(index, settings.linear_damping);
        arrays.set_angular_damping(index, 0.0);
        arrays.set_max_linear_velocity(index, settings.max_linear_velocity);
        arrays.set_max_angular_velocity(index, f32::MAX);
        arrays.set_linear_velocity(index, Vec3::zero());
        arrays.set_angular_velocity(index, Vec3::zero());
        arrays.set_gravity_factor(index, settings.gravity_factor);
        arrays.set_motion_quality(index, EMotionQuality::Discrete);
        arrays.set_flag(index, ALLOW_SLEEPING, settings.allow_sleeping);
        let rotation = if settings.make_rotation_identity { Quat::identity() } else { settings.rotation };
        self.set_position_and_rotation_internal(settings.position, rotation, true);
        Ok(())
    }

    /// Calculates the mass and inertia of a soft body again, after the inverse masses of its vertices changed. As C++
    /// (`SoftBodyMotionProperties::CalculateMassAndInertia`), vertices on a line give an infinite inverse inertia.
    pub fn calculate_soft_body_mass_and_inertia(&mut self) {
        let Some(motion) = self.as_ref().get_soft_body() else { return };
        let (inv_mass, inertia) = match motion.calculate_mass_properties() {
            Some(mp) => {
                let inv_mass = 1.0 / mp.mass;
                (inv_mass, invert_inertia(EAllowedDOFs::ALL, inv_mass, &mp))
            }
            // A kinematic vertex
            None => (0.0, Inertia::new(Vec3::zero(), Quat::identity())),
        };
        (self.cold.inv_mass, self.cold.inertia) = (inv_mass, inertia);
    }

    /// Sets the mass and the axes in which the body can move.
    pub fn set_mass_properties(
        &mut self,
        allowed_dofs: EAllowedDOFs,
        mass_properties: &MassProperties,
    ) -> std::result::Result<(), CreateBodyError> {
        let (inv_mass, inertia) = invert_mass(allowed_dofs, mass_properties)?;
        (self.cold.allowed_dofs, self.cold.inv_mass, self.cold.inertia) = (allowed_dofs, inv_mass, inertia);
        Ok(())
    }

    /// See [`BodyRef::get_inverse_mass`]. The inertia does not change.
    pub fn set_inverse_mass(&mut self, inverse_mass: f32) {
        self.cold.inv_mass = inverse_mass;
    }

    /// See [`BodyRef::get_inverse_inertia_diagonal`].
    pub fn set_inverse_inertia(&mut self, diagonal: Vec3, rotation: Quat) {
        self.cold.inertia = Inertia::new(diagonal, rotation);
    }

    /// Changes the mass, and the inertia with the same factor.
    pub fn scale_to_mass(&mut self, mass: f32) {
        debug_assert!(self.cold.inv_mass > 0.0 && mass > 0.0);
        let inv_mass = 1.0 / mass;
        let inertia = &self.cold.inertia;
        let diagonal = inertia.get_inverse_diagonal() * (inv_mass / self.cold.inv_mass);
        self.cold.inertia = Inertia::new(diagonal, inertia.get_rotation());
        self.cold.inv_mass = inv_mass;
    }

    /// See [`BodyRef::get_num_velocity_steps_override`]. At most 255.
    pub fn set_num_velocity_steps_override(&mut self, n: u32) {
        debug_assert!(n < 256);
        self.cold.num_velocity_steps_override = n & 0xff;
    }

    /// See [`BodyRef::get_num_position_steps_override`]. At most 255.
    pub fn set_num_position_steps_override(&mut self, n: u32) {
        debug_assert!(n < 256);
        self.cold.num_position_steps_override = n & 0xff;
    }

    /// Moves the body and updates its bounding box, but not the broad phase. Use
    /// [`BodyInterface::set_position_and_rotation`](crate::BodyInterface::set_position_and_rotation).
    pub fn set_position_and_rotation_internal(&mut self, position: RVec3, rotation: Quat, reset_sleep_timer: bool) {
        let center_of_mass = position + rotation * self.cold.shape.get_center_of_mass();
        self.arrays.set_center_of_mass_position(self.index, center_of_mass);
        self.arrays.set_rotation(self.index, rotation);
        let body = self.as_step();
        body.calculate_world_space_bounds_internal();
        if reset_sleep_timer && body.can_be_kinematic_or_dynamic() {
            body.reset_sleep_timer();
        }
    }

    /// Keeps the position after a change of the shape. Use
    /// [`BodyInterface::notify_shape_changed`](crate::BodyInterface::notify_shape_changed). When the shape has no mass, the
    /// body keeps the old mass and the result is `Err`.
    pub fn update_center_of_mass_internal(
        &mut self,
        previous_center_of_mass: Vec3,
        update_mass_properties: bool,
    ) -> std::result::Result<(), CreateBodyError> {
        // The position of the origin of the shape stays the same
        let body = self.as_ref();
        let shift = body.get_rotation() * (self.cold.shape.get_center_of_mass() - previous_center_of_mass);
        self.arrays.set_center_of_mass_position(self.index, body.get_center_of_mass_position() + shift);
        if update_mass_properties && body.can_be_kinematic_or_dynamic() {
            self.set_mass_properties(self.cold.allowed_dofs, &self.cold.shape.get_mass_properties())?;
        }
        Ok(())
    }

    /// Changes the shape, but not the broad phase. Use [`BodyInterface::set_shape`](crate::BodyInterface::set_shape).
    /// After an error, because the shape has no mass, the body did not change. A soft body keeps its shape.
    pub fn set_shape_internal(
        &mut self,
        shape: Shape,
        update_mass_properties: bool,
    ) -> std::result::Result<(), CreateBodyError> {
        // The shape of a soft body has its state. C++ only asserts this.
        if self.as_ref().is_soft_body() {
            return Ok(());
        }
        if update_mass_properties && self.as_ref().can_be_kinematic_or_dynamic() {
            self.set_mass_properties(self.cold.allowed_dofs, &shape.get_mass_properties())?;
        }
        let previous_center_of_mass = self.cold.shape.get_center_of_mass();
        self.cold.shape = shape;
        self.update_center_of_mass_internal(previous_center_of_mass, false)?;
        self.as_step().calculate_world_space_bounds_internal();
        Ok(())
    }

    /// Changes the layer, but not the broad phase. Use
    /// [`BodyInterface::set_object_layer`](crate::BodyInterface::set_object_layer).
    pub fn set_object_layer_internal(&mut self, layer: ObjectLayer, layer_interface: &dyn BroadPhaseLayerInterface) {
        self.as_step().set_object_layer_internal(layer, layer_interface);
    }

    /// Restores what [`BodyRef::save_state`] saved. After an error the body did not change.
    ///
    /// The position and rotation must be those of a body. For a soft body also the positions and velocities of the
    /// vertices and the bounds must be finite: so the state of a soft body that exploded, which C++ can save and
    /// restore, is an error.
    pub fn restore_state(&mut self, stream: &mut StateRecorder) -> Result<()> {
        let (arrays, index, body) = (self.arrays, self.index, self.as_ref());
        let recorder = stream;
        let stream = &mut StreamIn::without_factory(recorder);
        let (mut position, mut rotation) = (body.get_center_of_mass_position(), body.get_rotation());
        position.restore_binary_state(stream)?;
        rotation.restore_binary_state(stream)?;
        if !(0..3).all(|i| position[i].is_finite()) || !rotation.is_normalized(1.0e-5) {
            return Err(invalid("Not a position and rotation of a body"));
        }
        #[cfg(feature = "double-precision")]
        let mut sleep_offset = arrays.get_sleep_offset(index);
        let rigid = if body.can_be_kinematic_or_dynamic() {
            let mut vectors = [
                arrays.get_linear_velocity(index),
                arrays.get_angular_velocity(index),
                arrays.get_force(index),
                arrays.get_torque(index),
            ];
            vectors.restore_binary_state(stream)?;
            #[cfg(feature = "double-precision")]
            sleep_offset.restore_binary_state(stream)?;
            let mut spheres = [0, 1, 2].map(|i| {
                let sphere = arrays.get_sleep_sphere(index, i);
                (sphere.get_center(), sphere.get_radius())
            });
            for (center, radius) in &mut spheres {
                center.restore_binary_state(stream)?;
                radius.restore_binary_state(stream)?;
            }
            let (mut sleep_timer, mut allow_sleeping) = (arrays.get_sleep_timer(index), body.get_allow_sleeping());
            sleep_timer.restore_binary_state(stream)?;
            allow_sleeping.restore_binary_state(stream)?;
            Some((vectors, spheres, sleep_timer, allow_sleeping))
        } else {
            None
        };
        // Read all of it before the body changes
        let soft_body = match body.get_soft_body() {
            Some(motion) => {
                let mut motion = (*motion).clone();
                motion.restore_state(recorder)?;
                Some(motion)
            }
            None => None,
        };

        if let Some((vectors, spheres, sleep_timer, allow_sleeping)) = rigid {
            arrays.set_linear_velocity(index, vectors[0]);
            arrays.set_angular_velocity(index, vectors[1]);
            arrays.set_force(index, vectors[2]);
            arrays.set_torque(index, vectors[3]);
            #[cfg(feature = "double-precision")]
            arrays.set_sleep_offset(index, sleep_offset);
            for (i, (center, radius)) in spheres.into_iter().enumerate() {
                arrays.set_sleep_sphere(index, i, &Sphere::new(center, radius));
            }
            arrays.set_sleep_timer(index, sleep_timer);
            arrays.set_flag(index, ALLOW_SLEEPING, allow_sleeping);
        }
        arrays.set_center_of_mass_position(index, position);
        arrays.set_rotation(index, rotation);
        if let Some((shape, motion)) = self.as_ref().soft_body_shape().zip(soft_body) {
            shape.set_state(motion);
        }
        self.as_step().calculate_world_space_bounds_internal();
        Ok(())
    }
}

#[cfg(all(test, not(loom)))]
mod tests {
    use super::*;
    use std::io::Write;

    struct Layers;

    impl BroadPhaseLayerInterface for Layers {
        fn get_num_broad_phase_layers(&self) -> u32 {
            2
        }

        fn get_broad_phase_layer(&self, layer: ObjectLayer) -> BroadPhaseLayer {
            BroadPhaseLayer(layer.0 as u8 & 1)
        }
    }

    fn settings(motion_type: EMotionType) -> BodyCreationSettings {
        let shape = BoxShape::new(Vec3::new(1.0, 2.0, 3.0), 0.05, None).unwrap();
        BodyCreationSettings::new(shape, RVec3::zero(), Quat::identity(), motion_type, ObjectLayer(3))
    }

    fn create(settings: &BodyCreationSettings) -> std::result::Result<Body, CreateBodyError> {
        Body::new(settings, &Layers)
    }

    /// The axes of the inertia must be those of its rotation.
    fn check_axes(body: &Body) {
        let inertia = body.as_ref().get_inertia();
        let matrix = Mat44::rotation(inertia.get_rotation());
        assert_eq!(*inertia.get_axes(), [0, 1, 2].map(|i| matrix.get_column4(i)));
    }

    /// Also when a body has flown to infinity, C++ keeps the first sphere finite in double precision.
    #[test]
    fn first_sleep_sphere_is_the_origin_of_the_others() {
        let mut body = create(&settings(EMotionType::Dynamic)).unwrap();
        let points = [Real::INFINITY, 1.0, 2.0].map(RVec3::replicate);
        body.as_mut().as_step().reset_sleep_test_spheres(&points);
        let first = if cfg!(feature = "double-precision") { 0.0 } else { f32::INFINITY };
        assert_eq!(body.as_ref().arrays.get_sleep_sphere(0, 0).get_center(), Vec3::replicate(first));
    }

    /// The broad phase only looks at the flag.
    #[test]
    fn flag_follows_the_group_filter() {
        let has_filter = |body: &Body| body.as_ref().arrays.get_flag(0, HAS_GROUP_FILTER);
        let filter: std::sync::Arc<dyn GroupFilter> = std::sync::Arc::new(GroupFilterTable::new(2));
        let group = CollisionGroup { group_filter: Some(filter), ..CollisionGroup::INVALID };
        let without = settings(EMotionType::Dynamic);
        let mut with = without.clone();
        with.collision_group = group.clone();

        let mut body = create(&with).unwrap();
        assert!(has_filter(&body));
        body.as_mut().set_collision_group(CollisionGroup::INVALID);
        assert!(!has_filter(&body));
        body.as_mut().set_collision_group(group);
        assert!(has_filter(&body));
        body.as_mut().apply_body_creation_settings(&without, &Layers).unwrap();
        assert!(!has_filter(&body));
        body.as_mut().apply_body_creation_settings(&with, &Layers).unwrap();
        assert!(has_filter(&body));
        assert!(!has_filter(&create(&without).unwrap()));
    }

    #[test]
    fn axes_follow_the_inertia() {
        let mut body = create(&settings(EMotionType::Dynamic)).unwrap();
        check_axes(&body);
        let rotation = Quat::rotation(Vec3::axis_y(), 0.3);
        body.as_mut().set_inverse_inertia(Vec3::new(1.0, 2.0, 3.0), rotation);
        assert_eq!(body.as_ref().get_inertia_rotation(), rotation);
        check_axes(&body);
        body.as_mut().scale_to_mass(10.0);
        assert_eq!(body.as_ref().get_inertia_rotation(), rotation);
        check_axes(&body);
        body.as_mut().set_shape_internal(SphereShape::new(1.0, None).unwrap().into(), true).unwrap();
        assert_ne!(body.as_ref().get_inertia_rotation(), rotation);
        check_axes(&body);
        let mut mass_properties = body.as_ref().get_shape().get_mass_properties();
        mass_properties.inertia = Mat44::scale(Vec3::new(1.0, 2.0, 3.0));
        mass_properties.rotate(Mat44::rotation(rotation));
        body.as_mut().set_mass_properties(EAllowedDOFs::ALL, &mass_properties).unwrap();
        check_axes(&body);
    }

    /// The inertia of a very light body is small, but it is not zero.
    #[test]
    fn inertia_of_a_light_body() {
        let mut body = create(&settings(EMotionType::Dynamic)).unwrap();
        let mass_properties = MassProperties { mass: 1.0e-6, inertia: Mat44::scale(Vec3::replicate(1.0e-7)) };
        body.as_mut().set_mass_properties(EAllowedDOFs::ALL, &mass_properties).unwrap();
        assert_eq!(body.as_ref().get_inverse_inertia_diagonal(), Vec3::replicate(1.0e-7).reciprocal());
    }

    /// Settings that are wrong give an error and do not change a body.
    #[test]
    fn wrong_settings() {
        type Change = fn(&mut BodyCreationSettings);
        let not_finite: [Change; 12] = [
            |s| s.position = RVec3::new(0.0, Real::NAN, 0.0),
            |s| s.rotation = Quat::new(0.0, 0.0, f32::NAN, 1.0),
            |s| s.rotation = Quat::zero(),
            |s| s.linear_velocity = Vec3::new(0.0, 0.0, f32::INFINITY),
            |s| s.angular_velocity = Vec3::nan(),
            |s| s.friction = f32::NAN,
            |s| s.restitution = f32::NAN,
            |s| s.linear_damping = f32::NAN,
            |s| s.angular_damping = f32::NAN,
            |s| s.max_linear_velocity = f32::NAN,
            |s| s.max_angular_velocity = f32::NAN,
            |s| s.gravity_factor = f32::NEG_INFINITY,
        ];
        let wrong_mass: [Change; 11] = [
            |s| {
                // The inverse mass is infinite
                s.override_mass_properties = EOverrideMassProperties::MassAndInertiaProvided;
                s.mass_properties_override = MassProperties { mass: 1.0e-39, inertia: Mat44::identity() };
            },
            |s| {
                // This mass is only for a body that can rotate
                s.allowed_dofs = EAllowedDOFs::NONE;
                s.override_mass_properties = EOverrideMassProperties::MassAndInertiaProvided;
                s.mass_properties_override = MassProperties { mass: f32::MAX, inertia: Mat44::identity() };
            },
            |s| s.inertia_multiplier = f32::NAN,
            |s| s.override_mass_properties = EOverrideMassProperties::CalculateInertia, // The mass is 0
            |s| s.override_mass_properties = EOverrideMassProperties::MassAndInertiaProvided,
            |s| {
                s.override_mass_properties = EOverrideMassProperties::CalculateInertia;
                s.mass_properties_override.mass = f32::NAN;
            },
            |s| {
                s.override_mass_properties = EOverrideMassProperties::CalculateInertia;
                s.mass_properties_override.mass = f32::INFINITY;
            },
            |s| {
                s.override_mass_properties = EOverrideMassProperties::MassAndInertiaProvided;
                s.mass_properties_override = MassProperties { mass: -1.0, inertia: Mat44::identity() };
            },
            |s| {
                s.override_mass_properties = EOverrideMassProperties::MassAndInertiaProvided;
                s.mass_properties_override = MassProperties { mass: 1.0, inertia: Mat44::nan() };
            },
            |s| {
                s.override_mass_properties = EOverrideMassProperties::MassAndInertiaProvided;
                let inertia = Mat44::scale(Vec3::new(1.0, 1.0, 0.0));
                s.mass_properties_override = MassProperties { mass: 1.0, inertia };
            },
            |s| s.allowed_dofs = EAllowedDOFs::NONE,
        ];
        let mut body = create(&settings(EMotionType::Dynamic)).unwrap();
        body.as_mut().as_step().set_linear_velocity(Vec3::one());
        let before = body.as_ref().get_body_creation_settings();
        let changes =
            not_finite.map(|change| (change, false)).into_iter().chain(wrong_mass.map(|change| (change, true)));
        for (i, (change, is_mass)) in changes.enumerate() {
            let mut settings = settings(EMotionType::Dynamic);
            settings.user_data = 5;
            change(&mut settings);
            let error = create(&settings).err();
            assert!(
                if is_mass {
                    matches!(error, Some(CreateBodyError::Mass(_)))
                } else {
                    error == Some(CreateBodyError::NotFinite)
                },
                "{i}: {error:?}"
            );
            assert_eq!(body.as_mut().apply_body_creation_settings(&settings, &Layers).err(), error);
            assert!(body.as_ref().get_body_creation_settings() == before, "{i}");
        }

        let no_shape = BodyCreationSettings::default();
        assert!(matches!(create(&no_shape), Err(CreateBodyError::Shape(_))));

        // A static body needs no mass, and cannot get one later
        let mut settings = settings(EMotionType::Static);
        settings.override_mass_properties = EOverrideMassProperties::MassAndInertiaProvided;
        let mut body = create(&settings).unwrap();
        settings = self::settings(EMotionType::Kinematic);
        let error = body.as_mut().apply_body_creation_settings(&settings, &Layers);
        assert!(matches!(error, Err(CreateBodyError::Mass(_))));
    }

    /// C++ accepts a body without a maximum velocity.
    #[test]
    fn infinite_maximum_velocity() {
        let mut settings = settings(EMotionType::Dynamic);
        settings.max_linear_velocity = f32::INFINITY;
        settings.max_angular_velocity = f32::INFINITY;
        let mut body = create(&settings).unwrap();
        body.as_mut().as_step().add_impulse(Vec3::replicate(1.0e9));
        assert!(body.as_ref().get_linear_velocity().length() > 1.0e4);
        assert!(create(&body.as_ref().get_body_creation_settings()).is_ok());
    }

    /// A shape without mass is refused, or the old mass stays.
    #[test]
    fn shape_without_mass() {
        let mut shape = SphereShape::new(5.0, None).unwrap();
        shape.base.density = 0.0;
        let shape = Shape::from(shape);
        let mut body = create(&settings(EMotionType::Dynamic)).unwrap();
        let (before, state) = (body.as_ref().get_body_creation_settings(), state_of(&body));
        let result = body.as_mut().set_shape_internal(shape.clone(), true);
        assert!(matches!(result, Err(CreateBodyError::Mass(_))));
        assert!(body.as_ref().get_body_creation_settings() == before && state_of(&body) == state);

        body.as_mut().set_shape_internal(shape, false).unwrap();
        let result = body.as_mut().update_center_of_mass_internal(Vec3::one(), true);
        assert!(matches!(result, Err(CreateBodyError::Mass(_))));
        assert_eq!(body.as_ref().get_center_of_mass_position(), -RVec3::one());
        assert!(body.as_ref().get_body_creation_settings().mass_properties_override == before.mass_properties_override);
    }

    #[cfg(debug_assertions)]
    #[test]
    #[cfg_attr(panic = "abort", ignore = "catches a panic")]
    fn a_listener_cannot_move_a_body() {
        let body = create(&settings(EMotionType::Dynamic)).unwrap();
        let step = BodyStep::for_listener(body.as_ref());
        step.set_linear_velocity(Vec3::one());
        let panics = |f: fn(BodyStep)| std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| f(step))).is_err();
        assert!(panics(|step| step.add_position_step(Vec3::one())));
        assert!(panics(|step| step.sub_rotation_step(Vec3::one())));
        assert!(panics(|step| step.calculate_world_space_bounds_internal()));
    }

    #[test]
    fn into_and_from_parts() {
        let mut settings = settings(EMotionType::Dynamic);
        settings.position = RVec3::new(1.0, 2.0, 3.0);
        settings.linear_velocity = Vec3::new(4.0, 5.0, 6.0);
        settings.user_data = 7;
        let (arrays, mut cold) = create(&settings).unwrap().into_parts();
        let all = BodyArrays::new(3);
        all.copy(2, &arrays, 0);
        cold.id = BodyID::new(2);
        let body = BodyRef::new(2, &all, &cold);
        assert_eq!((body.get_id(), body.get_index()), (BodyID::new(2), 2));
        let before = body.get_body_creation_settings();
        let body = Body::from_parts(&all, 2, cold);
        assert!(body.as_ref().get_id().is_invalid());
        assert!(body.as_ref().get_body_creation_settings() == before);
        assert_eq!(before.user_data, 7);
        assert_eq!(before.linear_velocity, settings.linear_velocity);
    }

    fn state_of(body: &Body) -> (Vec<u8>, AABox) {
        let mut state = StateRecorder::default();
        body.as_ref().save_state(&mut state).unwrap();
        (state.get_data().to_vec(), body.as_ref().get_world_space_bounds())
    }

    /// A state of a file that is cut, or with a rotation that is not one, gives an error.
    #[test]
    fn restore_wrong_state() {
        let mut body = create(&settings(EMotionType::Dynamic)).unwrap();
        let mut state = StateRecorder::default();
        body.as_ref().save_state(&mut state).unwrap();
        // All values become different, so that a part of the state would be seen
        let step = body.as_mut();
        let step = step.as_step();
        step.add_position_step(Vec3::one());
        step.add_rotation_step(Vec3::one());
        step.calculate_world_space_bounds_internal();
        step.set_linear_velocity(Vec3::one());
        step.set_angular_velocity(Vec3::one());
        step.add_force(Vec3::one());
        step.add_torque(Vec3::one());
        step.reset_sleep_timer();
        step.accumulate_sleep_time(1.0, 2.0);
        step.set_allow_sleeping(false);
        let before = state_of(&body);
        for length in 0..state.get_data().len() {
            let mut cut = StateRecorder::default();
            cut.write_all(&state.get_data()[..length]).unwrap();
            assert!(body.as_mut().restore_state(&mut cut).is_err());
            assert_eq!(state_of(&body), before);
        }
        let mut wrong = StateRecorder::default();
        wrong.write_all(&vec![0; state.get_data().len()]).unwrap();
        assert!(body.as_mut().restore_state(&mut wrong).is_err());
        body.as_mut().restore_state(&mut state).unwrap();
    }

    /// The kinds of pairs, see `find_colliding_pairs_can_collide`.
    #[test]
    fn pairs_that_can_collide() {
        use EMotionType::{Dynamic, Kinematic, Static};
        let body = |motion_type, active: u32, index: u32| {
            let (arrays, mut cold) = create(&settings(motion_type)).unwrap().into_parts();
            arrays.set_index_in_active_bodies(0, active);
            cold.id = BodyID::new(index);
            Body(Box::new((arrays, cold)))
        };
        let inactive = Body::INACTIVE_INDEX;
        let test = |a: &Body, b: &Body| a.as_ref().find_colliding_pairs_can_collide(b.as_ref());
        let (dynamic0, dynamic1, sleeping) = (body(Dynamic, 0, 0), body(Dynamic, 1, 1), body(Dynamic, inactive, 2));
        let (kinematic, floor) = (body(Kinematic, 2, 3), body(Static, inactive, 4));
        assert!(test(&dynamic0, &dynamic1) && !test(&dynamic1, &dynamic0) && !test(&dynamic0, &dynamic0));
        assert!(test(&dynamic1, &sleeping) && test(&dynamic1, &floor) && test(&dynamic1, &kinematic));
        assert!(!test(&kinematic, &dynamic1) && !test(&kinematic, &floor) && test(&kinematic, &sleeping));

        let sensor = body(Static, inactive, 5);
        BodyStep::new(sensor.as_ref()).set_is_sensor(true);
        assert!(test(&kinematic, &sensor));
        BodyStep::new(floor.as_ref()).set_collide_kinematic_vs_non_dynamic(true);
        assert!(test(&kinematic, &floor));

        let group_filter: Option<std::sync::Arc<dyn GroupFilter>> = Some(std::sync::Arc::new(GroupFilterTable::new(2)));
        let group = CollisionGroup { group_filter, group_id: 1, sub_group_id: 1 };
        let (mut dynamic0, mut dynamic1) = (dynamic0, dynamic1);
        dynamic0.as_mut().set_collision_group(group.clone());
        assert!(test(&dynamic0, &dynamic1));
        dynamic1.as_mut().set_collision_group(group);
        assert!(!test(&dynamic0, &dynamic1));
    }
}
