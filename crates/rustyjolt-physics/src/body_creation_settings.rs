// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::bits::binary_enum;
use crate::*;
use rustyjolt_math::{Quat, RVec3, Vec3};
use rustyjolt_stream::{
    BinaryState, StreamIn, binary_state, enum_attribute, restore_object_reference, rtti, save_object_reference,
};
use std::io::{Error, ErrorKind, Result, Write};
use std::sync::Arc;

/// Where the mass and inertia of a body come from.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum EOverrideMassProperties {
    /// From the shape and its density.
    #[default]
    CalculateMassAndInertia,
    /// The mass from [`BodyCreationSettings::mass_properties_override`], and the inertia from the shape for this mass.
    CalculateInertia,
    /// Both from [`BodyCreationSettings::mass_properties_override`].
    MassAndInertiaProvided,
}

binary_enum!(EOverrideMassProperties { CalculateMassAndInertia, CalculateInertia, MassAndInertiaProvided });
enum_attribute!(EOverrideMassProperties { CalculateMassAndInertia, CalculateInertia, MassAndInertiaProvided });

/// The numbers of the group filters that were saved.
pub type GroupFilterToIDMap = rustyjolt_stream::ObjectToIDMap<dyn GroupFilter>;
/// The group filters that were restored.
pub type IDToGroupFilterMap = rustyjolt_stream::IDToObjectMap<dyn GroupFilter>;

/// The settings to create a rigid body.
#[derive(Clone)]
pub struct BodyCreationSettings {
    /// The position of the origin of the shape, not of the center of mass.
    pub position: RVec3,
    /// The rotation.
    pub rotation: Quat,
    /// The velocity of the center of mass (unit: m/s).
    pub linear_velocity: Vec3,
    /// The angular velocity (unit: rad/s).
    pub angular_velocity: Vec3,
    /// A value of the user.
    pub user_data: u64,
    /// The layer, which decides with what the body collides.
    pub object_layer: ObjectLayer,
    /// The group, which can also decide that.
    pub collision_group: CollisionGroup,
    /// How the body moves.
    pub motion_type: EMotionType,
    /// The directions and axes in which the body can move.
    pub allowed_dofs: EAllowedDOFs,
    /// Lets a static body become kinematic or dynamic later. It needs a shape with a mass.
    pub allow_dynamic_or_kinematic: bool,
    /// See [`BodyRef::is_sensor`].
    pub is_sensor: bool,
    /// See [`BodyRef::get_collide_kinematic_vs_non_dynamic`].
    pub collide_kinematic_vs_non_dynamic: bool,
    /// See [`BodyRef::get_use_manifold_reduction`].
    pub use_manifold_reduction: bool,
    /// See [`BodyRef::get_apply_gyroscopic_force`].
    pub apply_gyroscopic_force: bool,
    /// How well collisions are found at a high velocity.
    pub motion_quality: EMotionQuality,
    /// See [`BodyRef::get_enhanced_internal_edge_removal`].
    pub enhanced_internal_edge_removal: bool,
    /// If the body can go to sleep.
    pub allow_sleeping: bool,
    /// See [`BodyRef::get_friction`].
    pub friction: f32,
    /// See [`BodyRef::get_restitution`].
    pub restitution: f32,
    /// See [`BodyRef::get_linear_damping`].
    pub linear_damping: f32,
    /// See [`BodyRef::get_angular_damping`].
    pub angular_damping: f32,
    /// The maximum linear velocity (unit: m/s).
    pub max_linear_velocity: f32,
    /// The maximum angular velocity (unit: rad/s).
    pub max_angular_velocity: f32,
    /// The factor for gravity.
    pub gravity_factor: f32,
    /// See [`BodyRef::get_num_velocity_steps_override`].
    pub num_velocity_steps_override: u32,
    /// See [`BodyRef::get_num_position_steps_override`].
    pub num_position_steps_override: u32,
    /// Where the mass and inertia come from.
    pub override_mass_properties: EOverrideMassProperties,
    /// A factor for the calculated inertia, not for the provided one.
    pub inertia_multiplier: f32,
    /// The mass and inertia for [`override_mass_properties`](Self::override_mass_properties).
    pub mass_properties_override: MassProperties,
    pub(crate) shape: Option<Arc<dyn ShapeSettings>>,
    pub(crate) shape_ptr: Option<Shape>,
}

impl Default for BodyCreationSettings {
    fn default() -> Self {
        Self {
            position: RVec3::zero(),
            rotation: Quat::identity(),
            linear_velocity: Vec3::zero(),
            angular_velocity: Vec3::zero(),
            user_data: 0,
            object_layer: ObjectLayer::default(),
            collision_group: CollisionGroup::default(),
            motion_type: EMotionType::Dynamic,
            allowed_dofs: EAllowedDOFs::ALL,
            allow_dynamic_or_kinematic: false,
            is_sensor: false,
            collide_kinematic_vs_non_dynamic: false,
            use_manifold_reduction: true,
            apply_gyroscopic_force: false,
            motion_quality: EMotionQuality::Discrete,
            enhanced_internal_edge_removal: false,
            allow_sleeping: true,
            friction: 0.2,
            restitution: 0.0,
            linear_damping: 0.05,
            angular_damping: 0.05,
            max_linear_velocity: 500.0,
            max_angular_velocity: 0.25 * std::f32::consts::PI * 60.0,
            gravity_factor: 1.0,
            num_velocity_steps_override: 0,
            num_position_steps_override: 0,
            override_mass_properties: EOverrideMassProperties::default(),
            inertia_multiplier: 1.0,
            mass_properties_override: MassProperties::default(),
            shape: None,
            shape_ptr: None,
        }
    }
}

impl BodyCreationSettings {
    /// Settings with a shape.
    pub fn new(
        shape: impl Into<Shape>,
        position: RVec3,
        rotation: Quat,
        motion_type: EMotionType,
        object_layer: ObjectLayer,
    ) -> Self {
        Self { shape_ptr: Some(shape.into()), position, rotation, motion_type, object_layer, ..Self::default() }
    }

    /// Settings with the settings of a shape, which is created with the body.
    pub fn with_shape_settings(
        shape: Arc<dyn ShapeSettings>,
        position: RVec3,
        rotation: Quat,
        motion_type: EMotionType,
        object_layer: ObjectLayer,
    ) -> Self {
        Self { shape: Some(shape), position, rotation, motion_type, object_layer, ..Self::default() }
    }

    /// The settings of the shape, `None` when there is only a shape.
    pub fn get_shape_settings(&self) -> Option<&Arc<dyn ShapeSettings>> {
        self.shape.as_ref()
    }

    /// Replaces the shape by the settings of a shape.
    pub fn set_shape_settings(&mut self, shape: Arc<dyn ShapeSettings>) {
        (self.shape, self.shape_ptr) = (Some(shape), None);
    }

    /// Replaces the settings of the shape by the shape, so that they can be freed.
    pub fn convert_shape_settings(&mut self) -> ShapeResult {
        let result = self.get_shape();
        self.shape = None;
        self.shape_ptr = result.clone().ok();
        result
    }

    /// The shape, created from its settings if necessary. `Err` when there is no shape.
    pub fn get_shape(&self) -> ShapeResult {
        match (&self.shape_ptr, &self.shape) {
            (Some(shape), _) => Ok(shape.clone()),
            (None, Some(settings)) => settings.create(),
            (None, None) => Err(ShapeError("No shape present!".into())),
        }
    }

    /// Sets the shape and removes the settings of the shape.
    pub fn set_shape(&mut self, shape: impl Into<Shape>) {
        (self.shape, self.shape_ptr) = (None, Some(shape.into()));
    }

    /// If the body has a mass: it is or can become dynamic or kinematic.
    pub fn has_mass_properties(&self) -> bool {
        self.allow_dynamic_or_kinematic || self.motion_type != EMotionType::Static
    }

    /// The mass and inertia of the body.
    pub fn get_mass_properties(&self) -> std::result::Result<MassProperties, ShapeError> {
        if self.override_mass_properties == EOverrideMassProperties::MassAndInertiaProvided {
            return Ok(self.mass_properties_override);
        }
        let mut mass_properties = self.get_shape()?.get_mass_properties();
        if self.override_mass_properties == EOverrideMassProperties::CalculateInertia {
            mass_properties.scale_to_mass(self.mass_properties_override.mass);
        }
        mass_properties.inertia *= self.inertia_multiplier;
        mass_properties.inertia[(3, 3)] = 1.0;
        Ok(mass_properties)
    }

    pub(crate) fn is_finite(&self) -> bool {
        let vectors = [self.linear_velocity, self.angular_velocity];
        let numbers = [self.friction, self.restitution, self.linear_damping, self.angular_damping, self.gravity_factor];
        (0..3).all(|i| self.position[i].is_finite() && vectors.iter().all(|v| v[i].is_finite()))
            && numbers.into_iter().all(f32::is_finite)
            // Infinite is no maximum
            && !self.max_linear_velocity.is_nan()
            && !self.max_angular_velocity.is_nan()
    }

    /// Saves the settings with the shape, its materials and the group filter. Without a map the objects are left out.
    pub fn save_with_children(
        &self,
        stream: &mut dyn Write,
        shapes: Option<&mut ShapeToIDMap>,
        materials: Option<&mut MaterialToIDMap>,
        group_filters: Option<&mut GroupFilterToIDMap>,
    ) -> Result<()> {
        self.save_binary_state(stream)?;
        match (shapes, materials) {
            (Some(shapes), Some(materials)) => {
                let shape = self.get_shape().map_err(|error| Error::new(ErrorKind::InvalidInput, error))?;
                shape.save_with_children(stream, shapes, materials)?;
            }
            _ => (!0_u32).save_binary_state(stream)?,
        }
        save_object_reference(self.collision_group.group_filter.as_ref(), group_filters, stream)
    }

    /// Restores what [`save_with_children`](Self::save_with_children) saved.
    pub fn restore_with_children(
        stream: &mut StreamIn,
        shapes: &mut IDToShapeMap,
        materials: &mut IDToMaterialMap,
        group_filters: &mut IDToGroupFilterMap,
    ) -> Result<Self> {
        let mut settings = Self::default();
        settings.restore_binary_state(stream)?;
        settings.shape_ptr = Shape::restore_with_children(stream, shapes, materials)?;
        settings.collision_group.group_filter = restore_object_reference(group_filters, stream)?;
        Ok(settings)
    }
}

/// Shapes and group filters are compared by address.
impl PartialEq for BodyCreationSettings {
    fn eq(&self, other: &Self) -> bool {
        let has_same_shape_settings = match (&self.shape, &other.shape) {
            (Some(a), Some(b)) => Arc::ptr_eq(a, b),
            (a, b) => a.is_none() && b.is_none(),
        };
        let has_same_shape = self.shape_ptr.as_ref().map(Shape::as_ptr) == other.shape_ptr.as_ref().map(Shape::as_ptr);
        has_same_shape_settings
            && has_same_shape
            && self.user_data == other.user_data
            && self.position == other.position
            && self.rotation == other.rotation
            && self.linear_velocity == other.linear_velocity
            && self.angular_velocity == other.angular_velocity
            && self.collision_group == other.collision_group
            && self.object_layer == other.object_layer
            && self.motion_type == other.motion_type
            && self.allowed_dofs == other.allowed_dofs
            && self.allow_dynamic_or_kinematic == other.allow_dynamic_or_kinematic
            && self.is_sensor == other.is_sensor
            && self.collide_kinematic_vs_non_dynamic == other.collide_kinematic_vs_non_dynamic
            && self.use_manifold_reduction == other.use_manifold_reduction
            && self.apply_gyroscopic_force == other.apply_gyroscopic_force
            && self.motion_quality == other.motion_quality
            && self.enhanced_internal_edge_removal == other.enhanced_internal_edge_removal
            && self.allow_sleeping == other.allow_sleeping
            && self.friction == other.friction
            && self.restitution == other.restitution
            && self.linear_damping == other.linear_damping
            && self.angular_damping == other.angular_damping
            && self.max_linear_velocity == other.max_linear_velocity
            && self.max_angular_velocity == other.max_angular_velocity
            && self.gravity_factor == other.gravity_factor
            && self.num_velocity_steps_override == other.num_velocity_steps_override
            && self.num_position_steps_override == other.num_position_steps_override
            && self.override_mass_properties == other.override_mass_properties
            && self.inertia_multiplier == other.inertia_multiplier
            && self.mass_properties_override == other.mass_properties_override
    }
}

// Without the shape, the group filter and, as in C++, the user data
binary_state!(BodyCreationSettings {
    position,
    rotation,
    linear_velocity,
    angular_velocity,
    collision_group,
    object_layer,
    motion_type,
    allowed_dofs,
    allow_dynamic_or_kinematic,
    is_sensor,
    collide_kinematic_vs_non_dynamic,
    use_manifold_reduction,
    apply_gyroscopic_force,
    motion_quality,
    enhanced_internal_edge_removal,
    allow_sleeping,
    friction,
    restitution,
    linear_damping,
    angular_damping,
    max_linear_velocity,
    max_angular_velocity,
    gravity_factor,
    num_velocity_steps_override,
    num_position_steps_override,
    override_mass_properties,
    inertia_multiplier,
    mass_properties_override,
});

rtti!(BodyCreationSettings, "BodyCreationSettings" {
    "mPosition": position,
    "mRotation": rotation,
    "mLinearVelocity": linear_velocity,
    "mAngularVelocity": angular_velocity,
    "mUserData": user_data,
    "mShape": shape,
    "mCollisionGroup": collision_group,
    "mObjectLayer": object_layer,
    "mMotionType": motion_type,
    "mAllowedDOFs": allowed_dofs,
    "mAllowDynamicOrKinematic": allow_dynamic_or_kinematic,
    "mIsSensor": is_sensor,
    "mSensorDetectsStatic": collide_kinematic_vs_non_dynamic,
    "mUseManifoldReduction": use_manifold_reduction,
    "mApplyGyroscopicForce": apply_gyroscopic_force,
    "mMotionQuality": motion_quality,
    "mEnhancedInternalEdgeRemoval": enhanced_internal_edge_removal,
    "mAllowSleeping": allow_sleeping,
    "mFriction": friction,
    "mRestitution": restitution,
    "mLinearDamping": linear_damping,
    "mAngularDamping": angular_damping,
    "mMaxLinearVelocity": max_linear_velocity,
    "mMaxAngularVelocity": max_angular_velocity,
    "mGravityFactor": gravity_factor,
    "mNumVelocityStepsOverride": num_velocity_steps_override,
    "mNumPositionStepsOverride": num_position_steps_override,
    "mOverrideMassProperties": override_mass_properties,
    "mInertiaMultiplier": inertia_multiplier,
    "mMassPropertiesOverride": mass_properties_override,
});

#[cfg(all(test, not(loom)))]
mod tests {
    use super::*;

    /// Each member counts.
    #[test]
    fn equality() {
        type Change = fn(&mut BodyCreationSettings);
        let shape = Shape::from(SphereShape::new(1.0, None).unwrap());
        let settings = BodyCreationSettings::new(
            shape.clone(),
            RVec3::zero(),
            Quat::identity(),
            EMotionType::Dynamic,
            ObjectLayer(1),
        );
        assert!(settings == settings.clone());
        let mut same_shape = settings.clone();
        same_shape.set_shape(shape);
        assert!(settings == same_shape);
        let changes: [Change; 32] = [
            |s| s.position = RVec3::one(),
            |s| s.rotation = -s.rotation,
            |s| s.linear_velocity = Vec3::one(),
            |s| s.angular_velocity = Vec3::one(),
            |s| s.user_data = 1,
            |s| s.object_layer = ObjectLayer(2),
            |s| s.collision_group.group_id = 1,
            |s| s.collision_group.group_filter = Some(Arc::new(GroupFilterTable::default())),
            |s| s.motion_type = EMotionType::Kinematic,
            |s| s.allowed_dofs = EAllowedDOFs::PLANE_2D,
            |s| s.allow_dynamic_or_kinematic = true,
            |s| s.is_sensor = true,
            |s| s.collide_kinematic_vs_non_dynamic = true,
            |s| s.use_manifold_reduction = false,
            |s| s.apply_gyroscopic_force = true,
            |s| s.motion_quality = EMotionQuality::LinearCast,
            |s| s.enhanced_internal_edge_removal = true,
            |s| s.allow_sleeping = false,
            |s| s.friction = 2.0,
            |s| s.restitution = 2.0,
            |s| s.linear_damping = 2.0,
            |s| s.angular_damping = 2.0,
            |s| s.max_linear_velocity = 2.0,
            |s| s.max_angular_velocity = 2.0,
            |s| s.gravity_factor = 2.0,
            |s| s.num_velocity_steps_override = 2,
            |s| s.num_position_steps_override = 2,
            |s| s.override_mass_properties = EOverrideMassProperties::CalculateInertia,
            |s| s.inertia_multiplier = 2.0,
            |s| s.mass_properties_override.mass = 2.0,
            |s| s.set_shape(SphereShape::new(1.0, None).unwrap()),
            |s| s.set_shape_settings(Arc::new(SphereShapeSettings::default())),
        ];
        for (i, change) in changes.into_iter().enumerate() {
            let mut other = settings.clone();
            change(&mut other);
            assert!(settings != other && other == other.clone(), "{i}");
        }
    }

    #[test]
    fn convert_shape_settings() {
        let mut settings = BodyCreationSettings::default();
        assert!(settings.convert_shape_settings().is_err() && settings.get_mass_properties().is_err());

        settings.set_shape_settings(Arc::new(SphereShapeSettings::new(2.0, None)));
        let shape = settings.convert_shape_settings().unwrap();
        assert!(settings.get_shape_settings().is_none());
        assert!(settings.get_shape().unwrap().ptr_eq(&shape));
        assert!(settings.convert_shape_settings().unwrap().ptr_eq(&shape));

        settings.set_shape_settings(Arc::new(SphereShapeSettings::new(-1.0, None)));
        assert!(settings.get_shape().is_err());
        assert!(settings.convert_shape_settings().is_err());
        assert!(settings.get_shape_settings().is_none());
    }
}
