// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![expect(unused_variables)] // Step 0: remove it with the last `todo!()` of this file

use crate::bits::binary_enum;
use crate::*;
use rustyjolt_math::{Quat, RVec3, Vec3};
use rustyjolt_stream::{BinaryState, StreamIn, enum_attribute};
use std::io::{Result, Write};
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
    shape: Option<Arc<dyn ShapeSettings>>,
    shape_ptr: Option<Shape>,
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
        todo!()
    }

    /// The shape, created from its settings if necessary. `Err` when there is no shape.
    pub fn get_shape(&self) -> ShapeResult {
        todo!()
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
        todo!()
    }

    /// Saves the settings with the shape, its materials and the group filter. Without a map the objects are left out.
    pub fn save_with_children(
        &self,
        stream: &mut dyn Write,
        shapes: Option<&mut ShapeToIDMap>,
        materials: Option<&mut MaterialToIDMap>,
        group_filters: Option<&mut GroupFilterToIDMap>,
    ) -> Result<()> {
        todo!()
    }

    /// Restores what [`save_with_children`](Self::save_with_children) saved.
    pub fn restore_with_children(
        stream: &mut StreamIn,
        shapes: &mut IDToShapeMap,
        materials: &mut IDToMaterialMap,
        group_filters: &mut IDToGroupFilterMap,
    ) -> Result<Self> {
        todo!()
    }
}

/// Shapes and group filters are compared by address.
impl PartialEq for BodyCreationSettings {
    fn eq(&self, other: &Self) -> bool {
        todo!()
    }
}

/// Without the shape and the group filter.
impl BinaryState for BodyCreationSettings {
    fn save_binary_state(&self, stream: &mut dyn Write) -> Result<()> {
        todo!()
    }

    fn restore_binary_state(&mut self, stream: &mut StreamIn) -> Result<()> {
        todo!()
    }
}
