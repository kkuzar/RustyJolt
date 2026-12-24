// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::soft_body::{IDToSharedSettingsMap, SharedSettingsToIDMap, SoftBodySharedSettings};
use crate::{CollisionGroup, GroupFilterToIDMap, IDToGroupFilterMap, IDToMaterialMap, MaterialToIDMap, ObjectLayer};
use rustyjolt_math::{Quat, RVec3};
use rustyjolt_stream::{BinaryState, StreamIn, binary_state, restore_object_reference, rtti, save_object_reference};
use std::io::{Result, Write};
use std::sync::Arc;

/// The settings to create a soft body.
#[derive(Clone)]
pub struct SoftBodyCreationSettings {
    /// The particles and constraints.
    pub settings: Option<Arc<SoftBodySharedSettings>>,
    /// The initial position.
    pub position: RVec3,
    /// The initial rotation.
    pub rotation: Quat,
    /// A value of the user.
    pub user_data: u64,
    /// The layer, which decides with what the body collides.
    pub object_layer: ObjectLayer,
    /// The group, which can also decide that.
    pub collision_group: CollisionGroup,
    /// The number of solver iterations. A huge number makes a step slow: the values of saved data are not checked.
    pub num_iterations: u32,
    /// dv/dt = -linear_damping * v.
    pub linear_damping: f32,
    /// The maximum velocity of a vertex (unit: m/s).
    pub max_linear_velocity: f32,
    /// The restitution in a collision.
    pub restitution: f32,
    /// The friction in a collision.
    pub friction: f32,
    /// n * R * T of the ideal gas in the body.
    pub pressure: f32,
    /// The factor for gravity.
    pub gravity_factor: f32,
    /// The size of the particles, which keeps them away from surfaces.
    pub vertex_radius: f32,
    /// Moves the body while it is simulated. False for a body that is fixed to the static world.
    pub update_position: bool,
    /// Puts `rotation` into the vertices; then the body has no rotation, which is a little more accurate.
    pub make_rotation_identity: bool,
    /// If the body can go to sleep.
    pub allow_sleeping: bool,
    /// If queries see both sides of the faces.
    pub faces_double_sided: bool,
}

impl Default for SoftBodyCreationSettings {
    fn default() -> Self {
        Self {
            settings: None,
            position: RVec3::zero(),
            rotation: Quat::identity(),
            user_data: 0,
            object_layer: ObjectLayer::default(),
            collision_group: CollisionGroup::default(),
            num_iterations: 5,
            linear_damping: 0.1,
            max_linear_velocity: 500.0,
            restitution: 0.0,
            friction: 0.2,
            pressure: 0.0,
            gravity_factor: 1.0,
            vertex_radius: 0.0,
            update_position: true,
            make_rotation_identity: true,
            allow_sleeping: true,
            faces_double_sided: false,
        }
    }
}

impl SoftBodyCreationSettings {
    /// Settings with shared settings.
    pub fn new(
        settings: Arc<SoftBodySharedSettings>,
        position: RVec3,
        rotation: Quat,
        object_layer: ObjectLayer,
    ) -> Self {
        Self { settings: Some(settings), position, rotation, object_layer, ..Self::default() }
    }

    /// Saves the settings with the shared settings, their materials and the group filter. Without a map the objects are
    /// left out.
    pub fn save_with_children(
        &self,
        stream: &mut dyn Write,
        shared_settings: Option<&mut SharedSettingsToIDMap>,
        materials: Option<&mut MaterialToIDMap>,
        group_filters: Option<&mut GroupFilterToIDMap>,
    ) -> Result<()> {
        self.save_binary_state(stream)?;
        match (&self.settings, shared_settings, materials) {
            // C++ reads a null pointer when there are maps and no settings
            (Some(settings), Some(shared_settings), Some(materials)) => {
                settings.save_with_materials(stream, shared_settings, materials)?;
            }
            _ => (!0_u32).save_binary_state(stream)?,
        }
        save_object_reference(self.collision_group.group_filter.as_ref(), group_filters, stream)
    }

    /// Restores what [`save_with_children`](Self::save_with_children) saved.
    pub fn restore_with_children(
        stream: &mut StreamIn,
        shared_settings: &mut IDToSharedSettingsMap,
        materials: &mut IDToMaterialMap,
        group_filters: &mut IDToGroupFilterMap,
    ) -> Result<Self> {
        let mut settings = Self::default();
        settings.restore_binary_state(stream)?;
        settings.settings = SoftBodySharedSettings::restore_with_materials(stream, shared_settings, materials)?;
        settings.collision_group.group_filter = restore_object_reference(group_filters, stream)?;
        Ok(settings)
    }
}

// Without the shared settings and the group filter
binary_state!(SoftBodyCreationSettings {
    position,
    rotation,
    user_data,
    object_layer,
    collision_group,
    num_iterations,
    linear_damping,
    max_linear_velocity,
    restitution,
    friction,
    pressure,
    gravity_factor,
    vertex_radius,
    update_position,
    make_rotation_identity,
    allow_sleeping,
    faces_double_sided,
});

rtti!(SoftBodyCreationSettings, "SoftBodyCreationSettings" {
    "mSettings": settings,
    "mPosition": position,
    "mRotation": rotation,
    "mUserData": user_data,
    "mObjectLayer": object_layer,
    "mCollisionGroup": collision_group,
    "mNumIterations": num_iterations,
    "mLinearDamping": linear_damping,
    "mMaxLinearVelocity": max_linear_velocity,
    "mRestitution": restitution,
    "mFriction": friction,
    "mPressure": pressure,
    "mGravityFactor": gravity_factor,
    "mVertexRadius": vertex_radius,
    "mUpdatePosition": update_position,
    "mMakeRotationIdentity": make_rotation_identity,
    "mAllowSleeping": allow_sleeping,
    "mFacesDoubleSided": faces_double_sided,
});
