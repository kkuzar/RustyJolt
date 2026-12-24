// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `Character.h`: a character that is a rigid body.

#![cfg_attr(not(feature = "double-precision"), expect(clippy::useless_conversion))] // `RVec3` to `Vec3`

use super::character_base::character_base_getters;
use crate::*;
use rustyjolt_geometry::Plane;
use rustyjolt_math::{Quat, RMat44, RVec3, Vec3, acos};
use std::io;

/// The settings of a [`Character`].
#[derive(Clone)]
pub struct CharacterSettings {
    /// The base class of C++.
    pub base: CharacterBaseSettings,
    /// The layer of the body.
    pub layer: ObjectLayer,
    /// The mass (unit: kg).
    pub mass: f32,
    /// The friction.
    pub friction: f32,
    /// Multiplies the gravity for this character.
    pub gravity_factor: f32,
    /// The directions and axes in which the body can move.
    pub allowed_dofs: EAllowedDOFs,
}

impl Default for CharacterSettings {
    fn default() -> Self {
        Self {
            base: CharacterBaseSettings::default(),
            layer: ObjectLayer::default(),
            mass: 80.0,
            friction: 0.2,
            gravity_factor: 1.0,
            allowed_dofs: EAllowedDOFs(
                EAllowedDOFs::TRANSLATION_X.0 | EAllowedDOFs::TRANSLATION_Y.0 | EAllowedDOFs::TRANSLATION_Z.0,
            ),
        }
    }
}

/// A character that is a rigid body, usually a capsule. Set its velocity to move it and call
/// [`post_simulation`](Self::post_simulation) after each step to know what it stands on. Call
/// [`destroy`](Self::destroy) to remove the body.
///
/// Each function that takes the system locks the body as [`BodyInterface`] and the queries do: it panics in a callback of
/// a step, in a [`BodyActivationListener`] and in a thread that holds a lock of a body.
/// [`post_simulation`](Self::post_simulation) also locks the ground body.
pub struct Character {
    base: CharacterBase,
    body_id: BodyID,
    layer: ObjectLayer,
}

impl Character {
    /// Makes the body, but does not add it to the world. `Err` when there is no shape or the body cannot be made; C++
    /// keeps an invalid body ID.
    pub fn new(
        settings: &CharacterSettings,
        position: RVec3,
        rotation: Quat,
        user_data: u64,
        system: &PhysicsSystem,
    ) -> Result<Self, CreateBodyError> {
        let base = CharacterBase::new(&settings.base)?;
        let mut body =
            BodyCreationSettings::new(base.shape.clone(), position, rotation, EMotionType::Dynamic, settings.layer);
        body.allowed_dofs = settings.allowed_dofs;
        body.enhanced_internal_edge_removal = settings.base.enhanced_internal_edge_removal;
        body.override_mass_properties = EOverrideMassProperties::MassAndInertiaProvided;
        body.mass_properties_override.mass = settings.mass;
        body.friction = settings.friction;
        body.gravity_factor = settings.gravity_factor;
        body.user_data = user_data;
        let body_id = system.get_body_interface().create_body(&body)?;
        Ok(Self { base, body_id, layer: settings.layer })
    }

    /// Removes the body from the world and destroys it. C++ does the latter in the destructor. A character that is only
    /// dropped leaves its body.
    pub fn destroy(self, system: &PhysicsSystem) {
        let bodies = system.get_body_interface();
        bodies.remove_body(self.body_id);
        bodies.destroy_body(self.body_id);
    }

    /// Adds the body to the world.
    pub fn add_to_physics_system(&self, system: &PhysicsSystem, activation: EActivation) -> Result<(), OutOfNodes> {
        system.get_body_interface().add_body(self.body_id, activation)
    }

    /// Takes the body out of the world.
    pub fn remove_from_physics_system(&self, system: &PhysicsSystem) {
        system.get_body_interface().remove_body(self.body_id);
    }

    /// Wakes up the body.
    pub fn activate(&self, system: &impl BodySystem) {
        system.body_interface().activate_body(self.body_id);
    }

    character_base_getters!();

    /// Sets the steepest slope that the character can walk on (radians).
    pub fn set_max_slope_angle(&mut self, max_slope_angle: f32) {
        self.base.set_max_slope_angle(max_slope_angle);
    }

    /// Sets the up direction.
    pub fn set_up(&mut self, up: Vec3) {
        self.base.set_up(up);
    }

    /// Only a contact behind this plane can support the character.
    pub fn set_supporting_volume(&mut self, plane: Plane) {
        self.base.set_supporting_volume(plane);
    }

    /// Saves what the character stands on. The body is in [`PhysicsSystem::save_state`], the shape in neither.
    pub fn save_state(&self, stream: &mut StateRecorder) -> io::Result<()> {
        self.base.save_state(stream)
    }

    /// Restores what [`save_state`](Self::save_state) saved, see [`CharacterBase::restore_state`].
    pub fn restore_state(&mut self, stream: &mut StateRecorder) -> io::Result<()> {
        self.base.restore_state(stream)
    }

    /// The body of the character.
    pub fn get_body_id(&self) -> BodyID {
        self.body_id
    }

    /// The layer of the body.
    pub fn get_layer(&self) -> ObjectLayer {
        self.layer
    }

    /// Changes the layer. After an error the body is not in the world. The layer must be one that the
    /// [`BroadPhaseLayerInterface`] knows: with another one, such as [`OBJECT_LAYER_INVALID`], it can panic, and C++
    /// asserts.
    pub fn set_layer(&mut self, system: &impl BodySystem, layer: ObjectLayer) -> Result<(), OutOfNodes> {
        self.layer = layer;
        system.body_interface().set_object_layer(self.body_id, layer)
    }

    /// Changes both velocities.
    pub fn set_linear_and_angular_velocity(&self, system: &impl BodySystem, linear: Vec3, angular: Vec3) {
        system.body_interface().set_linear_and_angular_velocity(self.body_id, linear, angular);
    }

    /// The linear velocity (unit: m/s).
    pub fn get_linear_velocity(&self, system: &impl BodySystem) -> Vec3 {
        system.body_interface().get_linear_velocity(self.body_id)
    }

    /// Sets the linear velocity (unit: m/s).
    pub fn set_linear_velocity(&self, system: &impl BodySystem, velocity: Vec3) {
        system.body_interface().set_linear_velocity(self.body_id, velocity);
    }

    /// Adds to the linear velocity (unit: m/s).
    pub fn add_linear_velocity(&self, system: &impl BodySystem, velocity: Vec3) {
        system.body_interface().add_linear_velocity(self.body_id, velocity);
    }

    /// Adds an impulse at the center of mass.
    pub fn add_impulse(&self, system: &impl BodySystem, impulse: Vec3) {
        system.body_interface().add_impulse(self.body_id, impulse);
    }

    /// Position and rotation of the body.
    pub fn get_position_and_rotation(&self, system: &impl BodySystem) -> (RVec3, Quat) {
        system.body_interface().get_position_and_rotation(self.body_id)
    }

    /// Moves the body at once.
    pub fn set_position_and_rotation(
        &self,
        system: &PhysicsSystem,
        position: RVec3,
        rotation: Quat,
        activation: EActivation,
    ) {
        system.get_body_interface().set_position_and_rotation(self.body_id, position, rotation, activation);
    }

    /// The position of the origin of the shape.
    pub fn get_position(&self, system: &impl BodySystem) -> RVec3 {
        system.body_interface().get_position(self.body_id)
    }

    /// Moves the body at once.
    pub fn set_position(&self, system: &PhysicsSystem, position: RVec3, activation: EActivation) {
        system.get_body_interface().set_position(self.body_id, position, activation);
    }

    /// The rotation.
    pub fn get_rotation(&self, system: &impl BodySystem) -> Quat {
        system.body_interface().get_rotation(self.body_id)
    }

    /// Rotates the body at once.
    pub fn set_rotation(&self, system: &PhysicsSystem, rotation: Quat, activation: EActivation) {
        system.get_body_interface().set_rotation(self.body_id, rotation, activation);
    }

    /// The position of the center of mass.
    pub fn get_center_of_mass_position(&self, system: &impl BodySystem) -> RVec3 {
        system.body_interface().get_center_of_mass_position(self.body_id)
    }

    /// The transform of the origin of the shape.
    pub fn get_world_transform(&self, system: &impl BodySystem) -> RMat44 {
        system.body_interface().get_world_transform(self.body_id)
    }

    /// The shape in the world, for collision checks.
    pub fn get_transformed_shape(&self, system: &impl BodySystem) -> TransformedShape {
        system.body_interface().get_transformed_shape(self.body_id)
    }

    /// Changes the shape, for example to crouch. When `max_penetration_depth` is less than `f32::MAX`, a shape that
    /// would be deeper than this in something is refused and the result is `false`.
    pub fn set_shape(&mut self, system: &PhysicsSystem, shape: Shape, max_penetration_depth: f32) -> bool {
        if max_penetration_depth < f32::MAX {
            let mut had_collision = false;
            let position = self.get_position(system);
            self.check_collision_here(
                system,
                &shape,
                0.0,
                position,
                &mut Hits::new(|hit| {
                    had_collision |= hit.penetration_depth > max_penetration_depth;
                    had_collision
                }),
            );
            if had_collision {
                return false;
            }
        }
        self.base.shape = shape.clone();
        // Without new mass properties it cannot fail
        system.get_body_interface().set_shape(self.body_id, shape, false, EActivation::Activate).is_ok()
    }

    /// Finds what `shape` touches at this position and rotation. Sensors, the own body, back faces and inactive edges
    /// do not count. `movement_direction` helps to choose the normal at an edge. The results are relative to
    /// `base_offset`, see [`NarrowPhaseQuery::collide_shape`].
    pub fn check_collision(
        &self,
        system: &impl BodySystem,
        position: RVec3,
        rotation: Quat,
        movement_direction: Vec3,
        max_separation_distance: f32,
        shape: &Shape,
        base_offset: RVec3,
        collector: &mut CollideShapeCollector,
    ) {
        let center_of_mass =
            RMat44::rotation_translation(rotation, position).pre_translated(shape.get_center_of_mass());
        self.collide(
            system,
            center_of_mass,
            movement_direction,
            max_separation_distance,
            shape,
            base_offset,
            collector,
        );
    }

    /// With the transform of the center of mass.
    fn collide(
        &self,
        system: &impl BodySystem,
        center_of_mass_transform: RMat44,
        movement_direction: Vec3,
        max_separation_distance: f32,
        shape: &Shape,
        base_offset: RVec3,
        collector: &mut CollideShapeCollector,
    ) {
        let mut settings = CollideShapeSettings { max_separation_distance, ..Default::default() };
        settings.base.active_edge_mode = EActiveEdgeMode::CollideOnlyWithActive;
        settings.base.active_edge_movement_direction = movement_direction;
        settings.back_face_mode = EBackFaceMode::IgnoreBackFaces;
        let (broad_phase_layer_filter, object_layer_filter) = system.default_filters(self.layer);
        system.narrow_phase_query().collide_shape(
            shape,
            Vec3::one(),
            center_of_mass_transform,
            &settings,
            base_offset,
            collector,
            &broad_phase_layer_filter,
            &object_layer_filter,
            &OtherBodies(self.body_id),
            ShapeFilterArg::default(),
        );
    }

    /// Where the body is now, with the velocity of the body as movement direction.
    fn check_collision_here(
        &self,
        system: &impl BodySystem,
        shape: &Shape,
        max_separation_distance: f32,
        base_offset: RVec3,
        collector: &mut CollideShapeCollector,
    ) {
        let body = system.body_interface().read("Character::check_collision", self.body_id, None, |body| {
            // The center of mass of the new shape can be elsewhere
            let offset = shape.get_center_of_mass() - self.base.shape.get_center_of_mass();
            Some((body.get_center_of_mass_transform().pre_translated(offset), body.get_linear_velocity()))
        });
        let Some((transform, velocity)) = body else { return };
        self.collide(system, transform, velocity, max_separation_distance, shape, base_offset, collector);
    }

    /// Finds the ground. Call it after each [`PhysicsSystem::update`]. The character stands on something that is at most
    /// `max_separation_distance` away.
    pub fn post_simulation(&mut self, system: &impl BodySystem, max_separation_distance: f32) {
        let body = system.body_interface().read("Character::post_simulation", self.body_id, None, |body| {
            Some((body.get_position(), body.get_rotation(), body.get_linear_velocity()))
        });
        let Some((position, rotation, velocity)) = body else { return };

        // The hit with the normal that is the most up, the first of equal ones
        let up = self.base.up;
        let mut best_dot = -f32::MAX;
        let (mut body_id, mut sub_shape_id) = (BodyID::INVALID, SubShapeID::default());
        let (mut ground_position, mut ground_normal) = (RVec3::zero(), Vec3::zero());
        let mut collector = Hits::new(|hit: &CollideShapeResult| {
            let normal = -hit.penetration_axis.normalized();
            let dot = normal.dot(up);
            if dot > best_dot {
                (body_id, sub_shape_id) = (hit.body_id2, hit.sub_shape_id2);
                ground_position = position + hit.contact_point_on2;
                (ground_normal, best_dot) = (normal, dot);
            }
            false
        });
        let (distance, shape) = (max_separation_distance, &self.base.shape);
        self.check_collision(system, position, rotation, velocity, distance, shape, position, &mut collector);

        let base = &mut self.base;
        (base.ground_body_id, base.ground_sub_shape_id) = (body_id, sub_shape_id);
        (base.ground_position, base.ground_normal) = (ground_position, ground_normal);

        let found = system.body_interface().read("Character::post_simulation", body_id, false, |body| {
            let inverse = RMat44::inverse_rotation_translation(rotation, position);
            let local = Vec3::from(inverse * ground_position);
            base.ground_state = if base.get_supporting_volume().signed_distance(local) > 0.0 {
                EGroundState::NotSupported
            } else if base.is_slope_too_steep(ground_normal) {
                EGroundState::OnSteepGround
            } else {
                EGroundState::OnGround
            };
            base.ground_material = body.get_shape().get_material(sub_shape_id);
            base.ground_velocity = body.get_point_velocity(ground_position);
            base.ground_user_data = body.get_user_data();
            true
        });
        if !found {
            base.ground_state = EGroundState::InAir;
            base.ground_material = default_physics_material().clone();
            base.ground_velocity = Vec3::zero();
            base.ground_user_data = 0;
        }
    }

    /// The settings that make a character like this one. `None` when the body is destroyed, which C++ does not allow.
    pub fn get_character_settings(&self, system: &impl BodySystem) -> Option<CharacterSettings> {
        system.body_interface().read("Character::get_character_settings", self.body_id, None, |body| {
            Some(CharacterSettings {
                base: CharacterBaseSettings {
                    up: self.base.up,
                    supporting_volume: self.base.get_supporting_volume(),
                    max_slope_angle: acos(self.base.get_cos_max_slope_angle()),
                    enhanced_internal_edge_removal: body.get_enhanced_internal_edge_removal(),
                    shape: Some(self.base.shape.clone()),
                },
                layer: self.layer,
                mass: 1.0 / body.get_inverse_mass_unchecked(),
                friction: body.get_friction(),
                gravity_factor: body.get_gravity_factor(),
                allowed_dofs: body.get_allowed_dofs(),
            })
        })
    }
}

/// Everything but sensors and the own body.
struct OtherBodies(BodyID);

impl BodyFilter for OtherBodies {
    fn should_collide(&self, id: BodyID) -> bool {
        self.0 != id
    }

    fn should_collide_locked(&self, body: BodyRef) -> bool {
        !body.is_sensor()
    }
}

/// Gives each hit to a function, which returns `true` to end the query.
struct Hits<F> {
    add_hit: F,
    early_out_fraction: f32,
    context: Option<TransformedShape>,
}

impl<F: FnMut(&CollideShapeResult) -> bool> Hits<F> {
    fn new(add_hit: F) -> Self {
        let early_out_fraction = CollisionCollectorTraitsCollideShape::INITIAL_EARLY_OUT_FRACTION;
        Self { add_hit, early_out_fraction, context: None }
    }
}

impl<F: FnMut(&CollideShapeResult) -> bool> CollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape>
    for Hits<F>
{
    fn get_early_out_fraction(&self) -> f32 {
        self.early_out_fraction
    }

    fn reset_early_out_fraction(&mut self, fraction: f32) {
        self.early_out_fraction = fraction;
    }

    fn set_context(&mut self, context: Option<&TransformedShape>) {
        // Without the shape: a clone of an `Arc` that all threads use is slow
        self.context = context.map(|context| TransformedShape { shape: None, ..*context });
    }

    fn get_context(&self) -> Option<&TransformedShape> {
        self.context.as_ref()
    }

    fn add_hit(&mut self, result: &CollideShapeResult) {
        if (self.add_hit)(result) {
            self.force_early_out();
        }
    }
}
