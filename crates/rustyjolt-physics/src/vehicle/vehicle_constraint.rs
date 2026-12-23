// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `VehicleConstraint.h`.
#![expect(unused_variables, dead_code)] // J7 removes it with the last `todo!()`

use crate::*;
use rustyjolt_core::hash64;
use rustyjolt_math::{Mat44, Quat, RMat44, Vec3, Vec4, acos, cos};
use std::any::Any;
use std::io::Result;
use std::ops::{Deref, DerefMut};
use std::sync::Arc;

/// Combines the friction of a tire with that of the body that it touches: the wheel index, the longitudinal and the
/// lateral friction of the tire, which it changes, the body and the part of its shape. C++ calls it `CombineFunction`.
pub type VehicleCombineFriction = dyn FnMut(u32, &mut f32, &mut f32, BodyRef, SubShapeID) + Send;

/// A callback in the step of a vehicle. C++ calls it `StepCallback`. The constraint is locked: to call
/// `with_constraint` for the same vehicle panics.
pub type VehicleStepCallback = dyn FnMut(&mut VehicleConstraint, &StepListenerContext) + Send;

/// Why [`VehicleConstraint::new`] failed. C++ checks none of these.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum VehicleError {
    /// There is no wheel.
    NoWheels,
    /// The settings of this wheel do not have the class that the controller needs.
    Wheel(u32),
    /// There is no controller.
    NoController,
    /// This anti-roll bar has a wheel that does not exist.
    AntiRollBar(u32),
    /// This differential has a wheel that does not exist.
    Differential(u32),
    /// This track has a wheel that does not exist.
    Track(u32),
}

/// A vehicle: a constraint, which [`VehicleStepListener`] also calls before each step. It has all functions of
/// [`Vehicle`].
pub struct VehicleConstraint {
    base: ConstraintBase,
    vehicle: Vehicle,
    controller: Box<dyn VehicleController>,
    pre_step_callback: Option<Box<VehicleStepCallback>>,
    post_collide_callback: Option<Box<VehicleStepCallback>>,
    post_step_callback: Option<Box<VehicleStepCallback>>,
}

/// Everything of a [`VehicleConstraint`] but the controller. Controllers and collision testers get it as argument.
pub struct Vehicle {
    pub(crate) body: BodyID,
    pub(crate) forward: Vec3,
    pub(crate) up: Vec3,
    pub(crate) world_up: Vec3,
    pub(crate) wheels: Vec<Wheel>,
    pub(crate) anti_roll_bars: VehicleAntiRollBars,
    pub(crate) tester: Option<Arc<dyn VehicleCollisionTester>>,
    pub(crate) combine_friction: Option<Box<VehicleCombineFriction>>,
    pub(crate) gravity_override: Option<Vec3>,
    pub(crate) is_active: bool,
    pub(crate) num_steps_between_collision_test_active: u32,
    pub(crate) num_steps_between_collision_test_inactive: u32,
    pub(crate) current_step: u32,
    pub(crate) cos_max_pitch_roll_angle: f32,
    pub(crate) cos_pitch_roll_angle: f32,
    pub(crate) pitch_roll_rotation_axis: Vec3,
    pub(crate) pitch_roll_part: AngleConstraintPart,
    /// The vehicle body and the world, from the setup of the velocity constraint.
    pub(crate) pitch_roll_bodies: SolverBodies,
}

impl Deref for VehicleConstraint {
    type Target = Vehicle;

    fn deref(&self) -> &Vehicle {
        &self.vehicle
    }
}

impl DerefMut for VehicleConstraint {
    fn deref_mut(&mut self) -> &mut Vehicle {
        &mut self.vehicle
    }
}

impl VehicleConstraint {
    /// A vehicle on a body. Add it with [`PhysicsSystem::add_constraint`] and then add a [`VehicleStepListener`].
    pub fn new(body: BodyRef, settings: &VehicleConstraintSettings) -> std::result::Result<Self, VehicleError> {
        debug_assert!(settings.up.is_normalized(1.0e-6) && settings.forward.is_normalized(1.0e-6));
        if settings.wheels.is_empty() {
            return Err(VehicleError::NoWheels);
        }
        let num_wheels = settings.wheels.len() as u32;
        for (i, bar) in (0..).zip(&settings.anti_roll_bars) {
            if [bar.left_wheel, bar.right_wheel].iter().any(|&wheel| wheel as u32 >= num_wheels) {
                return Err(VehicleError::AntiRollBar(i));
            }
        }
        let controller_settings = settings.controller.as_ref().ok_or(VehicleError::NoController)?;
        let controller = controller_settings.construct_controller(&settings.wheels)?;
        let mut vehicle = Vehicle {
            body: body.get_id(),
            forward: settings.forward,
            up: settings.up,
            world_up: settings.up,
            wheels: settings.wheels.iter().map(|wheel| Wheel::new(wheel.clone())).collect(),
            anti_roll_bars: settings.anti_roll_bars.clone(),
            tester: None,
            combine_friction: None,
            gravity_override: None,
            is_active: false,
            num_steps_between_collision_test_active: 1,
            num_steps_between_collision_test_inactive: 1,
            // So that not all vehicles test on the same step
            current_step: hash64(body.get_id().get_index().into()) as u32,
            cos_max_pitch_roll_angle: 0.0,
            cos_pitch_roll_angle: 0.0,
            pitch_roll_rotation_axis: Vec3::axis_y(),
            pitch_roll_part: Default::default(),
            pitch_roll_bodies: Default::default(),
        };
        vehicle.set_max_pitch_roll_angle(settings.max_pitch_roll_angle);
        Ok(Self {
            base: ConstraintBase::new(&settings.base),
            vehicle,
            controller,
            pre_step_callback: None,
            post_collide_callback: None,
            post_step_callback: None,
        })
    }

    /// The controller.
    pub fn get_controller(&self) -> &dyn VehicleController {
        &*self.controller
    }

    /// The controller.
    pub fn get_controller_mut(&mut self) -> &mut dyn VehicleController {
        &mut *self.controller
    }

    /// The controller, when it has this class.
    pub fn get_controller_as<C: VehicleController>(&self) -> Option<&C> {
        (&*self.controller as &dyn Any).downcast_ref()
    }

    /// The controller, when it has this class.
    pub fn get_controller_as_mut<C: VehicleController>(&mut self) -> Option<&mut C> {
        (&mut *self.controller as &mut dyn Any).downcast_mut()
    }

    /// Called first in the step, before the controller. The last moment to move the vehicle.
    pub fn set_pre_step_callback(&mut self, callback: Option<Box<VehicleStepCallback>>) {
        self.pre_step_callback = callback;
    }

    /// Called after the collision tests of the wheels.
    pub fn set_post_collide_callback(&mut self, callback: Option<Box<VehicleStepCallback>>) {
        self.post_collide_callback = callback;
    }

    /// Called at the end of the step of the vehicle, before the sleep test.
    pub fn set_post_step_callback(&mut self, callback: Option<Box<VehicleStepCallback>>) {
        self.post_step_callback = callback;
    }

    /// What [`VehicleStepListener`] calls. C++ calls it `OnStep`.
    pub fn on_step(&mut self, context: &StepListenerContext) {
        todo!("J7")
    }
}

impl Vehicle {
    /// The body of the vehicle.
    pub fn get_vehicle_body(&self) -> BodyID {
        self.body
    }

    /// Forward in the space of the body.
    pub fn get_local_forward(&self) -> Vec3 {
        self.forward
    }

    /// Up in the space of the body.
    pub fn get_local_up(&self) -> Vec3 {
        self.up
    }

    /// Up in world space: against gravity, from the last step.
    pub fn get_world_up(&self) -> Vec3 {
        self.world_up
    }

    /// The wheels.
    pub fn get_wheels(&self) -> &[Wheel] {
        &self.wheels
    }

    /// The wheels.
    pub fn get_wheels_mut(&mut self) -> &mut [Wheel] {
        &mut self.wheels
    }

    /// The anti-roll bars.
    pub fn get_anti_roll_bars(&self) -> &[VehicleAntiRollBar] {
        &self.anti_roll_bars
    }

    /// The anti-roll bars. Their wheel indices must stay valid.
    pub fn get_anti_roll_bars_mut(&mut self) -> &mut [VehicleAntiRollBar] {
        &mut self.anti_roll_bars
    }

    /// The largest angle (rad) between up of the vehicle and up of the world. Pi turns the limit off.
    pub fn set_max_pitch_roll_angle(&mut self, max_pitch_roll_angle: f32) {
        self.cos_max_pitch_roll_angle = cos(max_pitch_roll_angle);
    }

    /// See [`set_max_pitch_roll_angle`](Self::set_max_pitch_roll_angle).
    pub fn get_max_pitch_roll_angle(&self) -> f32 {
        acos(self.cos_max_pitch_roll_angle)
    }

    /// What finds the ground. A vehicle needs one before its first step.
    pub fn set_vehicle_collision_tester(&mut self, tester: Arc<dyn VehicleCollisionTester>) {
        self.tester = Some(tester);
    }

    /// The collision tester.
    pub fn get_vehicle_collision_tester(&self) -> Option<&Arc<dyn VehicleCollisionTester>> {
        self.tester.as_ref()
    }

    /// `None` is the default: the geometric mean.
    pub fn set_combine_friction(&mut self, combine_friction: Option<Box<VehicleCombineFriction>>) {
        self.combine_friction = combine_friction;
    }

    /// For a controller: calls the function of [`set_combine_friction`](Self::set_combine_friction), or the default.
    pub fn combine_friction(
        &mut self,
        wheel_index: u32,
        longitudinal_friction: &mut f32,
        lateral_friction: &mut f32,
        body2: BodyRef,
        sub_shape_id2: SubShapeID,
    ) {
        todo!("J7")
    }

    /// Replaces the gravity of the system for this vehicle. The step then sets the gravity factor of the body to 0.
    pub fn override_gravity(&mut self, gravity: Vec3) {
        self.gravity_override = Some(gravity);
    }

    /// If [`override_gravity`](Self::override_gravity) is in effect.
    pub fn is_gravity_overridden(&self) -> bool {
        self.gravity_override.is_some()
    }

    /// The gravity of [`override_gravity`](Self::override_gravity), or zero.
    pub fn get_gravity_override(&self) -> Vec3 {
        self.gravity_override.unwrap_or(Vec3::zero())
    }

    /// Ends the override and sets the gravity factor of `body`, the vehicle body, to 1.
    pub fn reset_gravity_override(&mut self, body: BodyStep) {
        todo!("J7")
    }

    /// The basis of a wheel in the space of the body, without the rotation about its axle: forward, up, right.
    pub fn get_wheel_local_basis(&self, wheel_index: u32) -> [Vec3; 3] {
        let wheel = &self.wheels[wheel_index as usize];
        let settings = wheel.settings.base();
        let steer_rotation = Quat::rotation(settings.steering_axis, wheel.steer_angle);
        let up = steer_rotation * settings.wheel_up;
        let forward = steer_rotation * settings.wheel_forward;
        let right = forward.cross(up).normalized();
        [up.cross(right).normalized(), up, right]
    }

    /// From the model of a wheel, with `wheel_right` and `wheel_up` as its axes, to the space of the body (not of the
    /// center of mass).
    pub fn get_wheel_local_transform(&self, wheel_index: u32, wheel_right: Vec3, wheel_up: Vec3) -> Mat44 {
        let wheel = &self.wheels[wheel_index as usize];
        let settings = wheel.settings.base();

        // From the model of the wheel to X = right, Y = up, Z = forward, where the wheel rotates
        let axis = |v: Vec3| Vec4::from_vec3(v, 0.0);
        let w = Vec4::new(0.0, 0.0, 0.0, 1.0);
        let wheel_to_rotational =
            Mat44::new(axis(wheel_right), axis(wheel_up), axis(wheel_up.cross(wheel_right)), w).transposed();

        // From there to the space of the vehicle
        let [forward, up, right] = self.get_wheel_local_basis(wheel_index);
        let position = settings.position + settings.suspension_direction * wheel.suspension_length;
        let rotational_to_local = Mat44::new(axis(right), axis(up), axis(forward), Vec4::from_vec3(position, 1.0));

        rotational_to_local * Mat44::rotation_x(wheel.angle) * wheel_to_rotational
    }

    /// As [`get_wheel_local_transform`](Self::get_wheel_local_transform) to world space. `body` is the vehicle body.
    pub fn get_wheel_world_transform(
        &self,
        wheel_index: u32,
        wheel_right: Vec3,
        wheel_up: Vec3,
        body: BodyRef,
    ) -> RMat44 {
        body.get_world_transform() * self.get_wheel_local_transform(wheel_index, wheel_right, wheel_up)
    }

    /// The number of steps between two collision tests of a wheel of an active vehicle; 0 is never, 1 the default.
    pub fn set_num_steps_between_collision_test_active(&mut self, steps: u32) {
        self.num_steps_between_collision_test_active = steps;
    }

    /// See [`set_num_steps_between_collision_test_active`](Self::set_num_steps_between_collision_test_active).
    pub fn get_num_steps_between_collision_test_active(&self) -> u32 {
        self.num_steps_between_collision_test_active
    }

    /// The same for a sleeping vehicle.
    pub fn set_num_steps_between_collision_test_inactive(&mut self, steps: u32) {
        self.num_steps_between_collision_test_inactive = steps;
    }

    /// See [`set_num_steps_between_collision_test_inactive`](Self::set_num_steps_between_collision_test_inactive).
    pub fn get_num_steps_between_collision_test_inactive(&self) -> u32 {
        self.num_steps_between_collision_test_inactive
    }
}

impl Constraint for VehicleConstraint {
    fn base(&self) -> &ConstraintBase {
        &self.base
    }

    fn base_mut(&mut self) -> &mut ConstraintBase {
        &mut self.base
    }

    fn get_sub_type(&self) -> EConstraintSubType {
        EConstraintSubType::Vehicle
    }

    fn notify_shape_changed(&mut self, _id: BodyID, _delta_com: Vec3) {}

    fn is_active(&self, bodies: Bodies) -> bool {
        todo!("J7")
    }

    fn reset_warm_start(&mut self) {
        todo!("J7")
    }

    fn setup_velocity_constraint(&mut self, bodies: Bodies, delta_time: f32) {
        todo!("J7")
    }

    fn warm_start_velocity_constraint(&mut self, bodies: Bodies, warm_start_impulse_ratio: f32) {
        todo!("J7")
    }

    fn solve_velocity_constraint(&mut self, bodies: Bodies, delta_time: f32) -> bool {
        todo!("J7")
    }

    fn solve_position_constraint(&mut self, bodies: Bodies, delta_time: f32, baumgarte: f32) -> bool {
        todo!("J7")
    }

    fn build_islands(&self, builder: &IslandBuilder, bodies: Bodies, active_bodies: &ActiveBodies) -> u32 {
        todo!("J7")
    }

    fn build_island_splits(&self, bodies: Bodies, masks: &SplitMasks) -> u32 {
        todo!("J7")
    }

    fn save_state(&self, stream: &mut StateRecorder) -> Result<()> {
        todo!("J7")
    }

    fn restore_state(&mut self, stream: &mut StateRecorder) -> Result<()> {
        todo!("J7")
    }

    fn get_constraint_settings(&self) -> Option<Arc<dyn ConstraintSettings>> {
        todo!("J7")
    }
}

/// Calls [`VehicleConstraint::on_step`] of a constraint before each step. It does nothing when the constraint is gone.
/// In C++ the constraint is the listener.
#[derive(Clone, Copy, Debug)]
pub struct VehicleStepListener(pub ConstraintId);

impl PhysicsStepListener for VehicleStepListener {
    fn on_step(&self, context: &StepListenerContext) {
        context.with_constraint_as(self.0, |vehicle: &mut VehicleConstraint| vehicle.on_step(context));
    }
}
