// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `VehicleConstraint.h`.
// `RVec3` to `Vec3` and `Real` to `f32`
#![cfg_attr(not(feature = "double-precision"), expect(clippy::useless_conversion, clippy::unnecessary_cast))]

use crate::*;
use rustyjolt_core::hash64;
use rustyjolt_math::{JPH_PI, Mat44, Quat, RMat44, RVec3, Vec3, Vec4, acos, cos, degrees_to_radians, square, std_max};
use rustyjolt_stream::{BinaryState, StreamIn};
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

/// A callback of a step: `None` while it runs.
type CallbackSlot = Option<Option<Box<VehicleStepCallback>>>;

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

impl std::fmt::Display for VehicleError {
    fn fmt(&self, f: &mut std::fmt::Formatter) -> std::fmt::Result {
        match self {
            Self::NoWheels => f.write_str("there is no wheel"),
            Self::Wheel(i) => write!(f, "wheel {i} does not fit the controller"),
            Self::NoController => f.write_str("there is no controller"),
            Self::AntiRollBar(i) => write!(f, "anti-roll bar {i} has a wheel that does not exist"),
            Self::Differential(i) => write!(f, "differential {i} has a wheel that does not exist"),
            Self::Track(i) => write!(f, "track {i} has a wheel that does not exist"),
        }
    }
}

impl std::error::Error for VehicleError {}

/// A vehicle: a constraint, which [`VehicleStepListener`] also calls before each step. It has all functions of
/// [`Vehicle`].
pub struct VehicleConstraint {
    base: ConstraintBase,
    vehicle: Vehicle,
    controller: Box<dyn VehicleController>,
    pre_step_callback: CallbackSlot,
    post_collide_callback: CallbackSlot,
    post_step_callback: CallbackSlot,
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
    pub(crate) gravity_override: Vec3,
    pub(crate) is_gravity_overridden: bool,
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
        let wheels = settings.wheels.iter().zip(0..).map(|(wheel, i)| wheel.clone().ok_or(VehicleError::Wheel(i)));
        let wheels = wheels.collect::<std::result::Result<Vec<_>, _>>()?;
        let controller = controller_settings.construct_controller(&wheels)?;
        let mut vehicle = Vehicle {
            body: body.get_id(),
            forward: settings.forward,
            up: settings.up,
            world_up: settings.up,
            wheels: wheels.into_iter().map(Wheel::new).collect(),
            anti_roll_bars: settings.anti_roll_bars.clone(),
            tester: None,
            combine_friction: None,
            gravity_override: Vec3::zero(),
            is_gravity_overridden: false,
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

    /// Called first in the step, before the controller and the collision tests of the wheels.
    pub fn set_pre_step_callback(&mut self, callback: Option<Box<VehicleStepCallback>>) {
        self.pre_step_callback = Some(callback);
    }

    /// Called after the collision tests of the wheels.
    pub fn set_post_collide_callback(&mut self, callback: Option<Box<VehicleStepCallback>>) {
        self.post_collide_callback = Some(callback);
    }

    /// Called at the end of the step of the vehicle, before the sleep test.
    pub fn set_post_step_callback(&mut self, callback: Option<Box<VehicleStepCallback>>) {
        self.post_step_callback = Some(callback);
    }

    /// What [`VehicleStepListener`] calls. C++ calls it `OnStep`. A vehicle whose body is not in the system, or is
    /// static, does nothing, and without a collision tester its wheels find no ground.
    ///
    /// A callback must not add or remove bodies or constraints (that panics). A callback that panics is gone.
    pub fn on_step(&mut self, context: &StepListenerContext) {
        profile!("VehicleConstraint::OnStep");
        // Step only if we're in the broad phase
        let id = self.vehicle.body;
        let Some(body) = context.body_mut(id).filter(|body| body.is_in_broad_phase() && !body.is_static()) else {
            return;
        };

        // Before the controller, in case steering changes
        self.run_callback(context, |v| &mut v.pre_step_callback);

        let delta_time = context.delta_time;
        let vehicle = &mut self.vehicle;
        if vehicle.is_gravity_overridden {
            let gravity = vehicle.gravity_override;
            // The gravity of the system is replaced
            if body.is_active() {
                body.set_gravity_factor(0.0);
                // C++ asserts for a kinematic body
                if body.is_dynamic() {
                    body.add_force(gravity / body.get_inverse_mass_unchecked());
                }
            }
            vehicle.world_up = (-gravity).normalized_or(vehicle.world_up);
        } else {
            vehicle.world_up = (-context.gravity).normalized_or(vehicle.world_up);
        }

        self.controller.pre_collide(vehicle, context, delta_time);
        vehicle.collide_wheels(context, *body);

        // Immediately after the wheel collision
        self.run_callback(context, |v| &mut v.post_collide_callback);

        let vehicle = &mut self.vehicle;
        vehicle.apply_anti_roll_bars(delta_time);
        self.controller.post_collide(vehicle, context, delta_time);

        // Before the sleep test, in case velocities change
        self.run_callback(context, |v| &mut v.post_step_callback);

        // With rotating wheels the vehicle does not go to sleep
        if body.get_allow_sleeping() {
            let max_velocity = degrees_to_radians(10.0);
            let allow_sleep = self.controller.allow_sleep()
                && !self.vehicle.wheels.iter().any(|wheel| wheel.angular_velocity.abs() > max_velocity);
            if !allow_sleep {
                body.reset_sleep_timer();
            }
        }

        self.vehicle.current_step = self.vehicle.current_step.wrapping_add(1);
    }

    /// Calls a callback of the step, which can replace itself.
    fn run_callback(&mut self, context: &StepListenerContext, slot: fn(&mut Self) -> &mut CallbackSlot) {
        if let Some(Some(mut callback)) = slot(self).take() {
            callback(self, context);
            slot(self).get_or_insert(Some(callback));
        }
    }

    /// Where the forces of a wheel act, relative to the centers of mass of the vehicle and the contact body.
    fn suspension_force_point(wheel: &Wheel, body: BodyRef, contact: BodyRef) -> [Vec3; 2] {
        let settings = wheel.settings.base();
        let force_point = if settings.enable_suspension_force_point {
            body.get_world_transform() * settings.suspension_force_point
        } else {
            wheel.contact_position
        };
        [body, contact].map(|body| Vec3::from(force_point - body.get_center_of_mass_position()))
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
    /// C++: `VehicleConstraint::GetWheel` is one element.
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

    /// The anti-roll bars. Their wheel indices must stay valid. To add bars, use the settings.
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
        match &mut self.combine_friction {
            Some(combine) => combine(wheel_index, longitudinal_friction, lateral_friction, body2, sub_shape_id2),
            None => {
                let body_friction = body2.get_friction();
                *longitudinal_friction = (*longitudinal_friction * body_friction).sqrt();
                *lateral_friction = (*lateral_friction * body_friction).sqrt();
            }
        }
    }

    /// Replaces the gravity of the system for this vehicle. The step then sets the gravity factor of the body to 0.
    pub fn override_gravity(&mut self, gravity: Vec3) {
        self.gravity_override = gravity;
        self.is_gravity_overridden = true;
    }

    /// If [`override_gravity`](Self::override_gravity) is in effect.
    pub fn is_gravity_overridden(&self) -> bool {
        self.is_gravity_overridden
    }

    /// The gravity of the last [`override_gravity`](Self::override_gravity), also after a reset; zero before the first.
    pub fn get_gravity_override(&self) -> Vec3 {
        self.gravity_override
    }

    /// Ends the override and sets the gravity factor of `body`, the vehicle body, to 1.
    pub fn reset_gravity_override(&mut self, body: BodyStep) {
        self.is_gravity_overridden = false;
        body.set_gravity_factor(1.0);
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

/// The parts of the step.
impl Vehicle {
    /// Finds the ground below each wheel, or moves the contact of an earlier test.
    fn collide_wheels(&mut self, context: &StepListenerContext, body: BodyRef) {
        self.is_active = body.is_active();
        let num_steps = if self.is_active {
            self.num_steps_between_collision_test_active
        } else {
            self.num_steps_between_collision_test_inactive
        };
        let body_transform = body.get_world_transform();
        // C++ crashes without a tester
        let tester = self.tester.clone();
        // With a body filter of the user this can be the vehicle body itself, as in C++
        let ground = |id: BodyID| contact_body(context.step.body(id));

        for i in 0..self.wheels.len() as u32 {
            let wheel = &self.wheels[i as usize];
            let settings = wheel.settings.base();
            let max_length = settings.suspension_max_length;
            let ws_origin = body_transform * settings.position;
            let ws_direction = body_transform.multiply_3x3(settings.suspension_direction);
            let mut hit = None;

            if num_steps == 0 || self.current_step.wrapping_add(i) % num_steps != 0 {
                // Simplified test
                if !wheel.contact_body.is_invalid() && ground(wheel.contact_body).is_some() {
                    let mut contact = WheelHit {
                        body: wheel.contact_body,
                        sub_shape: wheel.contact_sub_shape,
                        position: wheel.contact_position,
                        normal: wheel.contact_normal,
                        suspension_length: wheel.suspension_length,
                    };
                    if let Some(tester) = &tester {
                        tester.predict_contact_properties(context, self, i, ws_origin, ws_direction, &mut contact);
                    }
                    hit = Some(contact);
                }
            } else if let Some(tester) = &tester {
                hit = tester.collide(context, self, i, ws_origin, ws_direction);
            }

            let wheel = &mut self.wheels[i as usize];
            let found = hit.and_then(|hit| ground(hit.body).map(|body| (hit, body)));
            wheel.is_contact_body_valid = found.is_some();
            let Some((hit, contact)) = found else {
                wheel.contact_body = BodyID::INVALID;
                wheel.contact_sub_shape = Default::default();
                wheel.suspension_length = max_length;
                continue;
            };
            wheel.contact_body = hit.body;
            wheel.contact_sub_shape = hit.sub_shape;
            wheel.contact_position = hit.position;
            wheel.contact_normal = hit.normal;
            wheel.suspension_length = hit.suspension_length;

            // Cached, the contact body can be removed
            wheel.contact_point_velocity = contact.get_point_velocity(hit.position);
            wheel.axle_plane_constant = RVec3::from(hit.normal).dot(ws_origin + wheel.suspension_length * ws_direction);
            self.is_active |= contact.is_active();

            // The longitudinal axis is in the up/forward plane
            let [forward, _, right] = self.get_wheel_local_basis(i);
            let forward = body_transform.multiply_3x3(forward);
            let right = body_transform.multiply_3x3(right);
            let wheel = &mut self.wheels[i as usize];
            let mut longitudinal = wheel.contact_normal.cross(right);
            if longitudinal.dot(forward) < 0.0 {
                longitudinal = -longitudinal;
            }
            wheel.contact_longitudinal =
                longitudinal.normalized_or(wheel.contact_normal.get_normalized_perpendicular());
            wheel.contact_lateral = wheel.contact_longitudinal.cross(wheel.contact_normal).normalized();
        }
    }

    fn apply_anti_roll_bars(&mut self, delta_time: f32) {
        for bar in &self.anti_roll_bars {
            debug_assert!(bar.stiffness >= 0.0);
            // The indices can be changed after `new`. C++ does not examine them
            let [left, right] = [bar.left_wheel, bar.right_wheel].map(|wheel| wheel as usize);
            if left >= self.wheels.len() || right >= self.wheels.len() {
                continue;
            }
            let [lw, rw] = [&self.wheels[left], &self.wheels[right]];
            let impulses = if lw.is_contact_body_valid && rw.is_contact_body_valid {
                let difference = rw.suspension_length - lw.suspension_length;
                let impulse = difference * bar.stiffness * delta_time;
                [-impulse, impulse]
            } else {
                [0.0; 2]
            };
            self.wheels[left].anti_roll_bar_impulse = impulses[0];
            self.wheels[right].anti_roll_bar_impulse = impulses[1];
        }
    }

    /// The part that keeps the vehicle upright.
    fn calculate_pitch_roll_part(&mut self, body_transform: RMat44, bodies: &[BodyStep; 2]) {
        if self.cos_max_pitch_roll_angle > -1.0 {
            let vehicle_up = body_transform.multiply_3x3(self.up);
            self.cos_pitch_roll_angle = self.world_up.dot(vehicle_up);
            if self.cos_pitch_roll_angle < self.cos_max_pitch_roll_angle {
                let rotation_axis = self.world_up.cross(vehicle_up);
                let length = rotation_axis.length();
                if length > 0.0 {
                    self.pitch_roll_rotation_axis = rotation_axis / length;
                }
                self.pitch_roll_part.calculate_constraint_properties(bodies, self.pitch_roll_rotation_axis, 0.0);
                return;
            }
        }
        self.pitch_roll_part.deactivate();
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
        self.vehicle.is_active
            && self.base.enabled
            && bodies.try_get(self.vehicle.body).is_some_and(|body| body.is_in_broad_phase() && !body.is_static())
    }

    fn reset_warm_start(&mut self) {
        for wheel in &mut self.vehicle.wheels {
            wheel.suspension_part.deactivate();
            wheel.suspension_max_up_part.deactivate();
            wheel.longitudinal_part.deactivate();
            wheel.lateral_part.deactivate();
        }
        self.vehicle.pitch_roll_part.deactivate();
    }

    fn setup_velocity_constraint(&mut self, bodies: Bodies, delta_time: f32) {
        let vehicle = &mut self.vehicle;
        let pitch_roll_bodies = two_bodies([vehicle.body, BodyID::INVALID], bodies);
        let body = pitch_roll_bodies[0];
        let body_transform = body.get_world_transform();
        let center_of_mass = body.get_shape().get_center_of_mass();
        let up = vehicle.up;
        let rotation = if body.is_dynamic() { inertia_rotation(body) } else { Columns::default() };

        for wheel in &mut vehicle.wheels {
            let contact = contact_body(bodies.try_get(wheel.contact_body)).filter(|_| wheel.is_contact_body_valid);
            wheel.is_contact_body_valid = contact.is_some();
            let Some(contact) = contact else {
                wheel.suspension_part.deactivate();
                wheel.suspension_max_up_part.deactivate();
                wheel.longitudinal_part.deactivate();
                wheel.lateral_part.deactivate();
                continue;
            };
            let pair = [body, two_bodies([wheel.contact_body, BodyID::INVALID], bodies)[0]];
            wheel.solver_bodies = SolverBodies::of_wheel(&pair);
            let rotations =
                [rotation, if pair[1].is_dynamic() { inertia_rotation(pair[1]) } else { Columns::default() }];

            let neg_contact_normal = -wheel.contact_normal;
            let [r1_plus_u, r2] = Self::suspension_force_point(wheel, *body, contact);
            let settings = wheel.settings.base();

            if settings.suspension_max_length > settings.suspension_min_length {
                let spring = settings.suspension_spring;
                let (mut stiffness, mut damping) = if spring.mode == ESpringMode::StiffnessAndDamping {
                    (spring.frequency, spring.damping)
                } else {
                    // The effective mass of the vehicle alone: without a force point the force is taken at the average
                    // length of the suspension
                    let force_point = if settings.enable_suspension_force_point {
                        settings.suspension_force_point
                    } else {
                        settings.position
                            + 0.5
                                * (settings.suspension_min_length + settings.suspension_max_length)
                                * settings.suspension_direction
                    };
                    let x = (force_point - center_of_mass).cross(-up);
                    let effective_mass = 1.0
                        / (body.get_inverse_mass_unchecked()
                            + x.dot(body.get_local_space_inverse_inertia_unchecked().multiply_3x3(x)));
                    if spring.mode == ESpringMode::FrequencyAndDamping {
                        let omega = 2.0 * JPH_PI * spring.frequency;
                        (effective_mass * square(omega), 2.0 * effective_mass * spring.damping * omega)
                    } else {
                        (effective_mass * spring.frequency, effective_mass * spring.damping)
                    }
                };

                // The spring is stiffer when the contact normal is not along the suspension, at most 10 times
                let ws_direction = body_transform.multiply_3x3(settings.suspension_direction);
                let cos_angle = std_max(0.1, ws_direction.dot(neg_contact_normal));
                stiffness /= cos_angle;
                damping /= cos_angle;

                let c = wheel.suspension_length - settings.suspension_max_length - settings.suspension_preload_length;
                let spring = SpringSettings::new(ESpringMode::StiffnessAndDamping, stiffness, damping);
                wheel.suspension_part.calculate_with(
                    delta_time,
                    &pair,
                    &rotations,
                    [r1_plus_u, r2],
                    neg_contact_normal,
                    wheel.anti_roll_bar_impulse,
                    c,
                    Some(&spring).filter(|s| s.has_stiffness_or_damping()),
                );
            } else {
                wheel.suspension_part.deactivate();
            }

            let hard = |part: &mut AxisConstraintPart, axis: Vec3| {
                part.calculate_with(0.0, &pair, &rotations, [r1_plus_u, r2], axis, 0.0, 0.0, None);
            };
            // A hard constraint at the minimum length
            if wheel.suspension_length < settings.suspension_min_length {
                hard(&mut wheel.suspension_max_up_part, neg_contact_normal);
            } else {
                wheel.suspension_max_up_part.deactivate();
            }

            let (longitudinal, lateral) = (-wheel.contact_longitudinal, -wheel.contact_lateral);
            hard(&mut wheel.longitudinal_part, longitudinal);
            hard(&mut wheel.lateral_part, lateral);
        }

        vehicle.pitch_roll_bodies = SolverBodies::new(&pitch_roll_bodies);
        vehicle.calculate_pitch_roll_part(body_transform, &pitch_roll_bodies);
    }

    fn warm_start_velocity_constraint(&mut self, bodies: Bodies, warm_start_impulse_ratio: f32) {
        let ratio = warm_start_impulse_ratio;
        for wheel in self.vehicle.wheels.iter_mut().filter(|wheel| wheel.is_contact_body_valid) {
            let velocities = &mut wheel.solver_bodies.load(bodies);
            let neg_contact_normal = -wheel.contact_normal;
            wheel.suspension_part.warm_start(velocities, neg_contact_normal, ratio);
            wheel.suspension_max_up_part.warm_start(velocities, neg_contact_normal, ratio);
            // The force of engine and brake is not kept
            wheel.longitudinal_part.warm_start(velocities, -wheel.contact_longitudinal, 0.0);
            wheel.lateral_part.warm_start(velocities, -wheel.contact_lateral, ratio);
            velocities.store_all(bodies);
        }
        let velocities = &mut self.vehicle.pitch_roll_bodies.load(bodies);
        self.vehicle.pitch_roll_part.warm_start(velocities, ratio);
        velocities.store_all(bodies);
    }

    fn solve_velocity_constraint(&mut self, bodies: Bodies, delta_time: f32) -> bool {
        let mut impulse = false;
        let mut chassis = self.vehicle.pitch_roll_bodies.load_body(bodies.arrays(), 0);
        for wheel in self.vehicle.wheels.iter_mut().filter(|wheel| wheel.is_contact_body_valid) {
            let velocities = &mut wheel.solver_bodies.load_with(bodies, chassis);
            let neg_contact_normal = -wheel.contact_normal;
            // The suspension can only push
            for part in [&mut wheel.suspension_part, &mut wheel.suspension_max_up_part] {
                if part.is_active() {
                    impulse |= part.solve_velocity_constraint(velocities, neg_contact_normal, 0.0, f32::MAX);
                }
            }
            velocities.store_all(bodies);
            chassis = velocities.body_0();
        }

        // The horizontal movement
        impulse |= self.controller.solve_longitudinal_and_lateral_constraints(&mut self.vehicle, bodies, delta_time);

        let vehicle = &mut self.vehicle;
        if vehicle.pitch_roll_part.is_active() {
            let velocities = &mut vehicle.pitch_roll_bodies.load(bodies);
            let axis = vehicle.pitch_roll_rotation_axis;
            impulse |= vehicle.pitch_roll_part.solve_velocity_constraint(velocities, axis, 0.0, f32::MAX);
            velocities.store_all(bodies);
        }
        impulse
    }

    fn solve_position_constraint(&mut self, bodies: Bodies, _delta_time: f32, baumgarte: f32) -> bool {
        let mut impulse = false;
        let vehicle = &mut self.vehicle;
        let pitch_roll_bodies = two_bodies([vehicle.body, BodyID::INVALID], bodies);
        let body = pitch_roll_bodies[0];
        let body_transform = body.get_world_transform();

        for wheel in vehicle.wheels.iter_mut().filter(|wheel| wheel.is_contact_body_valid) {
            // The axle at the minimum length must not go through the plane of the contact. This assumes that only the
            // vehicle moved and not the ground
            let settings = wheel.settings.base();
            let ws_direction = body_transform.multiply_3x3(settings.suspension_direction);
            let ws_position = body_transform * settings.position;
            let min_position = ws_position + settings.suspension_min_length * ws_direction;
            let distance = RVec3::from(wheel.contact_normal).dot(min_position) - wheel.axle_plane_constant;
            let max_up_error = distance as f32;
            if max_up_error < 0.0 {
                let contact = two_bodies([wheel.contact_body, BodyID::INVALID], bodies)[0];
                let pair = [body, contact];
                let neg_contact_normal = -wheel.contact_normal;
                // The bodies may have moved
                let [r1_plus_u, r2] = Self::suspension_force_point(wheel, *body, *contact);
                let part = &mut wheel.suspension_max_up_part;
                part.calculate_constraint_properties(&pair, r1_plus_u, r2, neg_contact_normal, 0.0);
                impulse |= part.solve_position_constraint(&pair, neg_contact_normal, max_up_error, baumgarte);
            }
        }

        vehicle.calculate_pitch_roll_part(body_transform, &pitch_roll_bodies);
        if vehicle.pitch_roll_part.is_active() {
            let c = vehicle.cos_pitch_roll_angle - vehicle.cos_max_pitch_roll_angle;
            impulse |= vehicle.pitch_roll_part.solve_position_constraint(&pitch_roll_bodies, c, baumgarte);
        }
        impulse
    }

    fn build_islands(&self, builder: &IslandBuilder, bodies: Bodies, active_bodies: &ActiveBodies) -> u32 {
        let vehicle = &self.vehicle;
        let body = bodies.try_get(vehicle.body).expect("an active vehicle has a body");

        // The dynamic bodies that the wheels touch, once each, in the order of the wheels
        let mut ids = Vec::with_capacity(vehicle.wheels.len() + 1);
        let mut needs_to_activate = false;
        for wheel in vehicle.wheels.iter().filter(|wheel| wheel.is_contact_body_valid) {
            let id = wheel.contact_body;
            if let Some(contact) = contact_body(bodies.try_get(id))
                && contact.is_dynamic()
                && !ids.contains(&id)
            {
                ids.push(id);
                needs_to_activate |= !contact.is_active();
            }
        }

        if !body.is_active() {
            // We told the system that we're active, so the vehicle must be too
            ids.push(vehicle.body);
            active_bodies.activate(bodies, &ids);
            ids.pop();
        } else if needs_to_activate {
            active_bodies.activate(bodies, &ids);
        }

        let index = body.get_index_in_active_bodies_internal();
        for id in ids {
            let contact = bodies.try_get(id).expect("it was just here");
            builder.link_bodies(index, contact.get_index_in_active_bodies_internal());
        }
        index
    }

    fn build_island_splits(&self, bodies: Bodies, masks: &SplitMasks) -> u32 {
        let body = bodies.try_get(self.vehicle.body).filter(|body| body.is_active());
        masks.assign_to_non_parallel_split(body.map(|body| body.get_index_in_active_bodies_internal()))
    }

    fn save_state(&self, stream: &mut StateRecorder) -> Result<()> {
        self.base.save_state(stream)?;
        self.controller.save_state(stream)?;
        let vehicle = &self.vehicle;
        for wheel in &vehicle.wheels {
            wheel.angular_velocity.save_binary_state(stream)?;
            wheel.angle.save_binary_state(stream)?;
            wheel.contact_body.save_binary_state(stream)?;
            wheel.contact_position.save_binary_state(stream)?;
            wheel.contact_normal.save_binary_state(stream)?;
            wheel.contact_lateral.save_binary_state(stream)?;
            wheel.suspension_length.save_binary_state(stream)?;
            wheel.suspension_part.save_state(stream)?;
            wheel.suspension_max_up_part.save_state(stream)?;
            wheel.longitudinal_part.save_state(stream)?;
            wheel.lateral_part.save_state(stream)?;
        }
        vehicle.pitch_roll_rotation_axis.save_binary_state(stream)?;
        vehicle.pitch_roll_part.save_state(stream)?;
        vehicle.current_step.save_binary_state(stream)
    }

    fn restore_state(&mut self, stream: &mut StateRecorder) -> Result<()> {
        self.base.restore_state(stream)?;
        self.controller.restore_state(stream)?;
        let vehicle = &mut self.vehicle;
        let stream = &mut StreamIn::without_factory(stream);
        for wheel in &mut vehicle.wheels {
            wheel.angular_velocity.restore_binary_state(stream)?;
            wheel.angle.restore_binary_state(stream)?;
            wheel.contact_body.restore_binary_state(stream)?;
            wheel.contact_position.restore_binary_state(stream)?;
            wheel.contact_normal.restore_binary_state(stream)?;
            wheel.contact_lateral.restore_binary_state(stream)?;
            wheel.suspension_length.restore_binary_state(stream)?;
            wheel.is_contact_body_valid = false;
            wheel.suspension_part.restore_state(stream)?;
            wheel.suspension_max_up_part.restore_state(stream)?;
            wheel.longitudinal_part.restore_state(stream)?;
            wheel.lateral_part.restore_state(stream)?;
        }
        vehicle.pitch_roll_rotation_axis.restore_binary_state(stream)?;
        vehicle.pitch_roll_part.restore_state(stream)?;
        vehicle.current_step.restore_binary_state(stream)
    }

    fn get_constraint_settings(&self) -> Option<Arc<dyn ConstraintSettings>> {
        let vehicle = &self.vehicle;
        Some(Arc::new(VehicleConstraintSettings {
            base: self.base.to_constraint_settings(),
            up: vehicle.up,
            forward: vehicle.forward,
            max_pitch_roll_angle: vehicle.get_max_pitch_roll_angle(),
            wheels: vehicle.wheels.iter().map(|wheel| Some(wheel.settings.clone())).collect(),
            anti_roll_bars: vehicle.anti_roll_bars.clone(),
            controller: Some(self.controller.get_settings(vehicle)),
        }))
    }

    #[cfg(feature = "debug-renderer")]
    fn draw_constraint(&self, renderer: &dyn rustyjolt_debug::DebugRenderer, bodies: Bodies) {
        if let Some(body) = bodies.try_get(self.vehicle.body) {
            self.controller.draw(renderer, &self.vehicle, body, self.base.draw_constraint_size);
        }
    }
}

/// The body of a wheel contact. C++ keeps using a dynamic body that was removed, which it cannot.
fn contact_body<'a>(body: Option<BodyRef<'a>>) -> Option<BodyRef<'a>> {
    body.filter(|body| !body.is_dynamic() || body.is_in_broad_phase())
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
