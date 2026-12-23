// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::vehicle_test::*;
use crate::{CameraState, Error, InputParams, Key, PreUpdateParams, Sample, SampleContext, Setting, layers};
use rustyjolt_math::{JPH_PI, Quat, RMat44, RVec3, Vec3, degrees_to_radians, sign};
use rustyjolt_physics::*;
use rustyjolt_stream::{BinaryState, StreamIn};
use std::io::Result as IoResult;
use std::sync::Arc;

const MAX_STEERING_ANGLE: f32 = degrees_to_radians(30.0);

/// Shows how a car could be made with a SixDOFConstraint.
#[derive(Default)]
pub struct VehicleSixDOFTest {
    base: VehicleTest,
    car_body: BodyID,
    /// Left front, right front, left rear and right rear
    wheels: Vec<ConstraintId>,
    /// The camera pivot, recorded before the physics update to align with the drawn world
    camera_pivot: RMat44,

    // Player input
    steering_angle: f32,
    speed: f32,
}

impl Sample for VehicleSixDOFTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        self.base.initialize(context)?;

        const HALF_VEHICLE_LENGTH: f32 = 2.0;
        const HALF_VEHICLE_WIDTH: f32 = 0.9;
        const HALF_VEHICLE_HEIGHT: f32 = 0.2;
        const HALF_WHEEL_HEIGHT: f32 = 0.3;
        const HALF_WHEEL_WIDTH: f32 = 0.05;
        const HALF_WHEEL_TRAVEL: f32 = 0.5;

        let (y, z) = (-HALF_VEHICLE_HEIGHT, HALF_VEHICLE_LENGTH - 2.0 * HALF_WHEEL_HEIGHT);
        let wheel_position = [
            Vec3::new(-HALF_VEHICLE_WIDTH, y, z),
            Vec3::new(HALF_VEHICLE_WIDTH, y, z),
            Vec3::new(-HALF_VEHICLE_WIDTH, y, -HALF_VEHICLE_LENGTH + 2.0 * HALF_WHEEL_HEIGHT),
            Vec3::new(HALF_VEHICLE_WIDTH, y, -HALF_VEHICLE_LENGTH + 2.0 * HALF_WHEEL_HEIGHT),
        ];

        let position = RVec3::new(0.0, 2.0, 0.0);

        let half_extent = Vec3::new(HALF_VEHICLE_WIDTH, HALF_VEHICLE_HEIGHT, HALF_VEHICLE_LENGTH);
        let body_shape = BoxShape::new(half_extent, DEFAULT_CONVEX_RADIUS, None)?;
        let mut wheel_settings =
            CylinderShapeSettings::new(HALF_WHEEL_WIDTH, HALF_WHEEL_HEIGHT, DEFAULT_CONVEX_RADIUS, None);
        wheel_settings.base.density = 1.0e4;
        let wheel_shape = wheel_settings.create()?;

        // Create group filter
        let group_filter: Arc<dyn GroupFilter> = Arc::new(GroupFilterTable::new(0));
        let group = CollisionGroup { group_filter: Some(group_filter), group_id: 0, sub_group_id: 0 };

        // Create vehicle body
        let bodies = context.body_interface();
        let (rotation, motion, layer) = (Quat::identity(), EMotionType::Dynamic, layers::MOVING);
        let mut settings = BodyCreationSettings::new(body_shape, position, rotation, motion, layer);
        settings.collision_group = group.clone();
        self.car_body = bodies.create_and_add_body(&settings, EActivation::Activate)?;

        // Create wheels
        for (i, &offset) in wheel_position.iter().enumerate() {
            let is_front = i < 2;
            let is_left = i % 2 == 0;

            let wheel_pos1 = position + offset;
            let wheel_pos2 = wheel_pos1 - Vec3::new(0.0, HALF_WHEEL_TRAVEL, 0.0);

            // Create body
            let rotation = Quat::rotation(Vec3::axis_z(), 0.5 * JPH_PI);
            let mut wheel = BodyCreationSettings::new(wheel_shape.clone(), wheel_pos2, rotation, motion, layer);
            wheel.friction = 1.0;
            wheel.collision_group = group.clone();
            let wheel = bodies.create_and_add_body(&wheel, EActivation::Activate)?;

            // Create constraint
            let mut settings = SixDOFConstraintSettings { position1: wheel_pos1, ..Default::default() };
            settings.position2 = wheel_pos2;
            settings.axis_x1 = if is_left { -Vec3::axis_x() } else { Vec3::axis_x() };
            settings.axis_x2 = settings.axis_x1;
            settings.axis_y1 = Vec3::axis_y();
            settings.axis_y2 = Vec3::axis_y();

            // The suspension works in the Y translation axis only
            settings.make_fixed_axis(EAxis::TranslationX);
            settings.set_limited_axis(EAxis::TranslationY, -HALF_WHEEL_TRAVEL, HALF_WHEEL_TRAVEL);
            settings.make_fixed_axis(EAxis::TranslationZ);
            let motor = |frequency, damping, force, torque| {
                MotorSettings::with_limits(ESpringMode::FrequencyAndDamping, frequency, damping, force, torque)
            };
            settings.motor_settings[EAxis::TranslationY as usize] = motor(2.0, 1.0, 1.0e5, 0.0);

            // Front wheel can rotate around the Y axis
            if is_front {
                settings.set_limited_axis(EAxis::RotationY, -MAX_STEERING_ANGLE, MAX_STEERING_ANGLE);
            } else {
                settings.make_fixed_axis(EAxis::RotationY);
            }

            // The Z axis is static
            settings.make_fixed_axis(EAxis::RotationZ);

            // The main engine drives the X axis
            settings.make_free_axis(EAxis::RotationX);
            settings.motor_settings[EAxis::RotationX as usize] = motor(2.0, 1.0, 0.0, 0.5e4);

            // The front wheel needs to be able to steer around the Y axis
            // However the motors work in the constraint space of the wheel, and since this rotates around the
            // X axis we need to drive both the Y and Z to steer
            if is_front {
                settings.motor_settings[EAxis::RotationY as usize] = motor(10.0, 1.0, 0.0, 1.0e6);
                settings.motor_settings[EAxis::RotationZ as usize] = motor(10.0, 1.0, 0.0, 1.0e6);
            }

            let constraint = bodies.create_constraint(&settings, self.car_body, wheel).ok_or("no body")?;
            let id = context.system.add_constraint(constraint);
            self.wheels.push(id);
            context.system.with_constraint_as(id, |c: &mut SixDOFConstraint| {
                // Drive the suspension
                c.set_target_position_cs(Vec3::new(0.0, -HALF_WHEEL_TRAVEL, 0.0));
                c.set_motor_state(EAxis::TranslationY, EMotorState::Position);

                // The front wheels steer around the Y axis, but in constraint space of the wheel this means we need to drive
                // both Y and Z (see comment above)
                if is_front {
                    c.set_target_orientation_cs(Quat::identity());
                    c.set_motor_state(EAxis::RotationY, EMotorState::Position);
                    c.set_motor_state(EAxis::RotationZ, EMotorState::Position);
                }
            });
        }

        self.camera_pivot = camera_pivot(context, self.car_body);
        Ok(())
    }

    fn process_input(&mut self, _: &mut SampleContext, params: &InputParams) {
        let pressed = |key| params.keyboard.is_key_pressed(key);
        const MAX_ROTATION_SPEED: f32 = 10.0 * JPH_PI;

        // Determine steering and speed
        self.steering_angle = 0.0;
        self.speed = 0.0;
        if pressed(Key::Left) {
            self.steering_angle = MAX_STEERING_ANGLE;
        }
        if pressed(Key::Right) {
            self.steering_angle = -MAX_STEERING_ANGLE;
        }
        if pressed(Key::Up) {
            self.speed = MAX_ROTATION_SPEED;
        }
        if pressed(Key::Down) {
            self.speed = -MAX_ROTATION_SPEED;
        }
    }

    fn pre_physics_update(&mut self, context: &mut SampleContext, _params: &PreUpdateParams) {
        self.base.pre_physics_update(context);

        self.camera_pivot = camera_pivot(context, self.car_body);

        // On user input, assure that the car is active
        let bodies = context.body_interface();
        if self.steering_angle != 0.0 || self.speed != 0.0 {
            bodies.activate_body(self.car_body);
        }

        // Brake if current velocity is in the opposite direction of the desired velocity
        let car_speed =
            bodies.get_linear_velocity(self.car_body).dot(bodies.get_rotation(self.car_body).rotate_axis_z());
        let brake = self.speed != 0.0 && car_speed != 0.0 && sign(self.speed) != sign(car_speed);

        for (i, &id) in self.wheels.iter().enumerate() {
            context.system.with_constraint_as(id, |c: &mut SixDOFConstraint| {
                let is_front = i < 2;
                if is_front {
                    // Steer front wheels
                    c.set_target_orientation_cs(Quat::rotation(Vec3::axis_y(), self.steering_angle));
                }

                if brake {
                    // Brake on the wheels
                    c.set_target_angular_velocity_cs(Vec3::zero());
                    c.set_motor_state(EAxis::RotationX, EMotorState::Velocity);
                } else if is_front && self.speed != 0.0 {
                    // Front wheel drive, since the motors are applied in the constraint space of the wheel
                    // it is always applied on the X axis
                    let speed = if i % 2 == 0 { -self.speed } else { self.speed };
                    c.set_target_angular_velocity_cs(Vec3::new(speed, 0.0, 0.0));
                    c.set_motor_state(EAxis::RotationX, EMotorState::Velocity);
                } else {
                    // Free spin
                    c.set_motor_state(EAxis::RotationX, EMotorState::Off);
                }
            });
        }
    }

    fn save_input_state(&self, _: &SampleContext, stream: &mut StateRecorder) -> IoResult<()> {
        for value in [self.steering_angle, self.speed] {
            value.save_binary_state(stream)?;
        }
        Ok(())
    }

    fn restore_input_state(&mut self, _: &SampleContext, stream: &mut StateRecorder) -> IoResult<()> {
        for value in [&mut self.steering_angle, &mut self.speed] {
            value.restore_binary_state(&mut StreamIn::without_factory(stream))?;
        }
        Ok(())
    }

    fn get_initial_camera(&self, camera: &mut CameraState) {
        camera_behind(camera);
    }

    fn get_camera_pivot(&self, _: &SampleContext, _heading: f32, _pitch: f32) -> RMat44 {
        self.camera_pivot
    }

    fn settings(&mut self) -> Vec<Setting<'_>> {
        vec![self.base.setting()]
    }
}
