// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::vehicle_test::*;
use crate::{CameraState, Error, InputParams, Key, PreUpdateParams, Sample, SampleContext, Setting, Value, layers};
use rustyjolt_math::{Quat, RMat44, RVec3, Vec3, degrees_to_radians, square, std_max, std_min, tan};
use rustyjolt_physics::*;
use rustyjolt_stream::{BinaryState, StreamIn};
use std::io::Result as IoResult;
use std::sync::Arc;

/// Shows how a motorcycle could be made with the vehicle constraint.
pub struct MotorcycleTest {
    base: VehicleTest,
    /// If true, the front suspension force point is overridden
    override_front_suspension_force_point: bool,
    /// If true, the rear suspension force point is overridden
    override_rear_suspension_force_point: bool,
    enable_lean_controller: bool,
    /// If true, gravity is overridden to always oppose the ground normal
    override_gravity: bool,

    motorcycle_body: BodyID,
    vehicle: Option<ConstraintId>,
    camera_pivot: RMat44,

    // Player input
    forward: f32,
    /// Keeps track of last motorcycle direction so we know when to brake and when to accelerate
    previous_forward: f32,
    /// Keeps track of the current steering angle
    right: f32,
    brake: f32,
}

impl Default for MotorcycleTest {
    fn default() -> Self {
        Self {
            base: VehicleTest::default(),
            override_front_suspension_force_point: false,
            override_rear_suspension_force_point: false,
            enable_lean_controller: true,
            override_gravity: false,
            motorcycle_body: BodyID::default(),
            vehicle: None,
            camera_pivot: RMat44::identity(),
            forward: 0.0,
            previous_forward: 1.0,
            right: 0.0,
            brake: 0.0,
        }
    }
}

impl Sample for MotorcycleTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        self.base.initialize(context)?;

        // Loosely based on: https://www.whitedogbikes.com/whitedogblog/yamaha-xj-900-specs/
        const BACK_WHEEL_RADIUS: f32 = 0.31;
        const BACK_WHEEL_WIDTH: f32 = 0.05;
        const BACK_WHEEL_POS_Z: f32 = -0.75;
        const BACK_SUSPENSION_MIN_LENGTH: f32 = 0.3;
        const BACK_SUSPENSION_MAX_LENGTH: f32 = 0.5;
        const BACK_SUSPENSION_FREQ: f32 = 2.0;
        const BACK_BRAKE_TORQUE: f32 = 250.0;

        const FRONT_WHEEL_RADIUS: f32 = 0.31;
        const FRONT_WHEEL_WIDTH: f32 = 0.05;
        const FRONT_WHEEL_POS_Z: f32 = 0.75;
        const FRONT_SUSPENSION_MIN_LENGTH: f32 = 0.3;
        const FRONT_SUSPENSION_MAX_LENGTH: f32 = 0.5;
        const FRONT_SUSPENSION_FREQ: f32 = 1.5;
        const FRONT_BRAKE_TORQUE: f32 = 500.0;

        const HALF_VEHICLE_LENGTH: f32 = 0.4;
        const HALF_VEHICLE_WIDTH: f32 = 0.2;
        const HALF_VEHICLE_HEIGHT: f32 = 0.3;

        let max_steering_angle = degrees_to_radians(30.0);

        // Angle of the front suspension
        let caster_angle = degrees_to_radians(30.0);

        // Create vehicle body
        let position = RVec3::new(0.0, 2.0, 0.0);
        let half_extent = Vec3::new(HALF_VEHICLE_WIDTH, HALF_VEHICLE_HEIGHT, HALF_VEHICLE_LENGTH);
        let box_settings = BoxShapeSettings::new(half_extent, DEFAULT_CONVEX_RADIUS, None);
        let offset = Vec3::new(0.0, -HALF_VEHICLE_HEIGHT, 0.0);
        let motorcycle_shape = OffsetCenterOfMassShapeSettings::new(offset, box_settings).create()?;
        let (rotation, motion, layer) = (Quat::identity(), EMotionType::Dynamic, layers::MOVING);
        let mut settings = BodyCreationSettings::new(motorcycle_shape, position, rotation, motion, layer);
        settings.override_mass_properties = EOverrideMassProperties::CalculateInertia;
        settings.mass_properties_override.mass = 240.0;
        self.motorcycle_body = context.body_interface().create_and_add_body(&settings, EActivation::Activate)?;

        // Create vehicle constraint
        let mut vehicle =
            VehicleConstraintSettings { max_pitch_roll_angle: degrees_to_radians(60.0), ..Default::default() };
        vehicle.base.draw_constraint_size = 0.1;

        // Wheels
        let mut front = WheelSettingsWV::default();
        front.base.position = Vec3::new(0.0, -0.9 * HALF_VEHICLE_HEIGHT, FRONT_WHEEL_POS_Z);
        front.max_steer_angle = max_steering_angle;
        front.base.suspension_direction = Vec3::new(0.0, -1.0, tan(caster_angle)).normalized();
        front.base.steering_axis = -front.base.suspension_direction;
        front.base.radius = FRONT_WHEEL_RADIUS;
        front.base.width = FRONT_WHEEL_WIDTH;
        front.base.suspension_min_length = FRONT_SUSPENSION_MIN_LENGTH;
        front.base.suspension_max_length = FRONT_SUSPENSION_MAX_LENGTH;
        front.base.suspension_spring.frequency = FRONT_SUSPENSION_FREQ;
        front.max_brake_torque = FRONT_BRAKE_TORQUE;

        let mut back = WheelSettingsWV::default();
        back.base.position = Vec3::new(0.0, -0.9 * HALF_VEHICLE_HEIGHT, BACK_WHEEL_POS_Z);
        back.max_steer_angle = 0.0;
        back.base.radius = BACK_WHEEL_RADIUS;
        back.base.width = BACK_WHEEL_WIDTH;
        back.base.suspension_min_length = BACK_SUSPENSION_MIN_LENGTH;
        back.base.suspension_max_length = BACK_SUSPENSION_MAX_LENGTH;
        back.base.suspension_spring.frequency = BACK_SUSPENSION_FREQ;
        back.max_brake_torque = BACK_BRAKE_TORQUE;

        for (wheel, enabled) in [
            (&mut front, self.override_front_suspension_force_point),
            (&mut back, self.override_rear_suspension_force_point),
        ] {
            if enabled {
                let base = &mut wheel.base;
                base.enable_suspension_force_point = true;
                base.suspension_force_point = base.position + base.suspension_direction * base.suspension_min_length;
            }
        }

        vehicle.wheels = vec![Some(Arc::new(front)), Some(Arc::new(back))];

        let mut controller = MotorcycleControllerSettings::default();
        let base = &mut controller.base;
        base.engine.max_torque = 150.0;
        base.engine.min_rpm = 1000.0;
        base.engine.max_rpm = 10000.0;
        base.transmission.shift_down_rpm = 2000.0;
        base.transmission.shift_up_rpm = 8000.0;
        // From: https://www.blocklayer.com/rpm-gear-bikes
        base.transmission.gear_ratios = vec![2.27, 1.63, 1.3, 1.09, 0.96, 0.88];
        base.transmission.reverse_gear_ratios = vec![-4.0];
        base.transmission.clutch_strength = 2.0;

        // Differential (not really applicable to a motorcycle but we need one anyway to drive it)
        // Combining primary and final drive (back divided by front sprockets)
        base.differentials = vec![VehicleDifferentialSettings {
            left_wheel: -1,
            right_wheel: 1,
            differential_ratio: 1.93 * 40.0 / 16.0,
            ..Default::default()
        }];
        vehicle.controller = Some(Arc::new(controller));

        // Use half wheel width as convex radius so we get a rounded cylinder
        let tester = Arc::new(VehicleCollisionTesterCastCylinder::new(layers::MOVING, 1.0)?);
        self.vehicle = Some(add_vehicle(context, self.motorcycle_body, &vehicle, |vehicle| {
            vehicle.set_vehicle_collision_tester(tester);
        })?);

        self.camera_pivot = camera_pivot(context, self.motorcycle_body);
        Ok(())
    }

    fn process_input(&mut self, context: &mut SampleContext, params: &InputParams) {
        let pressed = |key| params.keyboard.is_key_pressed(key);
        let Some(id) = self.vehicle else { return };

        // Determine acceleration and brake
        self.forward = 0.0;
        self.brake = 0.0;
        if pressed(Key::Z) {
            self.brake = 1.0;
        } else if pressed(Key::Up) {
            self.forward = 1.0;
        } else if pressed(Key::Down) {
            self.forward = -1.0;
        }

        // Check if we're reversing direction
        if self.previous_forward * self.forward < 0.0 {
            // Get vehicle velocity in local space to the body of the vehicle
            let velocity = local_velocity(context, self.motorcycle_body);
            if (self.forward > 0.0 && velocity < -0.1) || (self.forward < 0.0 && velocity > 0.1) {
                // Brake while we've not stopped yet
                self.forward = 0.0;
                self.brake = 1.0;
            } else {
                // When we've come to a stop, accept the new direction
                self.previous_forward = self.forward;
            }
        }

        // Steering
        let mut right = 0.0;
        if pressed(Key::Left) {
            right = -1.0;
        } else if pressed(Key::Right) {
            right = 1.0;
        }
        const STEER_SPEED: f32 = 4.0;
        if right > self.right {
            self.right = std_min(self.right + STEER_SPEED * params.delta_time, right);
        } else if right < self.right {
            self.right = std_max(self.right - STEER_SPEED * params.delta_time, right);
        }

        // When leaned, we don't want to use the brakes fully as we'll spin out
        if self.brake > 0.0 {
            let world_up = -context.system.get_gravity().normalized();
            let rotation = context.body_interface().get_rotation(self.motorcycle_body);
            let local = context
                .system
                .with_constraint_as(id, |c: &mut VehicleConstraint| (c.get_local_up(), c.get_local_forward()));
            if let Some((up, fwd)) = local {
                let (up, fwd) = (rotation * up, rotation * fwd);
                let sin_lean_angle = world_up.cross(up).dot(fwd).abs();
                let brake_multiplier = square(1.0 - sin_lean_angle);
                self.brake *= brake_multiplier;
            }
        }
    }

    fn pre_physics_update(&mut self, context: &mut SampleContext, _params: &PreUpdateParams) {
        let Some(id) = self.vehicle else { return };
        self.base.pre_physics_update(context);

        self.camera_pivot = camera_pivot(context, self.motorcycle_body);

        // On user input, assure that the motorcycle is active
        if self.right != 0.0 || self.forward != 0.0 || self.brake != 0.0 {
            context.body_interface().activate_body(self.motorcycle_body);
        }

        // Pass the input on to the constraint
        context.system.with_constraint_as(id, |vehicle: &mut VehicleConstraint| {
            if let Some(controller) = vehicle.get_controller_as_mut::<MotorcycleController>() {
                controller.set_driver_input(self.forward, self.right, self.brake, 0.0);
                controller.enable_lean_controller(self.enable_lean_controller);
            }
        });

        if self.override_gravity {
            override_gravity(context, id, self.motorcycle_body).unwrap_or_else(|e| panic!("{e}"));
        }

        draw_wheels(context, id, self.motorcycle_body);
    }

    fn save_input_state(&self, _: &SampleContext, stream: &mut StateRecorder) -> IoResult<()> {
        for value in [self.forward, self.previous_forward, self.right, self.brake] {
            value.save_binary_state(stream)?;
        }
        Ok(())
    }

    fn restore_input_state(&mut self, _: &SampleContext, stream: &mut StateRecorder) -> IoResult<()> {
        for value in [&mut self.forward, &mut self.previous_forward, &mut self.right, &mut self.brake] {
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
        let mut settings = vec![self.base.setting()];
        // C++ reads the last two in each step. The force points need its button "Accept", here they restart the sample
        // at once
        let mut add = |name: &str, value, restart| {
            settings.push(Setting { name: name.into(), value: Value::Bool(value), restart });
        };
        add("Override Front Suspension Force Point", &mut self.override_front_suspension_force_point, true);
        add("Override Rear Suspension Force Point", &mut self.override_rear_suspension_force_point, true);
        add("Enable Lean Controller", &mut self.enable_lean_controller, false);
        add("Override Gravity", &mut self.override_gravity, false);
        settings
    }
}
