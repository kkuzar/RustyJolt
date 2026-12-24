// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::vehicle_test::*;
use crate::{CameraState, Error, InputParams, Key, PreUpdateParams, Sample, SampleContext, Setting, Value, layers};
use rustyjolt_math::{Quat, RMat44, RVec3, Vec3, cos, degrees_to_radians, sin, tan};
use rustyjolt_physics::*;
use rustyjolt_stream::{BinaryState, StreamIn};
use std::io::Result as IoResult;
use std::sync::Arc;

/// The settings of the suspension of the front or the rear wheels.
struct Axle {
    caster_angle: f32,
    king_pin_angle: f32,
    camber: f32,
    toe: f32,
    suspension_forward_angle: f32,
    suspension_sideways_angle: f32,
    suspension_min_length: f32,
    suspension_max_length: f32,
    suspension_frequency: f32,
    suspension_damping: f32,
}

impl Default for Axle {
    fn default() -> Self {
        Self {
            caster_angle: 0.0,
            king_pin_angle: 0.0,
            camber: 0.0,
            toe: 0.0,
            suspension_forward_angle: 0.0,
            suspension_sideways_angle: 0.0,
            suspension_min_length: 0.3,
            suspension_max_length: 0.5,
            suspension_frequency: 1.5,
            suspension_damping: 0.5,
        }
    }
}

impl Axle {
    /// The left and the right wheel. The angles are in degrees.
    fn wheels(&self, position: Vec3, max_steer_angle: f32, hand_brake: bool) -> [WheelSettingsWV; 2] {
        let angle = degrees_to_radians;
        let sideways = tan(angle(self.suspension_sideways_angle));
        let suspension_dir = Vec3::new(sideways, -1.0, tan(angle(self.suspension_forward_angle))).normalized();
        let king_pin = -tan(angle(self.king_pin_angle));
        let steering_axis = Vec3::new(king_pin, 1.0, -tan(angle(self.caster_angle))).normalized();
        let wheel_up = Vec3::new(sin(angle(self.camber)), cos(angle(self.camber)), 0.0);
        let wheel_forward = Vec3::new(-sin(angle(self.toe)), 0.0, cos(angle(self.toe)));
        let flip_x = Vec3::new(-1.0, 1.0, 1.0);
        let flip = |v| flip_x * v;
        let wheel = |position, mirror: &dyn Fn(Vec3) -> Vec3| {
            let mut w = WheelSettingsWV::default();
            w.base.position = position;
            w.base.suspension_direction = mirror(suspension_dir);
            w.base.steering_axis = mirror(steering_axis);
            w.base.wheel_up = mirror(wheel_up);
            w.base.wheel_forward = mirror(wheel_forward);
            w.base.suspension_min_length = self.suspension_min_length;
            w.base.suspension_max_length = self.suspension_max_length;
            w.base.suspension_spring.frequency = self.suspension_frequency;
            w.base.suspension_spring.damping = self.suspension_damping;
            w.max_steer_angle = max_steer_angle;
            if !hand_brake {
                w.max_hand_brake_torque = 0.0;
            }
            w
        };
        let right = Vec3::new(-position.get_x(), position.get_y(), position.get_z());
        [wheel(position, &|v| v), wheel(right, &flip)]
    }

    fn settings<'a>(&'a mut self, side: &str, settings: &mut Vec<Setting<'a>>) {
        let mut add = |name: &str, value, min, max, step| {
            let value = Value::Float { value, min, max, step };
            settings.push(Setting { name: format!("{side} {name}"), value, restart: true });
        };
        add("Caster Angle", &mut self.caster_angle, -89.0, 89.0, 1.0);
        add("King Pin Angle", &mut self.king_pin_angle, -89.0, 89.0, 1.0);
        add("Camber", &mut self.camber, -89.0, 89.0, 1.0);
        add("Toe", &mut self.toe, -89.0, 89.0, 1.0);
        add("Suspension Forward Angle", &mut self.suspension_forward_angle, -89.0, 89.0, 1.0);
        add("Suspension Sideways Angle", &mut self.suspension_sideways_angle, -89.0, 89.0, 1.0);
        add("Suspension Min Length", &mut self.suspension_min_length, 0.0, 3.0, 0.01);
        add("Suspension Max Length", &mut self.suspension_max_length, 0.0, 3.0, 0.01);
        add("Suspension Frequency", &mut self.suspension_frequency, 0.1, 5.0, 0.01);
        add("Suspension Damping", &mut self.suspension_damping, 0.0, 2.0, 0.01);
    }
}

/// Shows how a car could be made with a vehicle constraint.
pub struct VehicleConstraintTest {
    base: VehicleTest,
    initial_roll_angle: f32,
    max_roll_angle: f32,
    max_steering_angle: f32,
    collision_mode: usize,
    four_wheel_drive: bool,
    anti_rollbar: bool,
    limited_slip_differentials: bool,
    override_gravity: bool,
    max_engine_torque: f32,
    clutch_strength: f32,
    front: Axle,
    rear: Axle,

    car_body: BodyID,
    vehicle: Option<ConstraintId>,
    testers: Vec<Arc<dyn VehicleCollisionTester>>,
    camera_pivot: RMat44,

    // Player input
    forward: f32,
    /// Keeps track of last car direction so we know when to brake and when to accelerate
    previous_forward: f32,
    right: f32,
    brake: f32,
    hand_brake: f32,
}

impl Default for VehicleConstraintTest {
    fn default() -> Self {
        Self {
            base: VehicleTest::default(),
            initial_roll_angle: 0.0,
            max_roll_angle: 60.0,
            max_steering_angle: 30.0,
            collision_mode: 2,
            four_wheel_drive: false,
            anti_rollbar: true,
            limited_slip_differentials: true,
            override_gravity: false,
            max_engine_torque: 500.0,
            clutch_strength: 10.0,
            front: Axle::default(),
            rear: Axle::default(),
            car_body: BodyID::default(),
            vehicle: None,
            testers: Vec::new(),
            camera_pivot: RMat44::identity(),
            forward: 0.0,
            previous_forward: 1.0,
            right: 0.0,
            brake: 0.0,
            hand_brake: 0.0,
        }
    }
}

impl Sample for VehicleConstraintTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        self.base.initialize(context)?;

        const WHEEL_RADIUS: f32 = 0.3;
        const WHEEL_WIDTH: f32 = 0.1;
        const HALF_VEHICLE_LENGTH: f32 = 2.0;
        const HALF_VEHICLE_WIDTH: f32 = 0.9;
        const HALF_VEHICLE_HEIGHT: f32 = 0.2;

        // Create collision testers
        let (up, max_slope_angle) = (Vec3::axis_y(), degrees_to_radians(80.0));
        let sphere = VehicleCollisionTesterCastSphere::new(layers::MOVING, 0.5 * WHEEL_WIDTH, up, max_slope_angle)?;
        self.testers = vec![
            Arc::new(VehicleCollisionTesterRay::new(layers::MOVING, up, max_slope_angle)),
            Arc::new(sphere),
            Arc::new(VehicleCollisionTesterCastCylinder::new(layers::MOVING, 0.1)?),
        ];

        // Create vehicle body
        let position = RVec3::new(0.0, 2.0, 0.0);
        let half_extent = Vec3::new(HALF_VEHICLE_WIDTH, HALF_VEHICLE_HEIGHT, HALF_VEHICLE_LENGTH);
        let box_settings = BoxShapeSettings::new(half_extent, DEFAULT_CONVEX_RADIUS, None);
        let offset = Vec3::new(0.0, -HALF_VEHICLE_HEIGHT, 0.0);
        let car_shape = OffsetCenterOfMassShapeSettings::new(offset, box_settings).create()?;
        let rotation = Quat::rotation(Vec3::axis_z(), degrees_to_radians(self.initial_roll_angle));
        let (motion, layer) = (EMotionType::Dynamic, layers::MOVING);
        let mut car_body_settings = BodyCreationSettings::new(car_shape, position, rotation, motion, layer);
        car_body_settings.override_mass_properties = EOverrideMassProperties::CalculateInertia;
        car_body_settings.mass_properties_override.mass = 1500.0;
        self.car_body = context.body_interface().create_and_add_body(&car_body_settings, EActivation::Activate)?;

        // Create vehicle constraint
        let mut vehicle = VehicleConstraintSettings {
            max_pitch_roll_angle: degrees_to_radians(self.max_roll_angle),
            ..Default::default()
        };
        vehicle.base.draw_constraint_size = 0.1;

        // Wheels: left front, right front, left rear, right rear
        let y = -0.9 * HALF_VEHICLE_HEIGHT;
        let front = Vec3::new(HALF_VEHICLE_WIDTH, y, HALF_VEHICLE_LENGTH - 2.0 * WHEEL_RADIUS);
        let rear = Vec3::new(HALF_VEHICLE_WIDTH, y, -HALF_VEHICLE_LENGTH + 2.0 * WHEEL_RADIUS);
        // Front wheel doesn't have hand brake
        let front = self.front.wheels(front, degrees_to_radians(self.max_steering_angle), false);
        let rear = self.rear.wheels(rear, 0.0, true);
        for mut w in front.into_iter().chain(rear) {
            w.base.radius = WHEEL_RADIUS;
            w.base.width = WHEEL_WIDTH;
            vehicle.wheels.push(Some(Arc::new(w)));
        }

        let mut controller = WheeledVehicleControllerSettings::default();

        // Differential
        let differential =
            |left_wheel, right_wheel| VehicleDifferentialSettings { left_wheel, right_wheel, ..Default::default() };
        controller.differentials = vec![differential(0, 1)];
        if self.four_wheel_drive {
            controller.differentials.push(differential(2, 3));

            // Split engine torque
            for d in &mut controller.differentials {
                d.engine_torque_ratio = 0.5;
            }
        }
        vehicle.controller = Some(Arc::new(controller));

        // Anti rollbars
        if self.anti_rollbar {
            vehicle.anti_roll_bars = [(0, 1), (2, 3)]
                .map(|(left_wheel, right_wheel)| VehicleAntiRollBar { left_wheel, right_wheel, ..Default::default() })
                .into();
        }

        // The vehicle settings were tweaked with a buggy implementation of the longitudinal tire impulses, this meant that
        // PhysicsSettings::mNumVelocitySteps times more impulse could be applied than intended. To keep the behavior of the
        // vehicle the same we increase the max longitudinal impulse by the same factor. In a future version the vehicle
        // will be retweaked.
        let id = add_vehicle(context, self.car_body, &vehicle, |vehicle| {
            if let Some(controller) = vehicle.get_controller_as_mut::<WheeledVehicleController>() {
                controller.set_tire_max_impulse_callback(Box::new(
                    |_, longitudinal_impulse, lateral_impulse, suspension_impulse, longitudinal, lateral, _, _, _| {
                        *longitudinal_impulse = 10.0 * longitudinal * suspension_impulse;
                        *lateral_impulse = lateral * suspension_impulse;
                    },
                ));
            }
        })?;
        self.vehicle = Some(id);

        self.camera_pivot = camera_pivot(context, self.car_body);
        Ok(())
    }

    fn process_input(&mut self, context: &mut SampleContext, params: &InputParams) {
        let pressed = |key| params.keyboard.is_key_pressed(key);

        // Determine acceleration and brake
        self.forward = 0.0;
        if pressed(Key::Up) {
            self.forward = 1.0;
        } else if pressed(Key::Down) {
            self.forward = -1.0;
        }

        // Check if we're reversing direction
        self.brake = 0.0;
        if self.previous_forward * self.forward < 0.0 {
            // Get vehicle velocity in local space to the body of the vehicle
            let velocity = local_velocity(context, self.car_body);
            if (self.forward > 0.0 && velocity < -0.1) || (self.forward < 0.0 && velocity > 0.1) {
                // Brake while we've not stopped yet
                self.forward = 0.0;
                self.brake = 1.0;
            } else {
                // When we've come to a stop, accept the new direction
                self.previous_forward = self.forward;
            }
        }

        // Hand brake will cancel gas pedal
        self.hand_brake = 0.0;
        if pressed(Key::Z) {
            self.forward = 0.0;
            self.hand_brake = 1.0;
        }

        // Steering
        self.right = 0.0;
        if pressed(Key::Left) {
            self.right = -1.0;
        } else if pressed(Key::Right) {
            self.right = 1.0;
        }
    }

    fn pre_physics_update(&mut self, context: &mut SampleContext, _params: &PreUpdateParams) {
        let Some(id) = self.vehicle else { return };
        self.base.pre_physics_update(context);

        self.camera_pivot = camera_pivot(context, self.car_body);

        // On user input, assure that the car is active
        if self.right != 0.0 || self.forward != 0.0 || self.brake != 0.0 || self.hand_brake != 0.0 {
            context.body_interface().activate_body(self.car_body);
        }

        context.system.with_constraint_as(id, |vehicle: &mut VehicleConstraint| {
            if let Some(controller) = vehicle.get_controller_as_mut::<WheeledVehicleController>() {
                // Update vehicle statistics
                controller.get_engine_mut().max_torque = self.max_engine_torque;
                controller.get_transmission_mut().clutch_strength = self.clutch_strength;

                // Set slip ratios to the same for everything
                let limited_slip_ratio = if self.limited_slip_differentials { 1.4 } else { f32::MAX };
                controller.set_differential_limited_slip_ratio(limited_slip_ratio);
                for d in controller.get_differentials_mut() {
                    d.limited_slip_ratio = limited_slip_ratio;
                }

                // Pass the input on to the constraint
                controller.set_driver_input(self.forward, self.right, self.brake, self.hand_brake);
            }

            // Set the collision tester
            vehicle.set_vehicle_collision_tester(self.testers[self.collision_mode].clone());
        });

        if self.override_gravity {
            override_gravity(context, id, self.car_body).unwrap_or_else(|e| panic!("{e}"));
        }

        draw_wheels(context, id, self.car_body);
    }

    fn save_input_state(&self, _: &SampleContext, stream: &mut StateRecorder) -> IoResult<()> {
        for value in [self.forward, self.previous_forward, self.right, self.brake, self.hand_brake] {
            value.save_binary_state(stream)?;
        }
        Ok(())
    }

    fn restore_input_state(&mut self, _: &SampleContext, stream: &mut StateRecorder) -> IoResult<()> {
        let values =
            [&mut self.forward, &mut self.previous_forward, &mut self.right, &mut self.brake, &mut self.hand_brake];
        for value in values {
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
        // C++ reads the settings without a restart in each step. The others need its button "Accept", here they restart
        // the sample at once
        let mut add = |name: &str, value| {
            let live = ["Collision Mode", "Limited Slip Differentials", "Override Gravity", "Max Engine Torque"];
            let restart = !live.contains(&name) && name != "Clutch Strength";
            settings.push(Setting { name: name.into(), value, restart });
        };
        let slider = |value, min, max, step| Value::Float { value, min, max, step };
        add("Initial Roll Angle", slider(&mut self.initial_roll_angle, 0.0, 90.0, 1.0));
        add("Max Roll Angle", slider(&mut self.max_roll_angle, 0.0, 90.0, 1.0));
        add("Max Steering Angle", slider(&mut self.max_steering_angle, 0.0, 90.0, 1.0));
        let names = &["Ray", "Cast Sphere", "Cast Cylinder"];
        add("Collision Mode", Value::Choice { value: &mut self.collision_mode, names });
        add("4 Wheel Drive", Value::Bool(&mut self.four_wheel_drive));
        add("Anti Rollbars", Value::Bool(&mut self.anti_rollbar));
        add("Limited Slip Differentials", Value::Bool(&mut self.limited_slip_differentials));
        add("Override Gravity", Value::Bool(&mut self.override_gravity));
        add("Max Engine Torque", slider(&mut self.max_engine_torque, 100.0, 2000.0, 10.0));
        add("Clutch Strength", slider(&mut self.clutch_strength, 1.0, 40.0, 1.0));
        self.front.settings("Front", &mut settings);
        self.rear.settings("Rear", &mut settings);
        settings
    }
}
