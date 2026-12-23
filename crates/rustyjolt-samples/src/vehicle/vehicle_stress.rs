// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::vehicle_test::{add_vehicle, draw_wheels};
use crate::{Error, InputParams, Key, PreUpdateParams, Sample, SampleContext, layers};
use rustyjolt_math::{Quat, RVec3, Real, Vec3, degrees_to_radians};
use rustyjolt_physics::*;
use rustyjolt_stream::{BinaryState, StreamIn};
use std::io::Result as IoResult;
use std::sync::Arc;

/// Simulates a large number of vehicles to test performance.
#[derive(Default)]
pub struct VehicleStressTest {
    /// The vehicle constraints and their bodies
    vehicles: Vec<(ConstraintId, BodyID)>,

    // Player input
    forward: f32,
    right: f32,
    hand_brake: f32,
}

impl Sample for VehicleStressTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        context.create_mesh_terrain()?;

        // Create walls so the vehicles don't fall off
        for (half_extent, x, z) in [
            (Vec3::new(50.0, 5.0, 0.5), 0.0, -50.0),
            (Vec3::new(50.0, 5.0, 0.5), 0.0, 50.0),
            (Vec3::new(0.5, 5.0, 50.0), -50.0, 0.0),
            (Vec3::new(0.5, 5.0, 50.0), 50.0, 0.0),
        ] {
            let shape = BoxShape::new(half_extent, DEFAULT_CONVEX_RADIUS, None)?;
            let (position, motion) = (RVec3::new(x, 0.0, z), EMotionType::Static);
            let settings = BodyCreationSettings::new(shape, position, Quat::identity(), motion, layers::NON_MOVING);
            context.body_interface().create_and_add_body(&settings, EActivation::DontActivate)?;
        }

        const WHEEL_RADIUS: f32 = 0.3;
        const WHEEL_WIDTH: f32 = 0.1;
        const HALF_VEHICLE_LENGTH: f32 = 2.0;
        const HALF_VEHICLE_WIDTH: f32 = 0.9;
        const HALF_VEHICLE_HEIGHT: f32 = 0.2;
        let max_steering_angle = degrees_to_radians(30.0);

        // Create vehicle body
        let half_extent = Vec3::new(HALF_VEHICLE_WIDTH, HALF_VEHICLE_HEIGHT, HALF_VEHICLE_LENGTH);
        let car_shape = BoxShape::new(half_extent, DEFAULT_CONVEX_RADIUS, None)?;
        let (rotation, motion, layer) = (Quat::identity(), EMotionType::Dynamic, layers::MOVING);
        let mut car_body_settings = BodyCreationSettings::new(car_shape, RVec3::zero(), rotation, motion, layer);
        car_body_settings.override_mass_properties = EOverrideMassProperties::CalculateInertia;
        car_body_settings.mass_properties_override.mass = 1500.0;

        // Create vehicle constraint
        let mut vehicle = VehicleConstraintSettings::default();

        // Wheels: left front, right front, left rear and right rear
        let (front, rear) = (HALF_VEHICLE_LENGTH - 2.0 * WHEEL_RADIUS, -HALF_VEHICLE_LENGTH + 2.0 * WHEEL_RADIUS);
        for (x, z) in [
            (HALF_VEHICLE_WIDTH, front),
            (-HALF_VEHICLE_WIDTH, front),
            (HALF_VEHICLE_WIDTH, rear),
            (-HALF_VEHICLE_WIDTH, rear),
        ] {
            let mut w = WheelSettingsWV::default();
            w.base.position = Vec3::new(x, -0.9 * HALF_VEHICLE_HEIGHT, z);
            let is_front = z > 0.0;
            w.max_steer_angle = if is_front { max_steering_angle } else { 0.0 };
            if is_front {
                w.max_hand_brake_torque = 0.0; // Front wheel doesn't have hand brake
            }
            w.base.radius = WHEEL_RADIUS;
            w.base.width = WHEEL_WIDTH;
            vehicle.wheels.push(Some(Arc::new(w)));
        }

        // Controller
        let mut controller = WheeledVehicleControllerSettings::default();
        vehicle.max_pitch_roll_angle = degrees_to_radians(60.0);

        // Differential
        controller.differentials =
            vec![VehicleDifferentialSettings { left_wheel: 0, right_wheel: 1, ..Default::default() }];
        vehicle.controller = Some(Arc::new(controller));

        for x in 0..15 {
            for y in 0..15 {
                // Create body
                car_body_settings.position =
                    RVec3::new(Real::from(-28.0 + x as f32 * 4.0), 2.0, Real::from(-35.0 + y as f32 * 5.0));
                let car_body =
                    context.body_interface().create_and_add_body(&car_body_settings, EActivation::Activate)?;

                // Create constraint
                let (up, max_slope_angle) = (Vec3::axis_y(), degrees_to_radians(80.0));
                let id = add_vehicle(context, car_body, &vehicle, |c| {
                    // Only test collision every other step to speed up simulation
                    c.set_num_steps_between_collision_test_active(2);
                    // Disable collision testing when inactive
                    c.set_num_steps_between_collision_test_inactive(0);

                    // Set the collision tester
                    let tester = VehicleCollisionTesterRay::new(layers::MOVING, up, max_slope_angle);
                    c.set_vehicle_collision_tester(Arc::new(tester));
                })?;
                self.vehicles.push((id, car_body));
            }
        }
        Ok(())
    }

    fn process_input(&mut self, _: &mut SampleContext, params: &InputParams) {
        let pressed = |key| params.keyboard.is_key_pressed(key);

        // Determine acceleration and brake
        self.forward = 0.0;
        if pressed(Key::Up) {
            self.forward = 1.0;
        } else if pressed(Key::Down) {
            self.forward = -1.0;
        }

        // Steering
        self.right = 0.0;
        if pressed(Key::Left) {
            self.right = -1.0;
        } else if pressed(Key::Right) {
            self.right = 1.0;
        }

        // Hand brake will cancel gas pedal
        self.hand_brake = 0.0;
        if pressed(Key::Z) {
            self.forward = 0.0;
            self.hand_brake = 1.0;
        }
    }

    fn pre_physics_update(&mut self, context: &mut SampleContext, _params: &PreUpdateParams) {
        for &(id, body) in &self.vehicles {
            // On user input, assure that the car is active
            if self.right != 0.0 || self.forward != 0.0 {
                context.body_interface().activate_body(body);
            }

            // Pass the input on to the constraint
            context.system.with_constraint_as(id, |c: &mut VehicleConstraint| {
                if let Some(controller) = c.get_controller_as_mut::<WheeledVehicleController>() {
                    controller.set_driver_input(self.forward, self.right, 0.0, self.hand_brake);
                }
            });

            draw_wheels(context, id, body);
        }
    }

    fn save_input_state(&self, _: &SampleContext, stream: &mut StateRecorder) -> IoResult<()> {
        for value in [self.forward, self.right, self.hand_brake] {
            value.save_binary_state(stream)?;
        }
        Ok(())
    }

    fn restore_input_state(&mut self, _: &SampleContext, stream: &mut StateRecorder) -> IoResult<()> {
        for value in [&mut self.forward, &mut self.right, &mut self.hand_brake] {
            value.restore_binary_state(&mut StreamIn::without_factory(stream))?;
        }
        Ok(())
    }
}
