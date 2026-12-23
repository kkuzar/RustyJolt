// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The scene commands of vehicles, as `oracle/src/SceneVehicle.h`, which has the free controller too.
//!
//! - `wheel x y z [options] [-- words]`: a wheel of the next vehicle. Options: `direction x y z`, `steering_axis x y z`,
//!   `up x y z`, `forward x y z`, `force_point x y z`, `suspension min max preload`, `radius r`, `width w`,
//!   `frequency f damping`, `stiffness k c`, `mass_stiffness k c`. The controller reads the words after `--`.
//! - `anti_roll left right stiffness`: a bar of the next vehicle.
//! - `controller words...`: a line for the controller of the next vehicle.
//! - `vehicle body kind [options]`: makes a vehicle of the wheels, bars and lines above. `kind`: `free`, `wheeled`,
//!   `motorcycle` or `tracked`. Options: `ray layer`, `own_ray layer` (which also sees the own body), `sphere layer radius`, `cylinder layer fraction` (the collision
//!   tester), `vehicle_up x y z`, `vehicle_forward x y z`, `max_pitch_roll angle`, `every active inactive`.
//! - `vehicle_input v words...`: the input of the controller of vehicle `v`, numbers from 0 in order of `vehicle`.
//! - `vehicle_gravity v x y z`, `vehicle_gravity v reset`.
//! - `remove_vehicle v`: removes the listener and the constraint.

use super::{Line, SceneGroup};
use super::{
    scene_vehicle_motorcycle as motorcycle, scene_vehicle_tracked as tracked, scene_vehicle_wheeled as wheeled,
};
use rustyjolt_math::{JPH_PI, Vec3, degrees_to_radians};
use rustyjolt_physics::*;
use rustyjolt_stream::{BinaryState, SerializableObject, StreamIn, rtti};
use std::io::Write;
use std::sync::Arc;

/// What the command `wheel` has: the common settings and the words for the controller.
pub(super) struct SceneWheel {
    pub base: WheelSettingsBase,
    #[allow(dead_code)] // The free controller has no own words
    pub words: Vec<String>,
}

#[derive(Default)]
pub struct Group {
    wheels: Vec<SceneWheel>,
    anti_roll_bars: VehicleAntiRollBars,
    lines: Vec<Vec<String>>,
    /// The constraint, its listener, the class of its controller and the body.
    vehicles: Vec<(ConstraintId, Arc<dyn PhysicsStepListener>, String, BodyID)>,
}

impl SceneGroup for Group {
    fn execute(&mut self, command: &str, system: &PhysicsSystem, bodies: &mut Vec<BodyID>, line: &mut Line) -> bool {
        match command {
            "wheel" => self.wheels.push(wheel(line)),
            "anti_roll" => self.anti_roll_bars.push(VehicleAntiRollBar {
                left_wheel: line.get(),
                right_wheel: line.get(),
                stiffness: line.get(),
            }),
            "controller" => self.lines.push(line.0.by_ref().cloned().collect()),
            "vehicle" => self.add_vehicle(system, bodies, line),
            "vehicle_input" => {
                let (id, _, kind, _) = &self.vehicles[line.get::<usize>()];
                let found = system.with_constraint_as(*id, |vehicle: &mut VehicleConstraint| match kind.as_str() {
                    "wheeled" => wheeled::input(vehicle, line),
                    "motorcycle" => motorcycle::input(vehicle, line),
                    "tracked" => tracked::input(vehicle, line),
                    _ => free_input(vehicle, line),
                });
                // C++ changes a removed vehicle too, which has no effect
                if found.is_none() {
                    line.0.by_ref().for_each(drop);
                }
            }
            "vehicle_gravity" => {
                let (id, .., body) = self.vehicles[line.get::<usize>()];
                let mut rest = Line(line.0.clone());
                if rest.word() == "reset" {
                    line.word();
                    let mut lock = system.get_body_lock_interface().write(body).unwrap();
                    let found = system.with_constraint_as(id, |v: &mut VehicleConstraint| {
                        v.reset_gravity_override(lock.body().as_step());
                    });
                    // C++ resets the factor of the body of a removed vehicle too
                    if found.is_none() {
                        lock.body().as_step().set_gravity_factor(1.0);
                    }
                } else {
                    let gravity = line.vec3();
                    system.with_constraint_as(id, |v: &mut VehicleConstraint| v.override_gravity(gravity));
                }
            }
            "remove_vehicle" => {
                let (id, listener, ..) = &self.vehicles[line.get::<usize>()];
                system.remove_step_listener(listener);
                system.remove_constraint(*id);
            }
            _ => return false,
        }
        true
    }
}

fn wheel(line: &mut Line) -> SceneWheel {
    let mut base = WheelSettingsBase { position: line.vec3(), ..Default::default() };
    let mut words = Vec::new();
    while let Some(word) = line.0.next() {
        match word.as_str() {
            "direction" => base.suspension_direction = line.vec3(),
            "steering_axis" => base.steering_axis = line.vec3(),
            "up" => base.wheel_up = line.vec3(),
            "forward" => base.wheel_forward = line.vec3(),
            "force_point" => {
                base.suspension_force_point = line.vec3();
                base.enable_suspension_force_point = true;
            }
            "suspension" => {
                base.suspension_min_length = line.get();
                base.suspension_max_length = line.get();
                base.suspension_preload_length = line.get();
            }
            "radius" => base.radius = line.get(),
            "width" => base.width = line.get(),
            "frequency" | "stiffness" | "mass_stiffness" => {
                let mode = match word.as_str() {
                    "frequency" => ESpringMode::FrequencyAndDamping,
                    "stiffness" => ESpringMode::StiffnessAndDamping,
                    _ => ESpringMode::MassNormalizedStiffnessAndDamping,
                };
                base.suspension_spring = SpringSettings::new(mode, line.get(), line.get());
            }
            "--" => words.extend(line.0.by_ref().cloned()),
            _ => panic!("unknown option {word}"),
        }
    }
    SceneWheel { base, words }
}

impl Group {
    fn add_vehicle(&mut self, system: &PhysicsSystem, bodies: &[BodyID], line: &mut Line) {
        let body = bodies[line.get::<usize>()];
        let kind = line.word().to_owned();
        let (wheels, lines) = (std::mem::take(&mut self.wheels), std::mem::take(&mut self.lines));
        let (wheels, controller) = match kind.as_str() {
            "free" => free_settings(&wheels, &lines),
            "wheeled" => wheeled::settings(&wheels, &lines),
            "motorcycle" => motorcycle::settings(&wheels, &lines),
            "tracked" => tracked::settings(&wheels, &lines),
            _ => panic!("unknown controller {kind}"),
        };
        let mut settings = VehicleConstraintSettings {
            wheels: wheels.into_iter().map(Some).collect(),
            anti_roll_bars: std::mem::take(&mut self.anti_roll_bars),
            controller: Some(controller),
            ..Default::default()
        };
        let mut tester = None;
        let mut every = [1, 1];
        while let Some(word) = line.0.next() {
            match word.as_str() {
                "ray" | "own_ray" | "sphere" | "cylinder" => tester = Some(collision_tester(word, line)),
                "vehicle_up" => settings.up = line.vec3(),
                "vehicle_forward" => settings.forward = line.vec3(),
                "max_pitch_roll" => settings.max_pitch_roll_angle = line.get(),
                "every" => every = [line.get(), line.get()],
                _ => panic!("unknown option {word}"),
            }
        }
        let mut vehicle = {
            let lock = system.get_body_lock_interface().read(body).unwrap();
            VehicleConstraint::new(lock.body(), &settings).unwrap()
        };
        vehicle.set_vehicle_collision_tester(tester.expect("a vehicle needs a collision tester"));
        vehicle.set_num_steps_between_collision_test_active(every[0]);
        vehicle.set_num_steps_between_collision_test_inactive(every[1]);
        let id = system.add_constraint(Box::new(vehicle));
        let listener: Arc<dyn PhysicsStepListener> = Arc::new(VehicleStepListener(id));
        system.add_step_listener(listener.clone());
        self.vehicles.push((id, listener, kind, body));
    }
}

/// The testers have the up axis and the slope limit of the C++ defaults.
fn collision_tester(kind: &str, line: &mut Line) -> Arc<dyn VehicleCollisionTester> {
    let layer = ObjectLayer(line.get());
    match kind {
        "ray" => Arc::new(VehicleCollisionTesterRay::new(layer, Vec3::axis_y(), degrees_to_radians(80.0))),
        "own_ray" => {
            let mut tester = VehicleCollisionTesterRay::new(layer, Vec3::axis_y(), degrees_to_radians(80.0));
            tester.filters.body = Some(Arc::new(()));
            Arc::new(tester)
        }
        "sphere" => Arc::new(
            VehicleCollisionTesterCastSphere::new(layer, line.get(), Vec3::axis_y(), degrees_to_radians(80.0)).unwrap(),
        ),
        "cylinder" => Arc::new(VehicleCollisionTesterCastCylinder::new(layer, line.get()).unwrap()),
        _ => panic!("no {kind} tester"),
    }
}

/// A controller without engine, as `FreeVehicleController` in the oracle: the wheels hold the vehicle sideways and brake.
#[derive(Default)]
pub struct FreeControllerSettings;

rtti!(FreeControllerSettings, "FreeVehicleControllerSettings": dyn VehicleControllerSettings);

impl VehicleControllerSettings for FreeControllerSettings {
    fn construct_controller(
        &self,
        wheels: &[Arc<dyn WheelSettings>],
    ) -> Result<Box<dyn VehicleController>, VehicleError> {
        Ok(Box::new(FreeController { brake: 0.0, friction: vec![[0.0; 2]; wheels.len()] }))
    }

    fn save_binary_state(&self, stream: &mut dyn Write) -> std::io::Result<()> {
        self.get_rtti().get_hash().save_binary_state(stream)
    }

    fn restore_binary_state(&mut self, _stream: &mut StreamIn) -> std::io::Result<()> {
        Ok(())
    }
}

struct FreeController {
    brake: f32,
    /// The longitudinal and lateral friction of each wheel.
    friction: Vec<[f32; 2]>,
}

impl VehicleController for FreeController {
    fn get_settings(&self, _vehicle: &Vehicle) -> Arc<dyn VehicleControllerSettings> {
        Arc::new(FreeControllerSettings)
    }

    fn allow_sleep(&self) -> bool {
        true
    }

    fn pre_collide(&mut self, vehicle: &mut Vehicle, _context: &StepListenerContext, delta_time: f32) {
        for wheel in vehicle.get_wheels_mut() {
            let angle = wheel.get_rotation_angle() + wheel.get_angular_velocity() * delta_time;
            wheel.set_rotation_angle(angle % (2.0 * JPH_PI));
        }
    }

    fn post_collide(&mut self, vehicle: &mut Vehicle, context: &StepListenerContext, _delta_time: f32) {
        for (i, friction) in (0..).zip(&mut self.friction) {
            let wheel = &vehicle.get_wheels()[i as usize];
            let (id, sub_shape) = (wheel.get_contact_body_id(), wheel.get_contact_sub_shape_id());
            if let Some(body) = context.step.body(id) {
                let [mut longitudinal, mut lateral] = [1.0, 1.0];
                vehicle.combine_friction(i, &mut longitudinal, &mut lateral, body, sub_shape);
                *friction = [longitudinal, lateral];
            }
        }
    }

    fn solve_longitudinal_and_lateral_constraints(
        &mut self,
        vehicle: &mut Vehicle,
        bodies: Bodies,
        _delta_time: f32,
    ) -> bool {
        let mut impulse = false;
        let brake = self.brake;
        for (wheel, [longitudinal, lateral]) in vehicle.get_wheels_mut().iter_mut().zip(&self.friction) {
            if wheel.has_contact() {
                let max_lateral = lateral * wheel.get_suspension_lambda();
                impulse |= wheel.solve_lateral_constraint_part(bodies, -max_lateral, max_lateral);
                let max_longitudinal = brake * longitudinal * wheel.get_suspension_lambda();
                impulse |= wheel.solve_longitudinal_constraint_part(bodies, -max_longitudinal, max_longitudinal);
            }
        }
        impulse
    }

    fn save_state(&self, stream: &mut StateRecorder) -> std::io::Result<()> {
        self.brake.save_binary_state(stream)
    }

    fn restore_state(&mut self, stream: &mut StateRecorder) -> std::io::Result<()> {
        self.brake.restore_binary_state(&mut StreamIn::without_factory(stream))
    }
}

fn free_settings(
    wheels: &[SceneWheel],
    _lines: &[Vec<String>],
) -> (Vec<Arc<dyn WheelSettings>>, Arc<dyn VehicleControllerSettings>) {
    let wheels = wheels.iter().map(|wheel| Arc::new(wheel.base.clone()) as Arc<dyn WheelSettings>).collect();
    (wheels, Arc::new(FreeControllerSettings))
}

/// `angular_velocity steer brake`: the velocity of all wheels, the steering of the first two and the brake.
fn free_input(vehicle: &mut VehicleConstraint, line: &mut Line) {
    let (angular_velocity, steer, brake) = (line.get(), line.get(), line.get());
    for (i, wheel) in vehicle.get_wheels_mut().iter_mut().enumerate() {
        wheel.set_angular_velocity(angular_velocity);
        if i < 2 {
            wheel.set_steer_angle(steer);
        }
    }
    vehicle.get_controller_as_mut::<FreeController>().expect("a free controller").brake = brake;
}
