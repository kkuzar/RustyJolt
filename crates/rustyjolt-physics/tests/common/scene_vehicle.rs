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
//!   `motorcycle` or `tracked`. Options: `ray layer`, `sphere layer radius`, `cylinder layer fraction` (the collision
//!   tester), `vehicle_up x y z`, `vehicle_forward x y z`, `max_pitch_roll angle`, `every active inactive`.
//! - `vehicle_input v words...`: the input of the controller of vehicle `v`, numbers from 0 in order of `vehicle`.
//! - `vehicle_gravity v x y z`, `vehicle_gravity v reset`.
//! - `remove_vehicle v`: removes the listener and the constraint.

use super::{Line, SceneGroup};
use super::{
    scene_vehicle_motorcycle as motorcycle, scene_vehicle_tracked as tracked, scene_vehicle_wheeled as wheeled,
};
use rustyjolt_math::{Vec3, Vec4};
use rustyjolt_physics::*;
use std::sync::Arc;

/// What the command `wheel` has: the common settings and the words for the controller.
pub(super) struct SceneWheel {
    pub base: WheelSettingsBase,
    pub words: Vec<String>,
}

#[derive(Default)]
pub struct Group {
    wheels: Vec<SceneWheel>,
    anti_roll_bars: VehicleAntiRollBars,
    lines: Vec<Vec<String>>,
    /// The constraint, its listener and the class of its controller.
    vehicles: Vec<(ConstraintId, Arc<dyn PhysicsStepListener>, String)>,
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
                let (id, _, kind) = &self.vehicles[line.get::<usize>()];
                system.with_constraint_as(*id, |vehicle: &mut VehicleConstraint| match kind.as_str() {
                    "wheeled" => wheeled::input(vehicle, line),
                    "motorcycle" => motorcycle::input(vehicle, line),
                    "tracked" => tracked::input(vehicle, line),
                    _ => free_input(vehicle, line),
                });
            }
            "vehicle_gravity" => {
                let id = self.vehicles[line.get::<usize>()].0;
                let mut rest = Line(line.0.clone());
                if rest.word() == "reset" {
                    line.word();
                    let body = system.with_constraint_as(id, |v: &mut VehicleConstraint| v.get_vehicle_body()).unwrap();
                    let lock = system.get_body_lock_interface().write(body).unwrap();
                    system.with_constraint_as(id, |v: &mut VehicleConstraint| {
                        v.reset_gravity_override(lock.body().as_step());
                    });
                } else {
                    let gravity = line.vec3();
                    system.with_constraint_as(id, |v: &mut VehicleConstraint| v.override_gravity(gravity));
                }
            }
            "remove_vehicle" => {
                let (id, listener, _) = &self.vehicles[line.get::<usize>()];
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
            wheels,
            anti_roll_bars: std::mem::take(&mut self.anti_roll_bars),
            controller: Some(controller),
            ..Default::default()
        };
        let mut tester = None;
        let mut every = [1, 1];
        while let Some(word) = line.0.next() {
            match word.as_str() {
                "ray" | "sphere" | "cylinder" => tester = Some(collision_tester(word, line)),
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
        self.vehicles.push((id, listener, kind));
    }
}

fn collision_tester(_kind: &str, _line: &mut Line) -> Arc<dyn VehicleCollisionTester> {
    todo!("J7, with the testers of J8")
}

fn free_settings(
    _wheels: &[SceneWheel],
    _lines: &[Vec<String>],
) -> (Vec<Arc<dyn WheelSettings>>, Arc<dyn VehicleControllerSettings>) {
    todo!("J7")
}

fn free_input(_vehicle: &mut VehicleConstraint, _line: &mut Line) {
    todo!("J7")
}
