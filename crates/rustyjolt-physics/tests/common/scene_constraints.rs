// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The commands of a scene for constraints, as `oracle/src/SceneConstraints.h`.

mod path_scene;

use super::Line;
use rustyjolt_math::{Quat, RVec3, Vec3};
use rustyjolt_physics::*;
use rustyjolt_stream::*;
use std::any::Any;
use std::sync::Arc;

const AXES: [Vec3; 3] = [Vec3::axis_x(), Vec3::axis_y(), Vec3::axis_z()];

#[derive(Default)]
pub struct SceneConstraints {
    ids: Vec<ConstraintId>,
    saved: StateRecorder,
}

impl SceneConstraints {
    /// Executes a line. False when it is another command.
    pub fn execute(&mut self, system: &PhysicsSystem, bodies: &[BodyID], line: &mut Line) -> bool {
        let mut words = Line(line.0.clone());
        match words.word() {
            "constraint" => {
                let class = words.word();
                let ids = [(); 2].map(|()| match words.word() {
                    "world" => BodyID::INVALID,
                    body => bodies[body.parse::<usize>().unwrap()],
                });
                self.add(system, ids, &*settings(class, None, &mut words));
            }
            "chain" => {
                let (class, first, count) = (words.word(), words.get::<usize>(), words.get::<usize>());
                let options = std::mem::take(&mut words.0);
                for pair in bodies[first..=first + count].windows(2) {
                    let ids = [pair[0], pair[1]];
                    let [p1, p2] = ids.map(|id| system.get_body_interface().get_center_of_mass_position(id));
                    words = Line(options.clone());
                    self.add(system, ids, &*settings(class, Some((p1 + p2) * 0.5), &mut words));
                }
            }
            "gear_references" => {
                let [id, a, b] = [(); 3].map(|()| self.ids[words.get::<usize>()]);
                let hinge = |id| system.with_constraint_as(id, |c: &mut HingeConstraint| c.get_reference()).unwrap();
                let slider = |id| system.with_constraint_as(id, |c: &mut SliderConstraint| c.get_reference()).unwrap();
                match system.with_constraint(id, |c| c.get_sub_type()).unwrap() {
                    EConstraintSubType::Gear => {
                        let (a, b) = (hinge(a), hinge(b));
                        system.with_constraint_as(id, |c: &mut GearConstraint| c.set_constraints(a, b))
                    }
                    _ => {
                        let (a, b) = (hinge(a), slider(b));
                        system.with_constraint_as(id, |c: &mut RackAndPinionConstraint| c.set_constraints(a, b))
                    }
                }
                .unwrap();
            }
            "remove_constraint" => {
                system.remove_constraint(self.ids[words.get::<usize>()]).unwrap();
            }
            "save" => {
                self.saved.clear();
                system.save_state(&mut self.saved, EStateRecorderState::ALL, None).unwrap();
            }
            "restore" => {
                self.saved.rewind();
                system.restore_state(&mut self.saved, None).unwrap();
            }
            command @ ("enable" | "motor" | "orientation" | "constraint_limits" | "friction" | "spring") => {
                let id = self.ids[words.get::<usize>()];
                system.with_constraint(id, |constraint| change(command, constraint, &mut words)).unwrap();
            }
            _ => return false,
        }
        *line = words;
        true
    }

    fn add(&mut self, system: &PhysicsSystem, [id1, id2]: [BodyID; 2], settings: &dyn TwoBodyConstraintSettings) {
        let constraint = system.get_body_interface().create_constraint(settings, id1, id2).unwrap();
        self.ids.push(system.add_constraint(constraint));
    }
}

/// Reads settings from an ObjectStream file with only the attributes of the line; the others keep their defaults.
fn settings(class: &str, middle: Option<RVec3>, line: &mut Line) -> Arc<dyn TwoBodyConstraintSettings> {
    let path = (class == "Path").then(|| path_scene::path(line));
    let mut factory = Factory::default();
    for rtti in [
        PointConstraintSettings::RTTI,
        FixedConstraintSettings::RTTI,
        DistanceConstraintSettings::RTTI,
        ConeConstraintSettings::RTTI,
        HingeConstraintSettings::RTTI,
        SliderConstraintSettings::RTTI,
        SwingTwistConstraintSettings::RTTI,
        SixDOFConstraintSettings::RTTI,
        PathConstraintSettings::RTTI,
        PulleyConstraintSettings::RTTI,
        GearConstraintSettings::RTTI,
        RackAndPinionConstraintSettings::RTTI,
    ] {
        assert!(factory.register(rtti));
    }
    let class = format!("{class}ConstraintSettings");
    let mut text = Vec::new();
    let default = factory.find(&class).expect("unknown constraint").create.unwrap()();
    write_object(&*default, EStreamType::Text, &mut text).unwrap();
    let text = String::from_utf8(text).unwrap().replace('\r', "");
    // The version, the attributes of the class, those of the classes in it, and the object
    let sections: Vec<&str> = text.split("\n\n").collect();
    let (mut count, mut types, mut values) = (0, String::new(), String::new());
    let mut add = |name: &str, value: &str| {
        let attribute = sections[1].lines().find(|line| line.trim_start().starts_with(&format!("{name} ")));
        types += &format!("{}\n", attribute.unwrap_or_else(|| panic!("unknown attribute {name}")));
        values += &format!("{value}\n");
        count += 1;
    };
    if let Some(middle) = middle {
        let name = if sections[1].contains(" mPoint1 ") { "mPoint" } else { "mPosition" };
        for i in 1..=2 {
            add(&format!("{name}{i}"), &format!("{} {} {}", middle[0], middle[1], middle[2]));
        }
    }
    while let Some(name) = line.0.next() {
        let is_value = |word: &&String| !word.starts_with('m');
        let length = line.0.as_slice().iter().take_while(is_value).count();
        add(name, &line.0.by_ref().take(length).cloned().collect::<Vec<_>>().join(" "));
    }
    let others = sections[2..sections.len() - 1].join("\n\n");
    let text = format!("TOS 1.00\n\ndeclare {class} {count}\n{types}\n{others}\n\nobject {class} 00000001\n{values}");
    let mut settings = read_object::<dyn TwoBodyConstraintSettings>(text.as_bytes(), &factory).unwrap();
    if let Some(path) = path {
        let settings: &mut dyn Any = Arc::get_mut(&mut settings).unwrap();
        settings.downcast_mut::<PathConstraintSettings>().unwrap().path = Some(path);
    }
    settings
}

fn cast<C: Constraint>(constraint: &mut dyn Constraint) -> &mut C {
    (constraint as &mut dyn Any).downcast_mut().unwrap()
}

fn changed(mut v: Vec3, component: usize, value: f32) -> Vec3 {
    v.set_component(component, value);
    v
}

/// A command that changes one constraint.
fn change(command: &str, constraint: &mut dyn Constraint, line: &mut Line) {
    use EConstraintSubType::*;
    if command == "enable" {
        constraint.base_mut().enabled = line.get::<u32>() != 0;
        return;
    }
    let sub_type = constraint.get_sub_type();
    if command == "orientation" {
        return match sub_type {
            SwingTwist => cast::<SwingTwistConstraint>(constraint).set_target_orientation_cs(line.quat()),
            SixDOF => cast::<SixDOFConstraint>(constraint).set_target_orientation_cs(line.quat()),
            _ => panic!("no orientation"),
        };
    }
    let axis = line.get::<usize>();
    match (command, sub_type) {
        ("motor", _) => {
            const STATES: [EMotorState; 4] =
                [EMotorState::Off, EMotorState::Velocity, EMotorState::Position, EMotorState::PositionAndVelocity];
            let (state, velocity, position) = (STATES[line.get::<usize>()], line.get(), line.get());
            let rotation = Quat::rotation(AXES[axis % 3], position);
            match sub_type {
                Hinge => {
                    let c = cast::<HingeConstraint>(constraint);
                    c.set_motor_state(state);
                    c.set_target_angular_velocity(velocity);
                    c.set_target_angle(position);
                }
                Slider => {
                    let c = cast::<SliderConstraint>(constraint);
                    c.set_motor_state(state);
                    c.set_target_velocity(velocity);
                    c.set_target_position(position);
                }
                Path => {
                    let c = cast::<PathConstraint>(constraint);
                    c.set_position_motor_state(state);
                    c.set_target_velocity(velocity);
                    c.set_target_path_fraction(position);
                }
                SwingTwist => {
                    let c = cast::<SwingTwistConstraint>(constraint);
                    if axis == 0 {
                        c.set_twist_motor_state(state);
                    } else {
                        c.set_swing_motor_state(state);
                    }
                    c.set_target_angular_velocity_cs(changed(c.get_target_angular_velocity_cs(), axis, velocity));
                    c.set_target_orientation_cs(rotation);
                }
                SixDOF => {
                    let c = cast::<SixDOFConstraint>(constraint);
                    c.set_motor_state(EAxis::ALL[axis], state);
                    if axis < 3 {
                        c.set_target_velocity_cs(changed(c.get_target_velocity_cs(), axis, velocity));
                        c.set_target_position_cs(changed(c.get_target_position_cs(), axis, position));
                    } else {
                        let velocity = changed(c.get_target_angular_velocity_cs(), axis - 3, velocity);
                        c.set_target_angular_velocity_cs(velocity);
                        c.set_target_orientation_cs(rotation);
                    }
                }
                _ => panic!("no motor"),
            }
        }
        ("constraint_limits", _) => {
            let (min, max) = (line.get(), line.get());
            match sub_type {
                Distance => cast::<DistanceConstraint>(constraint).set_distance(min, max),
                Pulley => cast::<PulleyConstraint>(constraint).set_length(min, max),
                Cone => cast::<ConeConstraint>(constraint).set_half_cone_angle(max),
                Hinge => cast::<HingeConstraint>(constraint).set_limits(min, max),
                Slider => cast::<SliderConstraint>(constraint).set_limits(min, max),
                SwingTwist => {
                    let c = cast::<SwingTwistConstraint>(constraint);
                    match axis {
                        0 => {
                            c.set_twist_min_angle(min);
                            c.set_twist_max_angle(max);
                        }
                        1 => c.set_normal_half_cone_angle(max),
                        _ => c.set_plane_half_cone_angle(max),
                    }
                }
                SixDOF => {
                    let c = cast::<SixDOFConstraint>(constraint);
                    if axis < 3 {
                        let min = changed(c.get_translation_limits_min(), axis, min);
                        c.set_translation_limits(min, changed(c.get_translation_limits_max(), axis, max));
                    } else {
                        let min = changed(c.get_rotation_limits_min(), axis - 3, min);
                        c.set_rotation_limits(min, changed(c.get_rotation_limits_max(), axis - 3, max));
                    }
                }
                _ => panic!("no limits"),
            }
        }
        ("friction", Hinge) => cast::<HingeConstraint>(constraint).set_max_friction_torque(line.get()),
        ("friction", Slider) => cast::<SliderConstraint>(constraint).set_max_friction_force(line.get()),
        ("friction", SwingTwist) => cast::<SwingTwistConstraint>(constraint).set_max_friction_torque(line.get()),
        ("friction", SixDOF) => cast::<SixDOFConstraint>(constraint).set_max_friction(EAxis::ALL[axis], line.get()),
        ("friction", Path) => cast::<PathConstraint>(constraint).set_max_friction_force(line.get()),
        ("spring", _) => {
            const MODES: [ESpringMode; 3] = [
                ESpringMode::FrequencyAndDamping,
                ESpringMode::StiffnessAndDamping,
                ESpringMode::MassNormalizedStiffnessAndDamping,
            ];
            let spring = SpringSettings::new(MODES[line.get::<usize>()], line.get(), line.get());
            match sub_type {
                Distance => cast::<DistanceConstraint>(constraint).set_limits_spring_settings(spring),
                Hinge => cast::<HingeConstraint>(constraint).set_limits_spring_settings(spring),
                Slider => cast::<SliderConstraint>(constraint).set_limits_spring_settings(spring),
                SixDOF => cast::<SixDOFConstraint>(constraint).set_limits_spring_settings(EAxis::ALL[axis], spring),
                _ => panic!("no spring"),
            }
        }
        _ => panic!("no {command} for {sub_type:?}"),
    }
}
