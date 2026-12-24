// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Goldens of the vehicle constraint.

use rustyjolt_math::{Quat, RMat44, RVec3, Real, Vec3};
use rustyjolt_physics::*;
use rustyjolt_stream::*;
use rustyjolt_testkit::{Golden, In, Out};
use std::sync::Arc;

/// A controller with one value in its settings and no function, as in `PhysVehicle.cpp`.
#[derive(Default)]
struct GoldenSettings {
    value: f32,
}

rtti!(GoldenSettings, "GoldenVehicleControllerSettings": dyn VehicleControllerSettings { "mValue": value });

impl VehicleControllerSettings for GoldenSettings {
    fn construct_controller(
        &self,
        _wheels: &[Arc<dyn WheelSettings>],
    ) -> Result<Box<dyn VehicleController>, VehicleError> {
        Ok(Box::new(Controller(self.value)))
    }

    fn save_binary_state(&self, stream: &mut dyn std::io::Write) -> std::io::Result<()> {
        self.get_rtti().get_hash().save_binary_state(stream)?;
        self.value.save_binary_state(stream)
    }

    fn restore_binary_state(&mut self, stream: &mut StreamIn) -> std::io::Result<()> {
        self.value.restore_binary_state(stream)
    }
}

struct Controller(f32);

impl VehicleController for Controller {
    fn get_settings(&self, _vehicle: &Vehicle) -> Arc<dyn VehicleControllerSettings> {
        Arc::new(GoldenSettings { value: self.0 })
    }

    fn allow_sleep(&self) -> bool {
        true
    }

    fn pre_collide(&mut self, _: &mut Vehicle, _: &StepListenerContext, _: f32) {}

    fn post_collide(&mut self, _: &mut Vehicle, _: &StepListenerContext, _: f32) {}

    fn solve_longitudinal_and_lateral_constraints(&mut self, _: &mut Vehicle, _: Bodies, _: f32) -> bool {
        false
    }

    fn save_state(&self, stream: &mut StateRecorder) -> std::io::Result<()> {
        self.0.save_binary_state(stream)
    }

    fn restore_state(&mut self, stream: &mut StateRecorder) -> std::io::Result<()> {
        self.0.restore_binary_state(&mut StreamIn::without_factory(stream))
    }
}

/// The number of bytes, then the bytes, padded to 4.
fn bytes(o: &mut Out, mut bytes: Vec<u8>) {
    o.u32(bytes.len() as u32);
    bytes.resize(bytes.len().next_multiple_of(4), 0);
    bytes.as_chunks::<4>().0.iter().for_each(|c| o.u32(u32::from_le_bytes([c[0], c[1], c[2], c[3]])));
}

fn binary(settings: &dyn ConstraintSettings) -> Vec<u8> {
    let mut bytes = Vec::new();
    settings.save_binary_state(&mut bytes).unwrap();
    bytes
}

fn vec3(i: &mut In) -> Vec3 {
    let [x, y, z] = i.f32s();
    Vec3::new(x, y, z)
}

fn push(o: &mut Out, v: Vec3) {
    o.f32s(&[v.get_x(), v.get_y(), v.get_z()]);
}

fn wheel(i: &mut In) -> WheelSettingsBase {
    let (position, suspension_force_point) = (vec3(i), vec3(i));
    let (suspension_direction, steering_axis) = (vec3(i), vec3(i));
    let (wheel_up, wheel_forward) = (vec3(i), vec3(i));
    let suspension_min_length = i.f32();
    let suspension_max_length = suspension_min_length + i.f32();
    let suspension_preload_length = i.f32();
    let mode = [
        ESpringMode::FrequencyAndDamping,
        ESpringMode::StiffnessAndDamping,
        ESpringMode::MassNormalizedStiffnessAndDamping,
    ][i.i32() as usize];
    WheelSettingsBase {
        position,
        suspension_force_point,
        suspension_direction,
        steering_axis,
        wheel_up,
        wheel_forward,
        suspension_min_length,
        suspension_max_length,
        suspension_preload_length,
        suspension_spring: SpringSettings::new(mode, i.f32(), i.f32()),
        radius: i.f32(),
        width: i.f32(),
        enable_suspension_force_point: i.i32() != 0,
    }
}

fn shared(wheel: WheelSettingsBase) -> Option<Arc<dyn WheelSettings>> {
    Some(Arc::new(wheel))
}

fn settings(i: &mut In, o: &mut Out) {
    let base = ConstraintSettingsBase {
        enabled: i.i32() != 0,
        constraint_priority: i.u32(),
        num_velocity_steps_override: i.u32(),
        num_position_steps_override: i.u32(),
        draw_constraint_size: i.f32(),
        user_data: i.u32().into(),
    };
    let mut s = VehicleConstraintSettings { base, up: vec3(i), forward: vec3(i), ..Default::default() };
    s.max_pitch_roll_angle = i.f32();
    s.wheels = (0..i.i32()).map(|_| shared(wheel(i))).collect();
    s.anti_roll_bars = (0..i.i32())
        .map(|_| VehicleAntiRollBar { left_wheel: i.i32(), right_wheel: i.i32(), stiffness: i.f32() })
        .collect();
    s.controller = Some(Arc::new(GoldenSettings { value: i.f32() }));

    // The text, which is read back
    let mut factory = Factory::default();
    for class in [VehicleConstraintSettings::RTTI, WheelSettingsBase::RTTI, GoldenSettings::RTTI] {
        assert!(factory.register(class));
    }
    let (mut text, mut again) = (Vec::new(), Vec::new());
    write_object(&s, EStreamType::Text, &mut text).unwrap();
    let read = read_object::<VehicleConstraintSettings>(&text, &factory).unwrap();
    write_object(&*read, EStreamType::Text, &mut again).unwrap();
    assert_eq!(text, again);
    bytes(o, text);

    let saved = binary(&s);
    bytes(o, saved.clone());

    // C++ cannot restore wheels, we can
    let mut stream = &saved[..];
    let restored = restore_constraint_settings(&mut StreamIn::new(&mut stream, &factory)).unwrap();
    // The binary state has no user data, as in C++
    assert_eq!(binary(&*restored), saved);
}

fn matrix(o: &mut Out, m: rustyjolt_math::Mat44) {
    (0..4).for_each(|c| {
        let column = m.get_column4(c);
        o.f32s(&[column.get_x(), column.get_y(), column.get_z(), column.get_w()]);
    });
}

#[cfg(not(feature = "double-precision"))]
fn world_matrix(o: &mut Out, m: RMat44) {
    matrix(o, m);
}

#[cfg(feature = "double-precision")]
fn world_matrix(o: &mut Out, m: RMat44) {
    (0..3).for_each(|c| {
        let column = m.get_column4(c);
        o.f32s(&[column.get_x(), column.get_y(), column.get_z(), column.get_w()]);
    });
    let t = m.get_translation();
    o.f64s(&[t.get_x(), t.get_y(), t.get_z()]);
}

struct OneLayer;

impl BroadPhaseLayerInterface for OneLayer {
    fn get_num_broad_phase_layers(&self) -> u32 {
        1
    }

    fn get_broad_phase_layer(&self, _: ObjectLayer) -> BroadPhaseLayer {
        BroadPhaseLayer(0)
    }
}

fn wheel_basis(i: &mut In, o: &mut Out) {
    let system = PhysicsSystem::new(PhysicsSystemSettings {
        max_bodies: 1024,
        num_body_mutexes: 0,
        max_body_pairs: 0,
        max_contact_constraints: 0,
        broad_phase_layer_interface: Arc::new(OneLayer),
        object_vs_broad_phase_layer_filter: Arc::new(()),
        object_layer_pair_filter: Arc::new(()),
    })
    .unwrap();
    let id = BodyID::new(i.u32());
    let position = vec3(i);
    let position = RVec3::new(position.get_x() as Real, position.get_y() as Real, position.get_z() as Real);
    let [x, y, z, w] = i.f32s();
    let shape = SphereShape::new(1.0, None).unwrap();
    let rotation = Quat::new(x, y, z, w);
    let body_settings = BodyCreationSettings::new(shape, position, rotation, EMotionType::Dynamic, ObjectLayer(0));
    system.get_body_interface().create_body_with_id(id, &body_settings).unwrap();

    let mut s = VehicleConstraintSettings { wheels: vec![shared(wheel(i)), shared(wheel(i))], ..Default::default() };
    (s.up, s.forward) = (vec3(i), vec3(i));
    s.max_pitch_roll_angle = i.f32();
    s.controller = Some(Arc::new(GoldenSettings { value: i.f32() }));
    let lock = system.get_body_lock_interface().read(id).unwrap();
    let mut vehicle = VehicleConstraint::new(lock.body(), &s).unwrap();
    o.f32(vehicle.get_max_pitch_roll_angle());
    for w in 0..2 {
        let wheel = &mut vehicle.get_wheels_mut()[w as usize];
        wheel.set_steer_angle(i.f32());
        wheel.set_rotation_angle(i.f32());
        let (right, up) = (vec3(i), vec3(i));
        vehicle.get_wheel_local_basis(w).into_iter().for_each(|v| push(o, v));
        o.f32(vehicle.get_wheels()[w as usize].get_suspension_length());
        matrix(o, vehicle.get_wheel_local_transform(w, right, up));
        world_matrix(o, vehicle.get_wheel_world_transform(w, right, up, lock.body()));
    }
    let mut state = StateRecorder::default();
    vehicle.save_state(&mut state).unwrap();
    bytes(o, state.get_data().to_vec());
    bytes(o, binary(&*vehicle.get_constraint_settings().unwrap()));
    drop(lock);
    system.get_body_interface().set_friction(id, i.f32());
    let [mut longitudinal, mut lateral] = i.f32s();
    let lock = system.get_body_lock_interface().read(id).unwrap();
    vehicle.combine_friction(0, &mut longitudinal, &mut lateral, lock.body(), SubShapeID::default());
    o.f32s(&[longitudinal, lateral]);
}

#[test]
fn vehicle_settings() {
    Golden::load("phys.vehicle_settings").check("bytes", settings);
}

#[test]
fn vehicle_wheel_basis() {
    Golden::load("phys.vehicle_wheel_basis").check("wheel", wheel_basis);
}
