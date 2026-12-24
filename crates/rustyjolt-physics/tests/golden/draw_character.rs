// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! What `CharacterVirtual` draws. See `oracle/src/PhysDrawCharacter.cpp`.

#![cfg_attr(not(feature = "double-precision"), expect(clippy::useless_conversion))] // `Vec3` to `RVec3`

use super::draw_logger::{DrawLogger, quat};
use super::vec3;
use rustyjolt_debug::DrawSwitches;
use rustyjolt_geometry::Plane;
use rustyjolt_math::*;
use rustyjolt_physics::*;
use rustyjolt_testkit::{Golden, In, Out};
use std::sync::Arc;

fn character(i: &mut In, o: &mut Out) {
    let system = PhysicsSystem::new(PhysicsSystemSettings {
        max_bodies: 8,
        num_body_mutexes: 0,
        max_body_pairs: 16,
        max_contact_constraints: 16,
        broad_phase_layer_interface: Arc::new(BroadPhaseLayerInterfaceTable::new(1, 1)),
        object_vs_broad_phase_layer_filter: Arc::new(()),
        object_layer_pair_filter: Arc::new(()),
    })
    .unwrap();
    let base = vec3(i);
    let add = |half_extent, position, rotation| {
        let shape = BoxShape::new(half_extent, DEFAULT_CONVEX_RADIUS, None).unwrap();
        let (position, layer) = (RVec3::from(base + position), ObjectLayer::default());
        let settings = BodyCreationSettings::new(shape, position, rotation, EMotionType::Static, layer);
        system.get_body_interface().create_and_add_body(&settings, EActivation::DontActivate).unwrap();
    };
    add(Vec3::new(10.0, 0.5, 10.0), Vec3::new(0.0, -0.5, 0.0), Quat::identity());
    let [height, x, depth] = i.f32s();
    add(Vec3::new(depth, height, 5.0), Vec3::new(x + depth, 0.0, 0.0), Quat::identity());
    let [angle, z] = i.f32s();
    add(Vec3::new(5.0, 0.1, 2.0), Vec3::new(0.0, 0.0, z + 1.0), Quat::rotation(Vec3::axis_x(), -angle));
    add(Vec3::new(0.3, 0.4, 0.5), vec3(i), quat(i));

    let capsule = CapsuleShape::new(0.5, 0.3, None).unwrap().into();
    let mut settings = CharacterVirtualSettings::default();
    settings.base.shape =
        Some(RotatedTranslatedShape::new(Vec3::new(0.0, 0.8, 0.0), Quat::identity(), capsule).unwrap().into());
    settings.base.supporting_volume = Plane::new(Vec3::axis_y(), i.f32());
    let position = base + Vec3::new(0.0, i.f32(), 0.0);
    let mut character = CharacterVirtual::new(&settings, position.into(), Quat::identity(), 0, &system).unwrap();
    let velocity = vec3(i);

    let [character_constraints, walk_stairs, stick_to_floor, supporting_volume] = i.u32s().map(|on| on != 0);
    let switches =
        DrawSwitches { character_constraints, walk_stairs, stick_to_floor, supporting_volume, ..Default::default() };
    let logger = Arc::new(DrawLogger::new());
    character.set_debug_renderer(Some(logger.clone()), switches);
    for _ in 0..i.i32() {
        character.set_linear_velocity(velocity);
        let gravity = Vec3::new(0.0, -9.81, 0.0);
        character.extended_update(&system, 1.0 / 60.0, gravity, &Default::default(), &Default::default());
    }
    logger.result(o);
    let position = character.get_position();
    #[cfg(not(feature = "double-precision"))]
    o.f32s(&[position[0], position[1], position[2]]);
    #[cfg(feature = "double-precision")]
    o.f64s(&[position[0], position[1], position[2]]);
}

#[test]
fn draw_character() {
    Golden::load("phys.draw_character").check("character", character);
}
