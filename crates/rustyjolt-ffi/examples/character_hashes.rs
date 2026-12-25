// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! As `scene_hashes`: two virtual characters meet on stairs, and one with a rigid body pushes a box. They walk over the
//! inner edge of a mesh, one starts on a plate that can move, and a small ball is on the way. Also a fast ball. Without one
//! of the values of the characters a hash changes.

#[path = "scene_hashes.rs"]
#[allow(dead_code)]
mod scene_hashes;

use rustyjolt::core::{JobSystemThreadPool, hash_bytes};
use rustyjolt::geometry::{IndexedTriangle, Plane};
use rustyjolt::math::{Float3, Quat, RVec3, Vec3, cos};
use rustyjolt::physics::*;
use scene_hashes::world;
use std::sync::Arc;

const SEED: u64 = 0xcbf2_9ce4_8422_2325;

/// A capsule with its bottom at 0.
fn capsule(half_height: f32) -> Shape {
    let capsule = CapsuleShape::new(half_height, 0.3, None).unwrap();
    let position = Vec3::new(0.0, half_height + 0.3, 0.0);
    RotatedTranslatedShape::new(position, Quat::identity(), Shape::from(capsule)).unwrap().into()
}

fn position(x: f32, y: f32, z: f32) -> RVec3 {
    RVec3::zero() + Vec3::new(x, y, z)
}

fn body(half_extent: Vec3, position: RVec3, motion_type: EMotionType) -> BodyCreationSettings {
    let shape = BoxShape::new(half_extent, 0.05, None).unwrap();
    let layer = ObjectLayer((motion_type != EMotionType::Static).into());
    BodyCreationSettings::new(shape, position, Quat::identity(), motion_type, layer)
}

/// The names and the hashes: of the world after 400 steps, and of the characters after each step.
pub fn hashes(num_threads: usize) -> [(&'static str, u64); 2] {
    let pool = JobSystemThreadPool::new(Some(num_threads - 1)).unwrap();
    let system = world(50.0);
    let bodies = system.get_body_interface();
    // Up and down
    for i in 0..12_u8 {
        let height = 0.125 * f32::from(if i < 6 { i + 1 } else { 12 - i });
        let place = position(2.25 + 0.5 * f32::from(i), height, 0.0);
        let step = body(Vec3::new(0.25, height, 2.0), place, EMotionType::Static);
        bodies.create_and_add_body(&step, EActivation::DontActivate).unwrap();
    }
    let corners = [[-10.0, -5.0], [-10.0, 10.0], [18.0, -5.0], [18.0, 10.0]];
    let vertices = corners.map(|[x, z]| Float3::new(x, 0.015625, z)).to_vec();
    let triangles = [[0, 1, 2], [2, 1, 3]].map(|[a, b, c]| IndexedTriangle::new(a, b, c, 0, 0)).to_vec();
    let mesh = MeshShapeSettings::from_indexed(vertices, triangles, Vec::new()).create().unwrap();
    let mesh = BodyCreationSettings::new(mesh, RVec3::zero(), Quat::identity(), EMotionType::Static, ObjectLayer(0));
    bodies.create_and_add_body(&mesh, EActivation::DontActivate).unwrap();
    let mut heavy = body(Vec3::new(0.5, 0.5, 0.5), position(3.0, 0.5, 4.25), EMotionType::Dynamic);
    heavy.override_mass_properties = EOverrideMassProperties::CalculateInertia;
    heavy.mass_properties_override.mass = 20.0;
    (heavy.linear_damping, heavy.angular_damping) = (0.5, 1.0);
    let mut light = heavy.clone();
    light.position = position(10.0, 0.5, 0.25);
    heavy.allowed_dofs = EAllowedDOFs(EAllowedDOFs::ALL.0 ^ EAllowedDOFs::ROTATION_X.0 ^ EAllowedDOFs::ROTATION_Z.0);
    let small = SphereShape::new(0.125, None).unwrap();
    let small = BodyCreationSettings::new(
        small,
        position(1.0, 0.15625, 0.125),
        Quat::identity(),
        EMotionType::Dynamic,
        ObjectLayer(1),
    );
    let plate = body(Vec3::new(0.125, 0.0625, 0.5), position(9.0, 0.09375, 0.125), EMotionType::Dynamic);
    let ball = SphereShape::new(0.1, None).unwrap();
    let place = position(0.0, 1.0, 20.0);
    let mut ball = BodyCreationSettings::new(ball, place, Quat::identity(), EMotionType::Dynamic, ObjectLayer(1));
    ball.motion_quality = EMotionQuality::LinearCast;
    ball.enhanced_internal_edge_removal = true;
    ball.restitution = 0.5;
    ball.linear_velocity = Vec3::new(10.0, 0.0, -100.0);
    for body in [heavy, light, small, plate, ball] {
        bodies.create_and_add_body(&body, EActivation::Activate).unwrap();
    }

    let colliding = Arc::new(CharacterVsCharacterCollisionSimple::default());
    let mut walkers = [(0.0, 0.0, 0.0, 3.0), (9.0, 0.15625, 0.125, -2.5)].map(|(x, y, z, speed)| {
        let is_first = x == 0.0;
        let mut settings =
            CharacterVirtualSettings { id: CharacterID::new(u32::from(!is_first)), ..Default::default() };
        settings.base.shape = Some(capsule(0.5));
        if is_first {
            settings.base.supporting_volume = Plane::new(Vec3::axis_y(), -0.1);
            settings.max_strength = 500.0;
            settings.inner_body_shape = Some(capsule(0.5));
            settings.inner_body_layer = ObjectLayer(1);
        } else {
            settings.base.enhanced_internal_edge_removal = true;
            settings.mass = 90.0;
            settings.character_padding = 0.03;
            settings.predictive_contact_distance = 0.15;
            settings.penetration_recovery_speed = 0.75;
        }
        let mut walker = CharacterVirtual::new(&settings, position(x, y, z), Quat::identity(), 0, &system).unwrap();
        walker.set_character_vs_character_collision(Some(colliding.clone()));
        colliding.add(walker.get_handle().clone());
        (walker, speed)
    });
    let mut settings = CharacterSettings { layer: ObjectLayer(1), ..Default::default() };
    settings.base.enhanced_internal_edge_removal = true;
    (settings.mass, settings.friction, settings.gravity_factor) = (60.0, 0.5, 1.25);
    settings.base.shape = Some(capsule(0.5));
    let mut pusher = Character::new(&settings, position(0.0, 0.0, 4.0), Quat::identity(), 0, &system).unwrap();
    pusher.add_to_physics_system(&system, EActivation::Activate).unwrap();
    system.optimize_broad_phase().unwrap();

    let broad_phase_layer = &system.get_default_broad_phase_layer_filter(ObjectLayer(1));
    let object_layer = &system.get_default_layer_filter(ObjectLayer(1));
    let filters = CharacterFilters { broad_phase_layer, object_layer, ..Default::default() };
    let update = ExtendedUpdateSettings {
        walk_stairs_cos_angle_forward_contact: cos(1.25),
        walk_stairs_step_down_extra: Vec3::new(0.0, -0.125, 0.0),
        ..Default::default()
    };
    let mut bytes = Vec::new();
    for step in 0..400 {
        for (walker, speed) in &mut walkers {
            let is_on_ground = walker.get_ground_state() == EGroundState::OnGround;
            let y = if is_on_ground { 0.0 } else { walker.get_linear_velocity().get_y() };
            walker.set_linear_velocity(Vec3::new(*speed, y - 0.1635, 0.0));
            walker.extended_update(&system, 1.0 / 60.0, system.get_gravity(), &update, &filters);
            if step == 200 {
                let shape = capsule(0.2);
                assert!(walker.set_shape(&system, &shape, 0.03, &filters));
                if !walker.get_inner_body_id().is_invalid() {
                    walker.set_inner_body_shape(&system, &shape);
                }
            }
            let mut state = StateRecorder::default();
            walker.save_state(&mut state).unwrap();
            bytes.extend(hash_bytes(state.get_data(), SEED).to_le_bytes());
        }
        if pusher.get_ground_state() == EGroundState::OnGround {
            let y = pusher.get_linear_velocity(&system).get_y();
            pusher.set_linear_and_angular_velocity(&system, Vec3::new(2.0, y, 0.0), Vec3::zero());
        }
        assert_eq!(system.update(1.0 / 60.0, 1, &pool.job_system()), EPhysicsUpdateError::NONE);
        pusher.post_simulation(&system, 0.05);
        bytes.extend((0..3).flat_map(|i| pusher.get_ground_normal()[i].to_le_bytes()));
    }
    let mut state = StateRecorder::default();
    system.save_state(&mut state, EStateRecorderState::ALL, None).unwrap();
    [("characters", hash_bytes(state.get_data(), SEED)), ("walk", hash_bytes(&bytes, SEED))]
}

#[allow(dead_code)] // The test also includes this file
fn main() {
    let all = hashes(1);
    assert_eq!(all, hashes(4));
    for (name, hash) in all {
        println!("{name}={hash}");
    }
}
