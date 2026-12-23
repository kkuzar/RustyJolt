// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! See `oracle/src/PhysScene.cpp`.
#![cfg_attr(not(feature = "double-precision"), expect(clippy::useless_conversion))] // `RVec3` to `Vec3`

#[path = "../common/scene.rs"]
#[allow(dead_code)] // Only the layers, the system and the jobs
mod common;

use super::vec3;
use rustyjolt_core::{HASH_SEED, hash_bytes};
use rustyjolt_math::*;
use rustyjolt_physics::*;
use rustyjolt_stream::*;
use rustyjolt_testkit::{Golden, In, Out};
use std::cell::OnceCell;
use std::sync::Arc;

type Material = Option<Arc<dyn PhysicsMaterial>>;

fn quat(i: &mut In) -> Quat {
    let [x, y, z, w] = i.f32s();
    Quat::new(x, y, z, w)
}

fn shape(i: &mut In, materials: &[Material; 3]) -> Shape {
    let material = materials[i.u32() as usize].clone();
    match i.u32() {
        0 => SphereShape::new(i.f32(), material).unwrap().into(),
        1 => BoxShape::new(vec3(i), 0.05, material).unwrap().into(),
        2 => CapsuleShape::new(i.f32(), i.f32(), material).unwrap().into(),
        3 => {
            let sphere = SphereShape::new(i.f32(), material).unwrap();
            ScaledShape::new(sphere.into(), vec3(i)).unwrap().into()
        }
        4 => {
            let (position, rotation) = (vec3(i), quat(i));
            let cube = BoxShape::new(vec3(i), 0.05, material).unwrap();
            let rotated = RotatedTranslatedShape::new(position, rotation, cube.into()).unwrap();
            ScaledShape::new(rotated.into(), vec3(i)).unwrap().into()
        }
        5 => {
            let mut settings = StaticCompoundShapeSettings::default();
            for _ in 0..i.u32() {
                let (position, rotation) = (vec3(i), quat(i));
                let child = shape(i, materials);
                settings.base.add_shape(position, rotation, child, i.u32());
            }
            settings.create().unwrap()
        }
        _ => {
            let offset = vec3(i);
            OffsetCenterOfMassShape::new(shape(i, materials), offset).unwrap().into()
        }
    }
}

fn scene(i: &mut In) -> PhysicsScene {
    let materials: [Material; 3] = [0, 1, 2].map(|m| {
        (m != 0).then(|| {
            let [r, g, b, a] = i.u32().to_le_bytes();
            let debug_name = ["one", "two"][m - 1].into();
            Arc::new(PhysicsMaterialSimple { debug_name, debug_color: Color { r, g, b, a } }) as _
        })
    });
    let filters: [Option<Arc<dyn GroupFilter>>; 3] = [0, 1, 2].map(|f| {
        (f != 0).then(|| {
            let mut table = GroupFilterTable::new(4);
            for _ in 0..i.u32() {
                let a = i.u32();
                table.disable_collision(a, i.u32());
            }
            Arc::new(table) as _
        })
    });
    let shapes: Vec<_> = (0..i.u32()).map(|_| shape(i, &materials)).collect();

    let mut scene = PhysicsScene::default();
    for n in 0..i.u32() {
        let shape = shapes[i.u32() as usize].clone();
        let grid = Vec3::new((n % 3) as f32 * 1.5 - 1.5, 1.5 + (n / 3) as f32 * 1.5, 0.0);
        let position = vec3(i) + grid;
        let rotation = quat(i);
        let motion_type = [EMotionType::Static, EMotionType::Kinematic, EMotionType::Dynamic][i.u32() as usize];
        let layer = ObjectLayer(u16::from(motion_type != EMotionType::Static));
        let mut s = BodyCreationSettings::new(shape, RVec3::from(position), rotation, motion_type, layer);
        s.linear_velocity = vec3(i);
        s.angular_velocity = vec3(i);
        s.user_data = i.u32().into();
        s.collision_group.group_filter = filters[i.u32() as usize].clone();
        s.collision_group.group_id = i.u32();
        s.collision_group.sub_group_id = i.u32();
        s.allowed_dofs = EAllowedDOFs([0b111111, 0b100011, 0b000111, 0b111000, 0b111101][i.u32() as usize]);
        let flags = i.u32();
        s.allow_dynamic_or_kinematic = flags & 1 != 0;
        s.is_sensor = flags & 0x0e == 0;
        s.collide_kinematic_vs_non_dynamic = flags & 0x10 != 0;
        s.use_manifold_reduction = flags & 0x20 != 0;
        s.apply_gyroscopic_force = flags & 0x40 != 0;
        s.motion_quality = if flags & 0x80 != 0 { EMotionQuality::LinearCast } else { EMotionQuality::Discrete };
        s.enhanced_internal_edge_removal = flags & 0x100 != 0;
        s.allow_sleeping = flags & 0x200 != 0;
        s.friction = i.f32();
        s.restitution = i.f32();
        s.linear_damping = i.f32();
        s.angular_damping = i.f32();
        s.max_linear_velocity = i.f32();
        s.max_angular_velocity = i.f32();
        s.gravity_factor = i.f32();
        s.num_velocity_steps_override = i.u32();
        s.num_position_steps_override = i.u32();
        s.override_mass_properties = [
            EOverrideMassProperties::CalculateMassAndInertia,
            EOverrideMassProperties::CalculateInertia,
            EOverrideMassProperties::MassAndInertiaProvided,
        ][i.u32() as usize];
        s.inertia_multiplier = i.f32();
        s.mass_properties_override.mass = i.f32();
        s.mass_properties_override.inertia = Mat44::scale(vec3(i));
        scene.add_body(s);
    }
    scene
}

fn factory() -> Factory {
    let mut factory = Factory::new();
    for rtti in [
        PhysicsScene::RTTI,
        BodyCreationSettings::RTTI,
        PhysicsMaterialSimple::RTTI,
        GroupFilterTable::RTTI,
        BoxShapeSettings::RTTI,
        SphereShapeSettings::RTTI,
        CapsuleShapeSettings::RTTI,
        TaperedCapsuleShapeSettings::RTTI,
        CylinderShapeSettings::RTTI,
        ConvexHullShapeSettings::RTTI,
        MeshShapeSettings::RTTI,
        HeightFieldShapeSettings::RTTI,
        StaticCompoundShapeSettings::RTTI,
        ScaledShapeSettings::RTTI,
        RotatedTranslatedShapeSettings::RTTI,
        OffsetCenterOfMassShapeSettings::RTTI,
    ] {
        assert!(factory.register(rtti));
    }
    factory
}

fn save(scene: &PhysicsScene, shapes: bool, group_filter: bool) -> Vec<u8> {
    let mut data = Vec::new();
    scene.save_binary_state(&mut data, shapes, group_filter).unwrap();
    data
}

fn restore(mut data: &[u8], factory: &Factory) -> PhysicsScene {
    PhysicsScene::restore_from_binary_state(&mut StreamIn::new(&mut data, factory)).unwrap()
}

fn hash(o: &mut Out, data: &[u8]) {
    o.u32(data.len() as u32);
    o.u64(hash_bytes(data, HASH_SEED));
}

fn from_system(system: &PhysicsSystem) -> PhysicsScene {
    let mut scene = PhysicsScene::default();
    scene.from_physics_system(system).unwrap();
    scene
}

fn state(o: &mut Out, scene: &PhysicsScene) {
    o.u32(scene.bodies.len() as u32);
    for b in &scene.bodies {
        let vectors = [Vec3::from(b.position), b.linear_velocity, b.angular_velocity];
        let q = b.rotation.get_xyzw();
        o.f32s(&[vectors[0][0], vectors[0][1], vectors[0][2], q[0], q[1], q[2], q[3]]);
        vectors[1..].iter().for_each(|v| o.f32s(&[v[0], v[1], v[2]]));
    }
    hash(o, &save(scene, true, true));
}

#[test]
fn physics_scene() {
    let g = Golden::load("phys.scene");
    let factory = factory();
    g.check("bytes", |i, o| {
        let mut scene = scene(i);
        for flags in 0..4 {
            let (shapes, group_filter) = (flags & 1 != 0, flags & 2 != 0);
            let data = save(&scene, shapes, group_filter);
            hash(o, &data);
            let restored = restore(&data, &factory);
            hash(o, &save(&restored, shapes, group_filter));
        }
        o.bool(scene.fix_invalid_scales());
        hash(o, &save(&scene, true, true));
    });
    g.check("create", |i, o| {
        let mut scene = scene(i);
        o.bool(scene.fix_invalid_scales());
        let system = common::system([i.u32(), 1024, 1024]);
        o.bool(scene.create_bodies(&system).is_ok());
        let active = system.get_active_bodies(EBodyType::RigidBody);
        o.u32(active.len() as u32);
        active.iter().for_each(|id| o.u32(id.get_index_and_sequence_number()));
        let copy = from_system(&system);
        o.u32(copy.bodies.len() as u32);
        hash(o, &save(&copy, true, true));
    });
    let jobs = common::jobs(1);
    g.check("simulate", |i, o| {
        let mut scene = scene(i);
        let floor = BoxShape::new(Vec3::new(50.0, 1.0, 50.0), 0.05, None).unwrap();
        let position = RVec3::new(0.0, -1.0, 0.0);
        let (rotation, motion_type) = (Quat::identity(), EMotionType::Static);
        scene.add_body(BodyCreationSettings::new(floor, position, rotation, motion_type, ObjectLayer(0)));
        o.bool(scene.fix_invalid_scales());
        for _ in 0..2 {
            let system = common::system([16, 1024, 1024]);
            scene.create_bodies(&system).unwrap();
            for _ in 0..60 {
                assert!(system.update(1.0 / 60.0, 1, &jobs) == EPhysicsUpdateError::NONE);
            }
            let copy = from_system(&system);
            state(o, &copy);
            scene = restore(&save(&copy, true, true), &factory);
        }
    });
    let terrain = OnceCell::new();
    g.check("terrain", |i, o| {
        i.u32();
        o.u32s(terrain.get_or_init(|| terrain1(&factory)));
    });
}

/// The words of `sTerrain` of the oracle.
fn terrain1(factory: &Factory) -> Vec<u32> {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/../../legacy/Assets/terrain1.bof");
    let loaded: Arc<PhysicsScene> = read_object_complete(&std::fs::read(path).unwrap(), factory).unwrap();
    let mut scene = Arc::unwrap_or_clone(loaded);
    // Its height field is not ported yet; the oracle leaves it out too
    assert!(scene.bodies.iter().any(|b| b.get_shape().is_err()));
    scene.bodies.retain(|b| b.get_shape().is_ok());
    let mut words = Vec::new();
    let hash = |words: &mut Vec<u32>, data: Vec<u8>| {
        let hash = hash_bytes(&data, HASH_SEED);
        words.extend([data.len() as u32, hash as u32, (hash >> 32) as u32]);
    };
    words.push(scene.bodies.len() as u32);
    hash(&mut words, save(&scene, true, true));
    words.push(scene.fix_invalid_scales().into());
    hash(&mut words, save(&scene, true, true));
    for b in &mut scene.bodies {
        b.object_layer = ObjectLayer(u16::from(b.motion_type != EMotionType::Static));
    }
    let system = common::system([scene.bodies.len() as u32, 1024, 1024]);
    words.push(scene.create_bodies(&system).is_ok().into());
    hash(&mut words, save(&from_system(&system), true, true));
    words
}
