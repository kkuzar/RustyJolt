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
use rustyjolt_physics::soft_body::{SoftBodyCreationSettings, SoftBodySharedSettings};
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

/// `sConstraint` of the oracle.
fn constraint(
    i: &mut In,
    position1: RVec3,
    position2: RVec3,
    dynamic: bool,
    in_path: bool,
) -> Arc<dyn TwoBodyConstraintSettings> {
    let kind = match i.u32() {
        9 | 10 if !dynamic => 0,
        kind => kind,
    };
    let (priority, velocity_steps, position_steps) = (i.u32(), i.u32(), i.u32());
    let size = i.f32();
    let q = quat(i);
    let (offset1, offset2) = (vec3(i), vec3(i));
    let [lo, hi, f, g, h] = i.f32s();
    let flags = i.u32();

    let (p1, p2) = (position1 + offset1, position2 + offset2);
    let (x, y) = (q * Vec3::axis_x(), q * Vec3::axis_y());
    let swing_type = |bit| if flags & bit != 0 { ESwingType::Pyramid } else { ESwingType::Cone };
    let base = TwoBodyConstraintSettingsBase {
        base: ConstraintSettingsBase {
            constraint_priority: priority,
            num_velocity_steps_override: velocity_steps,
            num_position_steps_override: position_steps,
            draw_constraint_size: if in_path { size } else { 1.0 },
            ..Default::default()
        },
    };
    match kind {
        0 => Arc::new(PointConstraintSettings { base, point1: p1, point2: p1, ..Default::default() }),
        1 => Arc::new(FixedConstraintSettings {
            base,
            auto_detect_point: flags & 1 != 0,
            point1: p1,
            point2: p1,
            axis_x1: x,
            axis_x2: x,
            axis_y1: y,
            axis_y2: y,
            ..Default::default()
        }),
        2 => {
            let mut s = DistanceConstraintSettings {
                base,
                point1: p1,
                point2: p2,
                min_distance: h * 0.5,
                max_distance: h * 0.5 + g,
                ..Default::default()
            };
            s.limits_spring_settings.frequency = if flags & 1 != 0 { h } else { 0.0 };
            Arc::new(s)
        }
        3 => Arc::new(HingeConstraintSettings {
            base,
            point1: p1,
            point2: p1,
            hinge_axis1: x,
            hinge_axis2: x,
            normal_axis1: y,
            normal_axis2: y,
            limits_min: lo,
            limits_max: hi,
            max_friction_torque: h,
            ..Default::default()
        }),
        4 => Arc::new(SliderConstraintSettings {
            base,
            auto_detect_point: flags & 1 != 0,
            point1: p1,
            point2: p1,
            slider_axis1: x,
            slider_axis2: x,
            normal_axis1: y,
            normal_axis2: y,
            limits_min: lo,
            limits_max: hi,
            max_friction_force: h,
            ..Default::default()
        }),
        5 => Arc::new(ConeConstraintSettings {
            base,
            point1: p1,
            point2: p1,
            twist_axis1: x,
            twist_axis2: x,
            half_cone_angle: f,
            ..Default::default()
        }),
        6 => Arc::new(SwingTwistConstraintSettings {
            base,
            position1: p1,
            position2: p1,
            twist_axis1: x,
            twist_axis2: x,
            plane_axis1: y,
            plane_axis2: y,
            swing_type: swing_type(1),
            normal_half_cone_angle: f,
            plane_half_cone_angle: g,
            twist_min_angle: lo,
            twist_max_angle: hi,
            max_friction_torque: h,
            ..Default::default()
        }),
        7 => {
            let mut s = SixDOFConstraintSettings {
                base,
                position1: p1,
                position2: p1,
                axis_x1: x,
                axis_x2: x,
                axis_y1: y,
                axis_y2: y,
                swing_type: swing_type(0x40),
                ..Default::default()
            };
            for a in (0..s.limit_min.len()).filter(|a| flags & (1 << a) != 0) {
                (s.limit_min[a], s.limit_max[a]) = (lo, hi);
                s.max_friction[a] = if flags & 0x80 != 0 { h } else { 0.0 };
            }
            Arc::new(s)
        }
        8 => Arc::new(PulleyConstraintSettings {
            base,
            body_point1: p1,
            fixed_point1: p1 + Vec3::new(0.0, 3.0, 0.0),
            body_point2: p2,
            fixed_point2: p2 + Vec3::new(0.0, 3.0, 0.0),
            ratio: 0.5 + g,
            ..Default::default()
        }),
        9 => Arc::new(GearConstraintSettings { base, hinge_axis1: x, hinge_axis2: y, ratio: g, ..Default::default() }),
        10 => Arc::new(RackAndPinionConstraintSettings {
            base,
            hinge_axis: x,
            slider_axis: y,
            ratio: g,
            ..Default::default()
        }),
        _ => {
            let mut path = PathConstraintPathHermite::default();
            path.add_point(offset1, x, y);
            path.add_point(offset2, x, y);
            Arc::new(PathConstraintSettings {
                base,
                path: Some(Arc::new(path)),
                path_fraction: f * 0.5,
                max_friction_force: h,
                ..Default::default()
            })
        }
    }
}

/// `sMixed` of the oracle.
fn mixed(i: &mut In, in_path: bool) -> PhysicsScene {
    let mut scene = scene(i);
    let num_bodies = scene.bodies.len() as u32;

    let shared = [(); 2].map(|()| {
        let grid = i.u32();
        let mut s = SoftBodySharedSettings::create_cube(grid, i.f32()).unwrap();
        let [r, g, b, a] = i.u32().to_le_bytes();
        let material = (i.u32() != 0).then(|| {
            Arc::new(PhysicsMaterialSimple { debug_name: "soft".into(), debug_color: Color { r, g, b, a } }) as _
        });
        s.materials = vec![material];
        Arc::new(s)
    });

    for n in (1..=i.u32()).rev() {
        let settings = shared[i.u32() as usize].clone();
        let position = vec3(i) + Vec3::new(n as f32 * 1.5 - 3.0, 4.0, 2.0);
        let rotation = quat(i);
        let mut s = SoftBodyCreationSettings::new(settings, RVec3::from(position), rotation, ObjectLayer(1));
        let filter = i.u32() as usize;
        if let Some(body) = scene.bodies.get(filter) {
            s.collision_group = body.collision_group.clone();
        }
        s.user_data = i.u32().into();
        s.num_iterations = i.u32();
        s.linear_damping = i.f32();
        s.max_linear_velocity = i.f32();
        s.restitution = i.f32();
        s.friction = i.f32();
        s.pressure = i.f32();
        s.gravity_factor = i.f32();
        s.vertex_radius = i.f32();
        let flags = i.u32();
        s.update_position = flags & 1 != 0;
        s.make_rotation_identity = flags & 2 != 0;
        s.allow_sleeping = flags & 4 != 0;
        s.faces_double_sided = flags & 8 != 0;
        scene.add_soft_body(s);
    }

    let count = if num_bodies > 0 { i.u32() } else { 0 };
    for _ in 0..count {
        let (a, b) = (i.u32(), i.u32());
        let (mut body1, mut body2) = (a, if a == b { PhysicsScene::FIXED_TO_WORLD } else { b });
        if i.u32() == 0 {
            std::mem::swap(&mut body1, &mut body2);
        }
        let position = |body: u32| scene.bodies.get(body as usize).map_or(RVec3::new(0.0, 1.0, 0.0), |b| b.position);
        let dynamic =
            |body: u32| scene.bodies.get(body as usize).is_some_and(|b| b.motion_type == EMotionType::Dynamic);
        let settings = constraint(i, position(body1), position(body2), dynamic(body1) && dynamic(body2), in_path);
        scene.add_constraint(settings, body1, body2);
    }
    scene
}

/// `sFinite` of the oracle.
fn is_finite(system: &PhysicsSystem) -> bool {
    system.get_bodies().into_iter().all(|id| {
        let lock = system.get_body_lock_interface().read(id).unwrap();
        let body = lock.body();
        let position = Vec3::from(body.get_position());
        let vectors = [position, body.get_linear_velocity(), body.get_angular_velocity()];
        let finite = |v: Vec3| (0..3).all(|a| v[a].is_finite());
        vectors.into_iter().all(finite)
            && body.get_rotation().length_sq().is_finite()
            && body
                .get_soft_body()
                .is_none_or(|motion| motion.get_vertices().iter().all(|v| finite(v.position) && finite(v.velocity)))
    })
}

/// The vertices of the soft bodies.
fn vertices(o: &mut Out, system: &PhysicsSystem) {
    let mut data = Vec::new();
    for id in system.get_bodies() {
        let lock = system.get_body_lock_interface().read(id).unwrap();
        if let Some(motion) = lock.body().get_soft_body() {
            for v in motion.get_vertices() {
                v.position.save_binary_state(&mut data).unwrap();
                v.velocity.save_binary_state(&mut data).unwrap();
            }
        }
    }
    hash(o, &data);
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
        PointConstraintSettings::RTTI,
        FixedConstraintSettings::RTTI,
        DistanceConstraintSettings::RTTI,
        ConeConstraintSettings::RTTI,
        HingeConstraintSettings::RTTI,
        SliderConstraintSettings::RTTI,
        SwingTwistConstraintSettings::RTTI,
        SixDOFConstraintSettings::RTTI,
        PulleyConstraintSettings::RTTI,
        GearConstraintSettings::RTTI,
        RackAndPinionConstraintSettings::RTTI,
        PathConstraintSettings::RTTI,
        PathConstraintPathHermite::RTTI,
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
    g.check("mixed_bytes", |i, o| {
        let scene = mixed(i, true);
        for flags in 0..4 {
            let (shapes, group_filter) = (flags & 1 != 0, flags & 2 != 0);
            let data = save(&scene, shapes, group_filter);
            hash(o, &data);
            let restored = restore(&data, &factory);
            hash(o, &save(&restored, shapes, group_filter));
        }
    });
    g.check("mixed_object_stream", |i, o| {
        let scene = mixed(i, true);
        for stream_type in [EStreamType::Text, EStreamType::Binary] {
            let (mut file, mut again) = (Vec::new(), Vec::new());
            write_object(&scene, stream_type, &mut file).unwrap();
            let read: Arc<PhysicsScene> = read_object_complete(&file, &factory).unwrap();
            write_object(&*read, stream_type, &mut again).unwrap();
            assert_eq!(file, again);
            hash(o, &file);
        }
    });
    g.check("mixed_create", |i, o| {
        let mut scene = mixed(i, false);
        o.bool(scene.fix_invalid_scales());
        let system = common::system([i.u32(), 1024, 1024]);
        o.bool(scene.create_bodies(&system).is_ok());
        o.u32(system.get_num_bodies());
        o.u32(system.get_constraints().len() as u32);
        let copy = from_system(&system);
        o.u32(copy.bodies.len() as u32);
        o.u32(copy.soft_bodies.len() as u32);
        o.u32(copy.constraints.len() as u32);
        hash(o, &save(&copy, true, true));
    });
    g.check("mixed_simulate", |i, o| {
        let mut scene = mixed(i, false);
        let floor = BoxShape::new(Vec3::new(50.0, 1.0, 50.0), 0.05, None).unwrap();
        let position = RVec3::new(0.0, -1.0, 0.0);
        let (rotation, motion_type) = (Quat::identity(), EMotionType::Static);
        scene.add_body(BodyCreationSettings::new(floor, position, rotation, motion_type, ObjectLayer(0)));
        o.bool(scene.fix_invalid_scales());
        for _ in 0..2 {
            let system = common::system([32, 1024, 1024]);
            scene.create_bodies(&system).unwrap();
            for _ in 0..60 {
                assert!(system.update(1.0 / 60.0, 1, &jobs) == EPhysicsUpdateError::NONE);
            }
            let finite = is_finite(&system);
            o.bool(finite);
            if !finite {
                break;
            }
            vertices(o, &system);
            let copy = from_system(&system);
            state(o, &copy);
            scene = restore(&save(&copy, true, true), &factory);
        }
    });
    let terrains = [OnceCell::new(), OnceCell::new()];
    g.check("terrain", |i, o| {
        let file = i.u32() as usize;
        o.u32s(terrains[file].get_or_init(|| terrain(["terrain1.bof", "terrain2.bof"][file], &factory)));
    });
}

/// The words of `sTerrain` of the oracle.
fn terrain(name: &str, factory: &Factory) -> Vec<u32> {
    let path = format!("{}/../../third_party/JoltPhysics/Assets/{name}", env!("CARGO_MANIFEST_DIR"));
    let loaded: Arc<PhysicsScene> = read_object_complete(&std::fs::read(path).unwrap(), factory).unwrap();
    let mut scene = Arc::unwrap_or_clone(loaded);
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
