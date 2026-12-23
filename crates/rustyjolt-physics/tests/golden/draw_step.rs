// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! What a step draws, and the bodies with all settings. See `oracle/src/PhysDrawStep.cpp`.

use super::draw_shapes::Logger;
use super::vec3;
use rustyjolt_core::JobSystemSingleThreaded;
use rustyjolt_debug::{Command, DebugRendererRecorder, DrawSwitches};
use rustyjolt_geometry::Plane;
use rustyjolt_math::*;
use rustyjolt_physics::*;
use rustyjolt_testkit::{Golden, In, Out};
use std::sync::Arc;

struct Layers;

impl BroadPhaseLayerInterface for Layers {
    fn get_num_broad_phase_layers(&self) -> u32 {
        2
    }

    fn get_broad_phase_layer(&self, layer: ObjectLayer) -> BroadPhaseLayer {
        BroadPhaseLayer(layer.0 as u8)
    }
}

fn quat(i: &mut In) -> Quat {
    let [x, y, z, w] = i.f32s();
    Quat::new(x, y, z, w)
}

fn box_shape(half_extent: Vec3) -> Shape {
    BoxShape::new(half_extent, 0.05, None).unwrap().into()
}

fn body_shape(i: &mut In) -> Shape {
    match i.i32() {
        0 => SphereShape::new(i.f32(), None).unwrap().into(),
        1 => box_shape(vec3(i)),
        2 => {
            let (half_height, radius) = (i.f32(), i.f32());
            CapsuleShape::new(half_height, radius, None).unwrap().into()
        }
        3 => {
            let (half_height, radius) = (i.f32(), i.f32());
            CylinderShape::new(half_height, radius, 0.05, None).unwrap().into()
        }
        4 => {
            let points = (0..i.i32()).map(|_| vec3(i)).collect();
            ConvexHullShapeSettings::new(points, 0.05, None).create().unwrap()
        }
        _ => {
            let mut compound = CompoundShapeSettings::default();
            compound.add_shape(Vec3::new(-0.5, 0.0, 0.0), Quat::identity(), box_shape(vec3(i)), 0);
            compound.add_shape(Vec3::new(0.5, 0.0, 0.0), Quat::identity(), box_shape(vec3(i)), 0);
            StaticCompoundShapeSettings { base: compound }.create().unwrap()
        }
    }
}

fn position(x: f32, y: f32, z: f32) -> RVec3 {
    #[allow(clippy::useless_conversion)]
    RVec3::from(Vec3::new(x, y, z))
}

fn system(max_bodies: u32) -> PhysicsSystem {
    PhysicsSystem::new(PhysicsSystemSettings {
        max_bodies,
        num_body_mutexes: 0,
        max_body_pairs: 64,
        max_contact_constraints: 1024,
        broad_phase_layer_interface: Arc::new(Layers),
        object_vs_broad_phase_layer_filter: Arc::new(()),
        object_layer_pair_filter: Arc::new(()),
    })
    .unwrap()
}

/// Does not draw one body.
struct Skip(u32);

impl BodyDrawFilter for Skip {
    fn should_draw(&self, body: BodyRef) -> bool {
        body.get_id().get_index() != self.0
    }
}

/// Boxes in a grid, so that on the floor one manifold gets more than 32 points.
fn plate() -> Shape {
    let mut compound = CompoundShapeSettings::default();
    for x in 0..4 {
        for z in 0..3 {
            let position = Vec3::new(0.3 * x as f32 - 0.45, 0.0, 0.3 * z as f32 - 0.3);
            let shape = Shape::from(BoxShape::new(Vec3::replicate(0.1), 0.02, None).unwrap());
            compound.add_shape(position, Quat::identity(), shape, 0);
        }
    }
    StaticCompoundShapeSettings { base: compound }.create().unwrap()
}

fn step(i: &mut In, o: &mut Out) {
    let renderer = Arc::new(Logger::new());
    let bits = i.i32();
    let switches = DrawSwitches {
        contact_point: bits & 1 != 0,
        supporting_faces: bits & 2 != 0,
        contact_point_reduction: bits & 4 != 0,
        contact_manifolds: bits & 8 != 0,
        motion_quality_linear_cast: bits & 16 != 0,
        ..DrawSwitches::default()
    };

    let bits = i.i32();
    let colors = [
        EShapeColor::InstanceColor,
        EShapeColor::ShapeTypeColor,
        EShapeColor::MotionTypeColor,
        EShapeColor::SleepColor,
        EShapeColor::IslandColor,
        EShapeColor::MaterialColor,
    ];
    let settings = BodyDrawSettings {
        draw_get_support_function: bits & 1 != 0 && bits & 2 != 0,
        draw_support_direction: bits & 4 != 0,
        draw_get_supporting_face: bits & 8 != 0,
        draw_shape: bits & 16 == 0,
        draw_shape_wireframe: bits & 32 != 0,
        draw_bounding_box: bits & 64 != 0,
        draw_center_of_mass_transform: bits & 128 != 0,
        draw_world_transform: bits & 256 != 0,
        draw_velocity: bits & 512 != 0,
        draw_mass_and_inertia: bits & 1024 != 0,
        draw_sleep_stats: i.i32() != 0,
        draw_shape_color: colors[i.i32() as usize],
        ..BodyDrawSettings::default()
    };

    let system = system(32);
    let mut physics = system.get_physics_settings();
    physics.use_manifold_reduction = i.i32() != 0;
    physics.time_before_sleep = i.f32();
    system.set_physics_settings(physics);
    system.set_debug_renderer(Some(renderer.clone()), switches);

    let bodies = system.get_body_interface();
    let floor = BodyCreationSettings::new(
        BoxShape::new(Vec3::new(10.0, 1.0, 10.0), 0.05, None).unwrap(),
        position(0.0, -1.0, 0.0),
        Quat::identity(),
        EMotionType::Static,
        ObjectLayer(0),
    );
    bodies.create_and_add_body(&floor, EActivation::DontActivate).unwrap();
    for _ in 0..i.i32() {
        let shape = body_shape(i);
        let (x, y, z) = (i.f32(), i.f32(), i.f32());
        let rotation = if i.i32() == 0 { Quat::identity() } else { quat(i) };
        let kind = i.i32();
        let motion = if kind == 0 { EMotionType::Kinematic } else { EMotionType::Dynamic };
        let mut body = BodyCreationSettings::new(shape, position(x, y, z), rotation, motion, ObjectLayer(1));
        body.is_sensor = kind == 1;
        body.linear_velocity = vec3(i);
        body.angular_velocity = vec3(i);
        if i.i32() == 0 {
            (body.linear_velocity, body.angular_velocity) = (Vec3::zero(), Vec3::zero());
            body.gravity_factor = 0.0;
        }
        if i.i32() == 0 {
            body.allowed_dofs = EAllowedDOFs::ROTATION_X | EAllowedDOFs::ROTATION_Y | EAllowedDOFs::ROTATION_Z;
        }
        if i.i32() == 0 {
            body.motion_quality = EMotionQuality::LinearCast;
            body.linear_velocity.set_y(i.f32());
        }
        bodies.create_and_add_body(&body, EActivation::Activate).unwrap();
    }
    // A body that is not in the broad phase is not drawn
    let sphere = Shape::from(SphereShape::new(0.5, None).unwrap());
    let (motion, layer) = (EMotionType::Dynamic, ObjectLayer(1));
    let outside = BodyCreationSettings::new(sphere, position(3.0, 3.0, 3.0), Quat::identity(), motion, layer);
    bodies.create_body(&outside).unwrap();
    if i.i32() == 0 {
        let body = BodyCreationSettings::new(plate(), position(4.0, 0.1, 4.0), Quat::identity(), motion, layer);
        bodies.create_and_add_body(&body, EActivation::Activate).unwrap();
    }
    let skip = Skip(i.i32() as u32);
    system.optimize_broad_phase().unwrap();

    let jobs: Arc<dyn rustyjolt_core::JobSystem> = Arc::new(JobSystemSingleThreaded);
    for _ in 0..16 {
        assert_eq!(system.update(1.0 / 60.0, 1, &jobs).0, 0);
        system.draw_bodies(&settings, &*renderer, Some(&skip));
        renderer.result(o);
    }
}

fn submerged(i: &mut In, o: &mut Out) {
    let renderer = Arc::new(Logger::new());
    let system = system(8);
    let mut shape = body_shape(i);
    if i.i32() == 0 {
        shape = ScaledShape::new(shape, Vec3::new(-1.0, 1.0, 1.0)).unwrap().into();
    }
    let [x, y, z] = i.f32s();
    let body = BodyCreationSettings::new(shape, position(x, y, z), quat(i), EMotionType::Dynamic, ObjectLayer(1));
    let bodies = system.get_body_interface();
    let id = bodies.create_body(&body).unwrap();
    for _ in 0..4 {
        let height = i.f32();
        let normal = if i.i32() == 0 { Vec3::axis_y() } else { vec3(i) };
        draw_submerged_volumes(renderer.clone(), RVec3::zero(), || {
            let surface = bodies.get_center_of_mass_position(id) + height * normal;
            let gravity = Vec3::new(0.0, -9.81, 0.0);
            bodies.apply_buoyancy_impulse(id, surface, normal, 1.1, 0.3, 0.05, Vec3::zero(), gravity, 1.0 / 60.0);
        });
        renderer.result(o);
    }
}

#[test]
fn draw_step() {
    let golden = Golden::load("phys.draw_step");
    golden.check("step", step);
    golden.check("submerged", submerged);
}

/// The lines of the frame: how many start near the origin, and how many near `far`.
fn lines_near(recorder: &DebugRendererRecorder, far: RVec3) -> [usize; 2] {
    recorder.end_frame();
    let bytes = recorder.take_bytes();
    let mut rest = bytes.as_slice();
    let commands: Vec<Command> = std::iter::from_fn(|| Command::read(&mut rest).unwrap()).collect();
    let Some(Command::EndFrame(frame)) = commands.last() else { panic!("one frame") };
    [RVec3::zero(), far].map(|center| frame.lines.iter().filter(|line| (line.from - center).length() < 5.0).count())
}

/// The base offset of a body does not stay for a later call, and a body of a system draws on every thread.
#[test]
fn the_buoyancy_of_a_body_draws_at_its_place() {
    let system = system(8);
    let far = position(100.0, 0.0, 0.0);
    let shape = Shape::from(SphereShape::new(1.0, None).unwrap());
    let body = BodyCreationSettings::new(shape.clone(), far, Quat::identity(), EMotionType::Dynamic, ObjectLayer(1));
    let bodies = system.get_body_interface();
    let id = bodies.create_body(&body).unwrap();
    let buoyancy = || {
        let gravity = Vec3::new(0.0, -9.81, 0.0);
        bodies.apply_buoyancy_impulse(id, far, Vec3::axis_y(), 1.1, 0.3, 0.05, Vec3::zero(), gravity, 1.0 / 60.0);
    };
    let surface = Plane::new(Vec3::axis_y(), 0.0);
    let direct = || shape.get_submerged_volume(Mat44::identity(), Vec3::one(), &surface);
    let recorder = Arc::new(DebugRendererRecorder::new());
    recorder.take_bytes();

    draw_submerged_volumes(recorder.clone(), RVec3::zero(), || {
        buoyancy();
        let [near_origin, near_body] = lines_near(&recorder, far);
        assert!(near_origin == 0 && near_body > 0);
        direct();
        let [near_origin, near_body] = lines_near(&recorder, far);
        assert!(near_origin > 0 && near_body == 0);
    });

    // Without the switch nothing is drawn, with it also on other threads
    let switches = DrawSwitches { submerged_volumes: true, ..DrawSwitches::default() };
    for switches in [DrawSwitches::default(), switches] {
        system.set_debug_renderer(Some(recorder.clone()), switches);
        std::thread::scope(|scope| {
            scope.spawn(buoyancy);
        });
        let [_, near_body] = lines_near(&recorder, far);
        assert_eq!(near_body > 0, switches.submerged_volumes);
    }
}
