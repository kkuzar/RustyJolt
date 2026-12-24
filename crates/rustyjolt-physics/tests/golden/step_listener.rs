// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Two step listeners that change bodies, a character and a ragdoll without locks, with 1 and 4 threads. See
//! `oracle/src/PhysStepListenerInterface.cpp`.
#![cfg_attr(not(feature = "double-precision"), expect(clippy::useless_conversion))] // `RVec3` to `Vec3`

use rustyjolt_core::{JobSystem, JobSystemSingleThreaded, JobSystemThreadPool};
use rustyjolt_math::*;
use rustyjolt_physics::*;
use rustyjolt_testkit::{Golden, Out};
use std::sync::atomic::{AtomicU32, Ordering::Relaxed};
use std::sync::{Arc, Mutex};

const NUM_BODIES: usize = 8;
const NUM_STEPS: u32 = 24;
/// Bodies apart from the others: one that sleeps and is activated, one that only the reset keeps awake, one that falls
/// asleep.
const NUM_RESTING: usize = 3;
const DELTA_TIME: f32 = 1.0 / 60.0;

struct Layers;

impl BroadPhaseLayerInterface for Layers {
    fn get_num_broad_phase_layers(&self) -> u32 {
        2
    }

    fn get_broad_phase_layer(&self, layer: ObjectLayer) -> BroadPhaseLayer {
        BroadPhaseLayer(layer.0 as u8 & 1)
    }
}

impl ObjectVsBroadPhaseLayerFilter for Layers {
    fn should_collide(&self, _: ObjectLayer, _: BroadPhaseLayer) -> bool {
        true
    }
}

impl ObjectLayerPairFilter for Layers {
    fn should_collide(&self, _: ObjectLayer, _: ObjectLayer) -> bool {
        true
    }
}

/// The numbers that a listener uses in a step.
struct Script(u32);

impl Script {
    fn next(&mut self) -> u32 {
        self.0 = self.0.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
        self.0 >> 8
    }

    fn value(&mut self) -> f32 {
        ((self.next() % 201) as i32 - 100) as f32 * 0.01
    }

    fn value3(&mut self) -> Vec3 {
        let [x, y, z] = [(); 3].map(|()| self.value());
        Vec3::new(x, y, z)
    }
}

struct World {
    seed: u32,
    bodies: [BodyID; NUM_BODIES],
    resting: [BodyID; NUM_RESTING],
    character: Mutex<Character>,
    ragdoll: Mutex<(Ragdoll, SkeletonPose)>,
}

/// One operation on a body through the interface without locks.
fn change_body(context: &StepListenerContext, id: BodyID, other: BodyID, script: &mut Script, may_sense: bool) {
    let bi = context.body_interface();
    let kind = script.next() % 26;
    let bits = script.next();
    let (v, w) = (script.value3(), script.value3());
    let activation = if bits & 1 != 0 { EActivation::Activate } else { EActivation::DontActivate };
    let motion = bi.get_motion_type(id);
    let com = bi.get_center_of_mass_position(id);
    match kind {
        0 => bi.set_linear_velocity(id, v),
        1 => bi.add_linear_velocity(id, 0.2 * v),
        2 => bi.set_angular_velocity(id, v),
        3 => bi.set_linear_and_angular_velocity(id, v, w),
        4 => bi.add_linear_and_angular_velocity(id, 0.2 * v, 0.2 * w),
        5 => bi.add_force(id, 5000.0 * v, activation),
        6 => bi.add_force_at(id, 5000.0 * v, com + 0.2 * w, activation),
        7 => bi.add_torque(id, 500.0 * v, activation),
        8 => bi.add_force_and_torque(id, 5000.0 * v, 500.0 * w, activation),
        9 => bi.add_impulse(id, 500.0 * v),
        10 => bi.add_impulse_at(id, 500.0 * v, com + 0.2 * w),
        11 => bi.add_angular_impulse(id, 100.0 * v),
        12 if motion != EMotionType::Static => {
            bi.move_kinematic(id, bi.get_position(id) + 0.05 * v, bi.get_rotation(id), DELTA_TIME);
        }
        12 => {}
        13 => bi.activate_body(id),
        14 => bi.reset_sleep_timer(id),
        15 => {
            let mut to = if motion == EMotionType::Dynamic { EMotionType::Kinematic } else { EMotionType::Dynamic };
            if bits & 4 != 0 && !bi.is_active(id) {
                to = EMotionType::Static;
            }
            bi.set_motion_type(id, to, activation);
        }
        16 => bi.set_object_layer(id, ObjectLayer(bi.get_object_layer(id).0 ^ 2)).unwrap(),
        17 => {
            bi.set_friction(id, v[0].abs());
            bi.set_restitution(id, v[1].abs());
            bi.set_gravity_factor(id, v[2]);
        }
        18 => {
            bi.set_max_linear_velocity(id, 1.0 + v[0].abs());
            bi.set_max_angular_velocity(id, 1.0 + v[1].abs());
        }
        19 => {
            if may_sense {
                bi.set_is_sensor(id, bits & 14 == 0);
            }
            bi.set_use_manifold_reduction(id, bits & 2 != 0);
            bi.set_user_data(id, bits.into());
            bi.invalidate_contact_cache(id);
        }
        20 => {
            let surface = RVec3::new(0.0, 2.0, 0.0);
            let gravity = context.gravity;
            bi.apply_buoyancy_impulse(id, surface, Vec3::axis_y(), 1.5, 0.3, 0.05, v, gravity, DELTA_TIME);
        }
        21 => {
            let arm = Vec3::from(bi.get_world_transform(id).get_translation() - com);
            let velocity = bi.get_point_velocity(id, com + v) + 0.5 * bi.get_linear_velocity(id) + 0.1 * arm;
            bi.set_linear_velocity(id, velocity);
        }
        22 if motion == EMotionType::Dynamic => {
            let spin = bi.get_inverse_inertia(id).multiply_3x3(v) + 0.5 * bi.get_angular_velocity(id);
            bi.set_angular_velocity(id, spin);
        }
        22 => {}
        23 => {
            let sub_group_id = bi.get_collision_group(id).group_id % 7;
            bi.set_collision_group(id, CollisionGroup { group_filter: None, group_id: bits % 5, sub_group_id });
        }
        24 => {
            let distance = DistanceConstraintSettings { point1: com, point2: com + v, ..Default::default() };
            let constraint = bi.create_constraint(&distance, id, other).unwrap();
            bi.set_linear_velocity(id, constraint.get_constraint_to_body2_matrix().get_translation());
        }
        _ => bi.activate_bodies(&[id]),
    }
}

fn change_character(context: &StepListenerContext, character: &mut Character, script: &mut Script) {
    let kind = script.next() % 8;
    let v = script.value3();
    match kind {
        0 => character.set_linear_velocity(context, v),
        1 => character.add_linear_velocity(context, 0.5 * v),
        2 => character.add_impulse(context, 500.0 * v),
        3 => character.set_linear_and_angular_velocity(context, v, Vec3::zero()),
        4 => character.activate(context),
        5 => character.set_layer(context, ObjectLayer(character.get_layer().0 ^ 2)).unwrap(),
        6 => {
            let arm = Vec3::from(character.get_position(context) - character.get_center_of_mass_position(context));
            let velocity = character.get_linear_velocity(context) + 0.1 * arm;
            character.set_linear_velocity(context, velocity);
        }
        _ => {
            let mut hits =
                AllHitCollisionCollector::<CollideShapeResult, CollisionCollectorTraitsCollideShape>::default();
            let (position, rotation) = character.get_position_and_rotation(context);
            let shape = character.get_shape().clone();
            character.check_collision(context, position, rotation, v, 0.2, &shape, position, &mut hits);
            character.add_linear_velocity(context, Vec3::new(0.0, 0.1 * hits.hits.len() as f32, 0.0));
        }
    }
    character.post_simulation(context, 0.1);
}

fn change_ragdoll(context: &StepListenerContext, (ragdoll, pose): &mut (Ragdoll, SkeletonPose), script: &mut Script) {
    let kind = script.next() % 9;
    let v = script.value3();
    match kind {
        0 => ragdoll.activate(context),
        1 => ragdoll.set_linear_and_angular_velocity(context, v, Vec3::new(0.0, v[0], 0.0)),
        2 => ragdoll.set_linear_velocity(context, v),
        3 => ragdoll.add_linear_velocity(context, 0.5 * v),
        4 => ragdoll.add_impulse(context, 100.0 * v),
        8 => ragdoll.set_group_id(context, script.next() % 4),
        5 => {
            ragdoll.get_pose(context, pose);
            pose.root_offset += 0.05 * v;
            ragdoll.drive_to_pose_using_kinematics(context, pose, DELTA_TIME);
        }
        6 => {
            ragdoll.get_pose(context, pose);
            pose.joint_matrices[1] = Mat44::rotation_z(v[2]) * pose.joint_matrices[1].get_rotation();
            pose.joint_matrices[1].set_translation(Vec3::new(0.7, 0.0, 0.0));
            pose.calculate_joint_states();
            ragdoll.drive_to_pose_using_motors(context, pose);
        }
        _ => {
            let (position, _) = ragdoll.get_root_transform(context);
            ragdoll.set_linear_velocity(context, Vec3::from(position) * -0.2);
        }
    }
}

struct Listener {
    world: Arc<World>,
    index: usize,
    step: AtomicU32,
}

impl PhysicsStepListener for Listener {
    fn on_step(&self, context: &StepListenerContext) {
        let step = self.step.fetch_add(1, Relaxed);
        let world = &self.world;
        let seed = world.seed.wrapping_add(step * 7919).wrapping_add(self.index as u32 * 104_729);
        let mut script = Script(seed);
        for i in self.index * 4..self.index * 4 + 4 {
            if script.next().is_multiple_of(2) {
                // The queries of the character in listener 0 skip sensors: only that listener changes what is one
                change_body(context, world.bodies[i], world.bodies[i ^ 1], &mut script, self.index == 0);
            }
        }
        if self.index == 0 {
            let bi = context.body_interface();
            // Just before each record, so that the body cannot fall asleep again
            if step % 6 == 5 {
                bi.activate_body(world.resting[0]);
            }
            bi.reset_sleep_timer(world.resting[1]);
        }
        if self.index == 0 {
            change_character(context, &mut world.character.lock().unwrap(), &mut script);
        } else {
            change_ragdoll(context, &mut world.ragdoll.lock().unwrap(), &mut script);
        }
    }
}

fn put_position(o: &mut Out, p: RVec3) {
    #[cfg(feature = "double-precision")]
    (0..3).for_each(|i| o.f64(p[i]));
    #[cfg(not(feature = "double-precision"))]
    (0..3).for_each(|i| o.f32(p[i]));
}

fn record(system: &PhysicsSystem, world: &World, o: &mut Out) {
    let bi = system.get_body_interface();
    let ragdoll = world.ragdoll.lock().unwrap();
    let character = world.character.lock().unwrap();
    let ids = world.bodies.iter().chain(&world.resting).copied().chain([character.get_body_id()]);
    for id in ids.chain(ragdoll.0.get_body_ids().iter().copied()) {
        let (position, rotation) = bi.get_position_and_rotation(id);
        put_position(o, position);
        (0..4).for_each(|i| o.f32(rotation.get_xyzw()[i]));
        let (linear, angular) = bi.get_linear_and_angular_velocity(id);
        (0..3).for_each(|i| o.f32(linear[i]));
        (0..3).for_each(|i| o.f32(angular[i]));
        o.u64(bi.get_user_data(id));
        let group = bi.get_collision_group(id);
        o.u32(group.group_id);
        o.u32(group.sub_group_id);
        let layer = u32::from(bi.get_object_layer(id).0);
        o.u32(u32::from(bi.is_active(id)) | (bi.get_motion_type(id) as u32) << 1 | layer << 3);
    }
    o.u32(character.get_ground_state() as u32);
    o.u32(character.get_ground_body_id().get_index_and_sequence_number());
}

fn world(system: &Arc<PhysicsSystem>, seed: u32) -> World {
    let bi = system.get_body_interface();
    let add = |shape: Shape, position, motion, layer, activation| {
        let layer = ObjectLayer(layer);
        let mut settings = BodyCreationSettings::new(shape, position, Quat::identity(), motion, layer);
        settings.allow_dynamic_or_kinematic = motion != EMotionType::Static;
        bi.create_and_add_body(&settings, activation).unwrap()
    };
    let floor = BoxShape::new(Vec3::new(20.0, 1.0, 20.0), DEFAULT_CONVEX_RADIUS, None).unwrap();
    add(floor.into(), RVec3::new(0.0, -1.0, 0.0), EMotionType::Static, 0, EActivation::DontActivate);
    let cube: Shape = BoxShape::new(Vec3::replicate(0.4), DEFAULT_CONVEX_RADIUS, None).unwrap().into();
    let bodies = std::array::from_fn(|i| {
        let x = Real::from((i % 4) as f32) * Real::from(0.9_f32) - Real::from(1.4_f32);
        let y = Real::from(0.4_f32) + Real::from((i / 4) as f32) * Real::from(0.8_f32);
        let motion = if i == 5 { EMotionType::Kinematic } else { EMotionType::Dynamic };
        let activation = if i % 3 == 0 { EActivation::DontActivate } else { EActivation::Activate };
        add(cube.clone(), RVec3::new(x, y, 0.0), motion, (i % 4) as u16, activation)
    });

    let resting = std::array::from_fn(|i| {
        let position = RVec3::new(Real::from((5 + 2 * i) as f32), Real::from(0.4_f32), 0.0);
        let activation = if i == 0 { EActivation::DontActivate } else { EActivation::Activate };
        add(cube.clone(), position, EMotionType::Dynamic, 0, activation)
    });

    let mut settings = CharacterSettings { layer: ObjectLayer(1), ..Default::default() };
    settings.base.shape = Some(CapsuleShape::new(0.5, 0.3, None).unwrap().into());
    let position = RVec3::new(0.0, Real::from(0.9_f32), 1.5);
    let character = Character::new(&settings, position, Quat::identity(), 0, system).unwrap();
    character.add_to_physics_system(system, EActivation::Activate).unwrap();

    let mut skeleton = Skeleton::default();
    let mut ragdoll = RagdollSettings::default();
    for i in 0..2 {
        let parent_joint_index = i - 1;
        skeleton.joints.push(Joint { name: i.to_string(), parent_name: String::new(), parent_joint_index });
        let x = Real::from(i as f32) * Real::from(0.7_f32) - 1.0;
        let shape = SphereShape::new(0.3, None).unwrap();
        let position = RVec3::new(x, 1.0, -1.5);
        let body = BodyCreationSettings::new(shape, position, Quat::identity(), EMotionType::Dynamic, ObjectLayer(1));
        let to_parent = (i > 0).then(|| {
            let mut hinge = HingeConstraintSettings::default();
            hinge.point1 = RVec3::new(Real::from(-0.65_f32), 1.0, -1.5);
            hinge.point2 = hinge.point1;
            (hinge.hinge_axis1, hinge.hinge_axis2) = (Vec3::axis_z(), Vec3::axis_z());
            (hinge.normal_axis1, hinge.normal_axis2) = (Vec3::axis_x(), Vec3::axis_x());
            Arc::new(hinge) as Arc<dyn TwoBodyConstraintSettings>
        });
        ragdoll.parts.push(Part { body, to_parent });
    }
    let skeleton = Arc::new(skeleton);
    ragdoll.skeleton = Some(skeleton.clone());
    ragdoll.calculate_body_index_to_constraint_index();
    ragdoll.calculate_constraint_index_to_body_idx_pair();
    let mut ragdoll = Arc::new(ragdoll).create_ragdoll(0, 0, system).unwrap();
    ragdoll.add_to_physics_system(system, EActivation::Activate).unwrap();
    let mut pose = SkeletonPose::default();
    pose.set_skeleton(skeleton);

    World { seed, bodies, resting, character: Mutex::new(character), ragdoll: Mutex::new((ragdoll, pose)) }
}

fn run(seed: u32, jobs: &Arc<dyn JobSystem>) -> Out {
    let system = Arc::new(
        PhysicsSystem::new(PhysicsSystemSettings {
            max_bodies: 32,
            num_body_mutexes: 0,
            max_body_pairs: 256,
            max_contact_constraints: 256,
            broad_phase_layer_interface: Arc::new(Layers),
            object_vs_broad_phase_layer_filter: Arc::new(Layers),
            object_layer_pair_filter: Arc::new(Layers),
        })
        .unwrap(),
    );
    let settings = PhysicsSettings {
        step_listeners_batch_size: 1,
        step_listener_batches_per_job: 1,
        time_before_sleep: 0.05,
        ..system.get_physics_settings()
    };
    system.set_physics_settings(settings);
    let world = Arc::new(world(&system, seed));
    for index in 0..2 {
        system.add_step_listener(Arc::new(Listener { world: world.clone(), index, step: AtomicU32::new(0) }));
    }
    let mut out = Out::default();
    for step in 1..=NUM_STEPS {
        assert_eq!(system.update(DELTA_TIME, 1, jobs), EPhysicsUpdateError::NONE);
        if step % 6 == 0 {
            record(&system, &world, &mut out);
        }
    }
    out
}

#[test]
fn step_listener() {
    let golden = Golden::load("phys.step_listener");
    let single: Arc<dyn JobSystem> = Arc::new(JobSystemSingleThreaded);
    // The pool stops its threads when it is dropped
    let threads = JobSystemThreadPool::new(Some(rustyjolt_testkit::workers(3))).unwrap();
    let pool = threads.job_system();
    for jobs in [single, pool] {
        golden.check("steps", |i, o| *o = run(i.u32(), &jobs));
    }
}
