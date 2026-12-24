// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Compares with C++, see `oracle/src/PhysSoftBodyUpdate.cpp`, and with other numbers of threads. Unit tests, because
//! the parallel update is private.

use super::*;
use crate::soft_body::Face;
use rustyjolt_geometry::Plane;
use rustyjolt_math::{Float3, Mat44, RVec3};
use rustyjolt_stream::{BinaryState, StreamIn};
use rustyjolt_testkit::{Golden, In, Out};
use std::cell::Cell;
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::sync::Barrier;

const LAYER: ObjectLayer = ObjectLayer(0);

struct Layers;

impl BroadPhaseLayerInterface for Layers {
    fn get_num_broad_phase_layers(&self) -> u32 {
        1
    }

    fn get_broad_phase_layer(&self, _: ObjectLayer) -> BroadPhaseLayer {
        BroadPhaseLayer(0)
    }
}

impl ObjectVsBroadPhaseLayerFilter for Layers {}
impl ObjectLayerPairFilter for Layers {}

fn new_system() -> PhysicsSystem {
    PhysicsSystem::new(PhysicsSystemSettings {
        max_bodies: 16,
        num_body_mutexes: 0,
        max_body_pairs: 16,
        max_contact_constraints: 16,
        broad_phase_layer_interface: Arc::new(Layers),
        object_vs_broad_phase_layer_filter: Arc::new(Layers),
        object_layer_pair_filter: Arc::new(Layers),
    })
    .unwrap()
}

fn vec3(i: &mut In) -> Vec3 {
    let [x, y, z] = i.f32s();
    Vec3::new(x, y, z)
}

fn quat(i: &mut In) -> Quat {
    let [x, y, z, w] = i.f32s();
    Quat::new(x, y, z, w)
}

fn transform(i: &mut In) -> Mat44 {
    let rotation = quat(i);
    Mat44::rotation_translation(rotation, vec3(i))
}

fn motion_type(i: &mut In) -> EMotionType {
    [EMotionType::Static, EMotionType::Kinematic, EMotionType::Dynamic][i.u32() as usize]
}

/// The number, or the other one when the oracle did not draw it.
fn number(i: &mut In, drawn: impl Fn(u32) -> bool, other: f32) -> f32 {
    if drawn(i.u32()) { i.f32() } else { other }
}

fn put(o: &mut Out, v: Vec3) {
    o.f32s(&[v[0], v[1], v[2]]);
}

#[test]
fn golden() {
    let golden = Golden::load("phys.soft_body_update");
    golden.check("collision", collision);
    golden.check("custom", custom);
    golden.check("large", |i, o| o.u32s(&run_large(&Large::read(i), 0)));
    // Each record with another number of threads
    let num_threads = Cell::new(0);
    golden.check("large", |i, o| {
        num_threads.set(num_threads.get() % 13 + 1);
        o.u32s(&run_large(&Large::read(i), num_threads.get()));
    });
}

/// The collision step alone, with given planes.
fn collision(i: &mut In, o: &mut Out) {
    let mut motion = SoftBodyMotionProperties::default();
    motion.vertex_radius = number(i, |n| n != 0, 0.0);
    let mut serial = Serial::default();
    let gravity = if i.u32() == 0 { Vec3::zero() } else { vec3(i) };
    let sub_step_delta_time = i.f32();
    for _ in 0..i.u32() {
        let center_of_mass_transform = transform(i);
        let motion_type = motion_type(i);
        let [inv_mass, friction, restitution, soft_body_inv_mass_scale] = [(); 4].map(|()| number(i, |n| n != 0, 0.0));
        let diagonal = vec3(i);
        let diagonal = if i.u32() == 0 { Vec3::zero() } else { diagonal };
        let rotation = Mat44::rotation(quat(i));
        let inv_inertia = rotation.multiply_3x3_mat(Mat44::scale(diagonal)).multiply_3x3_right_transposed(rotation);
        let (mut linear_velocity, mut angular_velocity) = (vec3(i), vec3(i));
        if i.u32() == 0 {
            (linear_velocity, angular_velocity) = (Vec3::zero(), Vec3::zero());
        }
        serial.bodies.shapes.push(CollidingShape {
            center_of_mass_transform,
            shapes: Vec::new(),
            body_id: BodyID::INVALID,
            motion_type,
            inv_mass,
            friction,
            restitution,
            soft_body_inv_mass_scale,
            update_velocities: false,
            inv_inertia,
            linear_velocity,
            angular_velocity,
            original_linear_velocity: linear_velocity,
            original_angular_velocity: angular_velocity,
        });
    }

    let mut previous_positions = Vec::new();
    for n in 0..i.u32() {
        let position = vec3(i);
        let previous = if i.u32() == 0 { position } else { position + vec3(i) };
        let velocity = vec3(i);
        let mut v = SoftBodyVertex::new(position, velocity, number(i, |n| n != 0, 0.0));
        let normal = vec3(i);
        v.collision_plane = Plane::new(normal, i.f32());
        let threshold = i.f32();
        if n % 2 != 0 {
            v.velocity = normal * (threshold * gravity.length() * sub_step_delta_time);
        }
        match i.u32() {
            0 => v.mark_ccd_contact(BodyID::new(n), v.collision_plane),
            1 => {}
            _ => v.colliding_shape_index = i.i32(),
        }
        if v.colliding_shape_index >= 0 {
            let (plane, shape) = (v.collision_plane, v.colliding_shape_index);
            serial.hits.push(VertexHit { vertex: motion.vertices.len() as u32, plane, shape, has_contact: false });
        }
        motion.vertices.push(v);
        previous_positions.push(previous);
    }
    let rods: Vec<_> = (0..i.u32()).map(|_| (quat(i), quat(i))).collect();
    let (rods, previous): (Vec<_>, _) = rods.into_iter().unzip();
    serial.previous_rotations = previous;
    serial.angular_velocities = vec![Vec3::zero(); rods.len()];

    let context = ConstraintContext { motion: &motion, sub_step_delta_time, next_iteration: 1 };
    // As after an iteration
    let has_velocity = vec![false; previous_positions.len()];
    let mut flat = FlatStorage { previous_positions, has_velocity, ..FlatStorage::new(&motion.vertices, rods) };
    apply_collision_constraints(&context, gravity, &mut flat.as_flat(), &mut serial);
    update_velocities(&context, flat.as_flat());
    let mut has_contact: Vec<_> = motion.vertices.iter().map(|v| v.has_contact).collect();
    serial.hits.iter().for_each(|hit| has_contact[hit.vertex as usize] |= hit.has_contact);

    for ((has_contact, &position), &velocity) in has_contact.into_iter().zip(&flat.positions).zip(&flat.velocities) {
        put(o, position.into());
        put(o, velocity);
        o.u32(has_contact.into());
    }
    for s in &serial.bodies.shapes {
        put(o, s.linear_velocity);
        put(o, s.angular_velocity);
        o.u32(s.update_velocities.into());
    }
    serial.angular_velocities.iter().for_each(|&v| put(o, v));
    o.u32(serial.need_contact_callback.into());
}

/// `sState` of the oracle.
fn state(body: BodyRef) -> Vec<u32> {
    let mut state = StateRecorder::default();
    body.save_state(&mut state).unwrap();
    let mut words = Vec::new();
    for chunk in state.get_data().chunks(4) {
        let mut word = [0; 4];
        word[..chunk.len()].copy_from_slice(chunk);
        let value = f32::from_le_bytes(word);
        words.push(if value.is_nan() { 0x7fc0_0000 } else { value.to_bits() });
    }
    let bounds = body.get_world_space_bounds();
    words.extend([bounds.min, bounds.max].iter().flat_map(|v| [v[0], v[1], v[2]]).map(f32::to_bits));
    words
}

/// The listener of the oracle. The user data of a body is what it does with it.
#[derive(Default)]
struct Listener(Mutex<Vec<u32>>);

impl SoftBodyContactListener for Listener {
    fn on_soft_body_contact_validate(
        &self,
        _: Option<StepContext>,
        _: BodyRef,
        other_body: BodyRef,
        settings: &mut SoftBodyContactSettings,
    ) -> SoftBodyValidateResult {
        match other_body.get_user_data() {
            1 => settings.inv_mass_scale1 = 0.5,
            2 => (settings.inv_mass_scale2, settings.inv_inertia_scale2) = (0.25, 0.25),
            3 => return SoftBodyValidateResult::RejectContact,
            _ => {}
        }
        SoftBodyValidateResult::AcceptContact
    }

    fn on_soft_body_contact_added(&self, _: Option<StepContext>, soft_body: BodyRef, manifold: &SoftBodyManifold) {
        fn put(log: &mut Vec<u32>, v: Vec3) {
            log.extend([v[0], v[1], v[2]].map(f32::to_bits));
        }
        let log = &mut *lock(&self.0);
        put(log, soft_body.get_linear_velocity());
        let motion = soft_body.get_soft_body().unwrap();
        put(log, motion.get_local_bounds().min);
        put(log, motion.get_vertex(0).position);
        for v in manifold.get_vertices() {
            log.push(manifold.has_contact(v).into());
            put(log, v.position);
            put(log, v.velocity);
            if manifold.has_contact(v) {
                log.push(manifold.get_contact_body_id(v).get_index_and_sequence_number());
                put(log, manifold.get_local_contact_point(v));
                put(log, manifold.get_contact_normal(v));
            }
        }
        let sensors = 0..manifold.get_num_sensor_contacts();
        log.extend(sensors.map(|s| manifold.get_sensor_contact_body_id(s).get_index_and_sequence_number()));
    }
}

fn put_transform(o: &mut Out, transform: RMat44) {
    for c in 0..3 {
        let column = transform.get_column4(c);
        o.f32s(&[column.get_x(), column.get_y(), column.get_z(), column.get_w()]);
    }
    let translation = transform.get_translation();
    #[cfg(feature = "double-precision")]
    o.f64s(&[translation[0], translation[1], translation[2]]);
    #[cfg(not(feature = "double-precision"))]
    {
        put(o, translation);
        o.f32(transform.get_column4(3).get_w());
    }
}

/// Changes the soft body.
fn with_soft_body(system: &PhysicsSystem, id: BodyID, f: impl FnOnce(&mut SoftBodyMotionProperties, RMat44)) {
    let mut lock = system.get_body_lock_interface().write(id).unwrap();
    let mut body = lock.body();
    let transform = body.as_ref().get_center_of_mass_transform();
    f(&mut body.get_soft_body_mut().unwrap(), transform);
}

/// Custom updates of a small soft body between other bodies.
fn custom(i: &mut In, o: &mut Out) {
    let system = new_system();
    system.set_gravity(if i.u32() == 0 { Vec3::zero() } else { vec3(i) });
    let settings = PhysicsSettings { point_velocity_sleep_threshold: i.f32(), ..Default::default() };
    system.set_physics_settings(settings);
    let (bi, locks) = (system.get_body_interface(), system.get_body_lock_interface());

    i.u32(); // The seed of the oracle
    let length = i.u32() as usize;
    let bytes: Vec<u8> = (0..length.div_ceil(4)).flat_map(|_| i.u32().to_le_bytes()).collect();
    let mut settings = SoftBodySharedSettings::default();
    settings.restore_binary_state(&mut StreamIn::without_factory(&mut &bytes[..length])).unwrap();
    let has_skin = !settings.skinned_constraints.is_empty();

    let base = if i.u32() == 0 { RVec3::new(10000.0, -10000.0, 10000.0) } else { RVec3::zero() };
    let rotation = quat(i);
    let make_rotation_identity = i.u32() != 0;
    let num_iterations = i.u32();
    let linear_damping = number(i, |n| n == 0, 0.1);
    let max_linear_velocity = number(i, |n| n == 0, 500.0);
    let [restitution, friction] = i.f32s();
    let pressure = number(i, |n| n == 0, 0.0);
    let gravity_factor = i.f32();
    let vertex_radius = number(i, |n| n == 0, 0.0);
    let update_position = i.u32() != 0;
    let allow_sleeping = i.u32() != 0;
    let creation = SoftBodyCreationSettings {
        make_rotation_identity,
        num_iterations,
        linear_damping,
        max_linear_velocity,
        restitution,
        friction,
        pressure,
        gravity_factor,
        vertex_radius,
        update_position,
        allow_sleeping,
        ..SoftBodyCreationSettings::new(Arc::new(settings), base, rotation, LAYER)
    };
    let id = bi.create_soft_body(&creation).unwrap();
    if i.u32() != 0 {
        bi.add_body(id, EActivation::Activate).unwrap();
    }

    let others: Vec<BodyID> = (0..i.u32())
        .map(|_| {
            let shape = match i.u32() {
                0 | 1 => SphereShapeSettings::new(i.f32(), None).create(),
                2 => BoxShapeSettings::new(vec3(i), 0.05, None).create(),
                _ => {
                    let mut compound = StaticCompoundShapeSettings::default();
                    for _ in 0..3 {
                        let (position, rotation) = (vec3(i), quat(i));
                        let child = BoxShapeSettings::new(vec3(i), 0.05, None).create().unwrap();
                        compound.base.add_shape(position, rotation, child, 0);
                    }
                    compound.create()
                }
            };
            let position = base + vec3(i);
            let rotation = quat(i);
            let mut other = BodyCreationSettings::new(shape.unwrap(), position, rotation, motion_type(i), LAYER);
            if other.motion_type != EMotionType::Static {
                other.linear_velocity = vec3(i);
                other.angular_velocity = vec3(i);
            }
            other.is_sensor = i.u32() == 0;
            [other.friction, other.restitution] = i.f32s();
            other.user_data = i.u32().into();
            let activation = if i.u32() != 0 { EActivation::Activate } else { EActivation::DontActivate };
            bi.create_and_add_body(&other, activation).unwrap()
        })
        .collect();

    let listener = Arc::new(Listener::default());
    let skin = |i: &mut In, hard: Option<bool>| {
        let hard = hard.unwrap_or_else(|| i.u32() == 0);
        let joint = transform(i);
        with_soft_body(&system, id, |motion, com| motion.skin_vertices(com, &[joint], hard).unwrap());
    };
    if has_skin {
        skin(i, Some(true));
    }

    for _ in 0..i.u32() {
        let listen = i.u32() != 0;
        system.set_soft_body_contact_listener(listen.then(|| listener.clone() as _));
        if has_skin && i.u32() != 0 {
            skin(i, None);
        }
        match i.u32() {
            0 => locks.write(id).unwrap().body().as_step().add_force(vec3(i)),
            1 => with_soft_body(&system, id, |motion, _| {
                motion.set_num_iterations(i.u32());
                motion.set_pressure(i.f32());
                motion.set_enable_skin_constraints(i.u32() != 0);
                motion.set_skinned_max_distance_multiplier(i.f32());
            }),
            2 => with_soft_body(&system, id, |motion, _| {
                let vertex = i.u32();
                let normal = vec3(i);
                let plane = Plane::new(normal, i.f32());
                motion.get_vertex_mut(vertex).mark_ccd_contact(BodyID::with_sequence_number(5, 1), plane);
                if i.u32() != 0 {
                    motion.request_contact_callback();
                }
            }),
            3 => with_soft_body(&system, id, |motion, _| motion.get_vertex_mut(0).velocity = vec3(i)),
            _ => {}
        }
        system.custom_update_soft_body(id, i.f32()).unwrap();

        let lock_soft_body = locks.read(id).unwrap();
        o.u32s(&state(lock_soft_body.body()));
        let motion = lock_soft_body.body().get_soft_body().unwrap();
        put_transform(o, motion.get_skinned_vertex_transform());
        o.u32(motion.need_contact_callback.into());
        drop(lock_soft_body);
        for &other in &others {
            put(o, bi.get_linear_velocity(other));
            put(o, bi.get_angular_velocity(other));
            o.u32(bi.is_active(other).into());
        }
        let log = std::mem::take(&mut *lock(&listener.0));
        o.u32(log.len() as u32);
        o.u32s(&log);
    }
}

/// What `sLarge` of the oracle draws.
#[derive(Clone)]
struct Large {
    num_x: u32,
    num_z: u32,
    is_fixed: bool,
    compliance: f32,
    bend_compliance: f32,
    lra: ELRAType,
    bend: EBendType,
    pressure: f32,
    sphere_offset: Vec3,
}

impl Large {
    fn read(i: &mut In) -> Self {
        let [mut num_x, mut num_z, kind] = i.u32s();
        if kind == 0 {
            (num_x, num_z) = (50, 44);
        }
        Self {
            num_x,
            num_z,
            is_fixed: i.u32() != 0,
            compliance: i.f32(),
            bend_compliance: i.f32(),
            lra: [ELRAType::None, ELRAType::EuclideanDistance, ELRAType::GeodesicDistance][i.u32() as usize],
            bend: [EBendType::None, EBendType::Distance, EBendType::Dihedral][i.u32() as usize],
            pressure: i.f32(),
            sphere_offset: vec3(i),
        }
    }
}

/// A cloth with all constraints.
fn large_settings(large: &Large) -> SoftBodySharedSettings {
    let &Large { num_x: nx, num_z: nz, compliance, bend_compliance, lra, bend, .. } = large;
    let mut s = SoftBodySharedSettings::default();
    for z in 0..nz {
        for x in 0..nx {
            let position = Float3::new(0.1 * x as f32, 0.02 * ((7 * x + 3 * z) % 5) as f32, 0.1 * z as f32);
            let inv_mass = 1.0 + ((x + z) % 3) as f32;
            s.vertices.push(SoftBodySharedSettingsVertex::new(position, Float3::default(), inv_mass));
        }
    }
    if large.is_fixed {
        s.vertices[0].inv_mass = 0.0;
        s.vertices[nx as usize - 1].inv_mass = 0.0;
    }
    for z in 0..nz - 1 {
        for x in 0..nx - 1 {
            let v = x + z * nx;
            s.add_face(Face::new(v, v + nx, v + nx + 1, 0));
            s.add_face(Face::new(v, v + nx + 1, v + 1, 0));
        }
    }
    let attributes = VertexAttributes::new(compliance, compliance, bend_compliance, lra, 1.0);
    s.create_constraints(&[attributes], bend, 8.0_f32.to_radians()).unwrap();
    for z in (0..nz - 1).step_by(4) {
        for x in (0..nx - 1).step_by(3) {
            let v = x + z * nx;
            s.volume_constraints.push(Volume::new(v, v + 1, v + nx, v + nx + 1, 1.0e-4));
        }
    }
    s.calculate_volume_constraint_volumes().unwrap();
    for z in (0..nz).step_by(3) {
        for x in 0..nx - 1 {
            if x > 0 {
                let rod = s.rod_stretch_shear_constraints.len() as u32;
                s.rod_bend_twist_constraints.push(RodBendTwist::new(rod - 1, rod, 1.0e-3));
            }
            s.rod_stretch_shear_constraints.push(RodStretchShear::new(x + z * nx, x + 1 + z * nx, 1.0e-4));
        }
    }
    s.calculate_rod_properties().unwrap();
    s.inv_bind_matrices.push(InvBind::new(0, Mat44::identity()));
    for v in 0..nx * nz {
        let mut skinned = Skinned::new(v, 0.3, 0.2, 5.0);
        skinned.weights[0] = SkinWeight::new(0, 1.0);
        s.skinned_constraints.push(skinned);
    }
    s.calculate_skinned_constraint_normals().unwrap();
    s.optimize().unwrap();
    s
}

/// The same as `custom_update_soft_body` for a body with one other body, on some threads and with the storage of a step.
fn update_on_threads(system: &PhysicsSystem, id: BodyID, other: BodyID, delta_time: f32, num_threads: usize) {
    let locks = system.get_body_lock_interface();
    let update = {
        let lock = locks.read_multi(&[id, other]);
        let read = &mut |body, f: &mut dyn FnMut(BodyRef, BodyRef)| {
            assert_eq!(body, other);
            f(lock.body(0).unwrap(), lock.body(1).unwrap());
        };
        let update = SoftBodyUpdate::new(lock.body(0).unwrap(), system.get_gravity(), delta_time);
        let search = CollisionSearch {
            context: None,
            center_of_mass_transform: update.center_of_mass_transform,
            broad_phase: system.get_broad_phase_query(),
            broad_phase_layer_filter: &system.get_default_broad_phase_layer_filter(LAYER),
            object_layer_filter: &system.get_default_layer_filter(LAYER),
            sim_shape_filter: None,
            combine_friction: system.get_combine_friction(),
            combine_restitution: system.get_combine_restitution(),
            listener: None,
        };
        update.determine_colliding_shapes(&search, read);
        update
    };
    let settings = &PhysicsSettings::default();
    let lock = locks.read(id).unwrap();
    let start = Barrier::new(num_threads);
    std::thread::scope(|scope| {
        for _ in 0..num_threads {
            scope.spawn(|| {
                start.wait();
                let body = BodyStep::new(lock.body());
                while update.parallel_update(body, None, None, settings) != EStatus::Done {
                    std::thread::yield_now();
                }
            });
        }
    });
    drop(lock);
    let bi = system.get_body_interface();
    for &(body, linear, angular) in update.get_velocity_changes() {
        bi.add_linear_and_angular_velocity(body, linear, angular);
    }
    bi.set_position(id, bi.get_position(id) + update.get_delta_position(), EActivation::DontActivate);
}

/// Many updates of a large body with many groups. `num_threads` is 0 for `custom_update_soft_body`.
fn run_large(large: &Large, num_threads: usize) -> Vec<u32> {
    let settings = large_settings(large);
    let mut out = vec![settings.update_groups.len() as u32];

    let system = new_system();
    let bi = system.get_body_interface();
    let mut creation = SoftBodyCreationSettings::new(Arc::new(settings), RVec3::zero(), Quat::identity(), LAYER);
    creation.pressure = large.pressure;
    creation.vertex_radius = 0.01;
    let id = bi.create_soft_body(&creation).unwrap();
    let position = Vec3::new(0.05 * large.num_x as f32, -0.4, 0.05 * large.num_z as f32) + large.sphere_offset;
    let shape = SphereShapeSettings::new(0.5, None).create().unwrap();
    let position = RVec3::zero() + position;
    let sphere = BodyCreationSettings::new(shape, position, Quat::identity(), EMotionType::Dynamic, LAYER);
    let other = bi.create_and_add_body(&sphere, EActivation::Activate).unwrap();

    for n in 0..20 {
        let joint = Mat44::translation(Vec3::new(0.0, -0.01 * n as f32, 0.0));
        with_soft_body(&system, id, |motion, _| motion.skin_vertices(RMat44::identity(), &[joint], n == 0).unwrap());
        if num_threads == 0 {
            system.custom_update_soft_body(id, 1.0 / 60.0).unwrap();
        } else {
            update_on_threads(&system, id, other, 1.0 / 60.0, num_threads);
        }
        let words = state(system.get_body_lock_interface().read(id).unwrap().body());
        out.push(words.iter().fold(2_166_136_261, |hash, word| (hash ^ word).wrapping_mul(16_777_619)));
        let velocity = bi.get_linear_velocity(other);
        out.extend([velocity[0], velocity[1], velocity[2]].map(f32::to_bits));
    }
    out
}

/// The golden file has the result of C++ for bodies as this one.
#[test]
fn the_number_of_threads_does_not_matter() {
    let large = Large {
        num_x: 50,
        num_z: 44,
        is_fixed: true,
        compliance: 1.0e-5,
        bend_compliance: 1.0e-4,
        lra: ELRAType::EuclideanDistance,
        bend: EBendType::Dihedral,
        pressure: 0.5,
        sphere_offset: Vec3::zero(),
    };
    let expected = run_large(&large, 0);
    assert!(expected[0] > 6, "more than 5 parallel groups");
    assert_ne!(expected[expected.len() - 2], (-9.81_f32).to_bits(), "the sphere is hit");
    for num_threads in 1..=13 {
        assert_eq!(run_large(&large, num_threads), expected, "{num_threads} threads");
    }
}

struct Panics;

impl SoftBodyContactListener for Panics {
    fn on_soft_body_contact_added(&self, _: Option<StepContext>, _: BodyRef, _: &SoftBodyManifold) {
        panic!("from the listener");
    }
}

/// The other threads do not wait for a lock, and the body can be used again.
#[test]
fn a_panic_in_the_listener() {
    let large = Large {
        num_x: 24,
        num_z: 24,
        is_fixed: false,
        compliance: 0.0,
        bend_compliance: 0.0,
        lra: ELRAType::None,
        bend: EBendType::None,
        pressure: 0.0,
        sphere_offset: Vec3::zero(),
    };
    let system = new_system();
    let bi = system.get_body_interface();
    let creation =
        SoftBodyCreationSettings::new(Arc::new(large_settings(&large)), RVec3::zero(), Quat::identity(), LAYER);
    let id = bi.create_soft_body(&creation).unwrap();
    with_soft_body(&system, id, |motion, com| {
        motion.skin_vertices(com, &[Mat44::identity()], true).unwrap();
        motion.request_contact_callback();
    });

    let lock = system.get_body_lock_interface().read(id).unwrap();
    let update = SoftBodyUpdate::new(lock.body(), Vec3::zero(), 0.02);
    let num_panics = Mutex::new(0);
    std::thread::scope(|scope| {
        for _ in 0..4 {
            scope.spawn(|| {
                let body = BodyStep::new(lock.body());
                for _ in 0..1000 {
                    let run = || update.parallel_update(body, None, Some(&Panics), &PhysicsSettings::default());
                    match catch_unwind(AssertUnwindSafe(run)) {
                        Ok(status) => assert_ne!(status, EStatus::Done),
                        Err(_) => *num_panics.lock().unwrap() += 1,
                    }
                    std::thread::yield_now();
                }
            });
        }
    });
    assert_eq!(*num_panics.lock().unwrap(), 1);
    drop(lock);

    system.set_soft_body_contact_listener(Some(Arc::new(Panics)));
    assert!(catch_unwind(AssertUnwindSafe(|| system.custom_update_soft_body(id, 0.02))).is_err());
    system.set_soft_body_contact_listener(None);
    let position = bi.get_position(id);
    system.custom_update_soft_body(id, 0.02).unwrap();
    assert_ne!(bi.get_position(id), position);
}

#[test]
fn wrong_arguments_of_a_custom_update() {
    let system = new_system();
    let bi = system.get_body_interface();
    let shape = SphereShapeSettings::new(0.5, None).create().unwrap();
    let sphere = BodyCreationSettings::new(shape, RVec3::zero(), Quat::identity(), EMotionType::Dynamic, LAYER);
    let rigid = bi.create_body(&sphere).unwrap();
    assert!(system.custom_update_soft_body(rigid, 0.02).is_err());
    assert!(system.custom_update_soft_body(BodyID::INVALID, 0.02).is_err());
    let mut settings = SoftBodySharedSettings::create_cube(2, 1.0).unwrap();
    settings.optimize().unwrap();
    let creation = SoftBodyCreationSettings::new(Arc::new(settings), RVec3::zero(), Quat::identity(), LAYER);
    let soft = bi.create_soft_body(&creation).unwrap();
    for delta_time in [0.0, -1.0, f32::NAN, f32::INFINITY] {
        assert!(system.custom_update_soft_body(soft, delta_time).is_err());
    }
    assert_eq!(system.custom_update_soft_body(soft, 0.02), Ok(()));
}

/// The settings do not allow this, but the update must end.
#[test]
fn a_body_without_vertices_and_groups() {
    let system = new_system();
    let mut settings = SoftBodySharedSettings::create_cube(2, 1.0).unwrap();
    settings.optimize().unwrap();
    let creation = SoftBodyCreationSettings::new(Arc::new(settings), RVec3::zero(), Quat::identity(), LAYER);
    let id = system.get_body_interface().create_soft_body(&creation).unwrap();
    with_soft_body(&system, id, |motion, _| *motion = SoftBodyMotionProperties::default());
    system.custom_update_soft_body(id, 0.02).unwrap();
    assert_eq!(system.get_body_interface().get_position(id), RVec3::zero());
    let lock = system.get_body_lock_interface().read(id).unwrap();
    let update = SoftBodyUpdate::new(lock.body(), Vec3::zero(), 0.02);
    let status = update.parallel_update(BodyStep::new(lock.body()), None, None, &PhysicsSettings::default());
    assert_eq!((status, update.get_velocity_changes()), (EStatus::Done, &[][..]));
}

/// A body keeps its rod states when it gets settings without rods. More than one chunk must hold them all.
#[test]
fn rod_states_without_rods() {
    let large = Large {
        num_x: 50,
        num_z: 44,
        is_fixed: false,
        compliance: 0.0,
        bend_compliance: 0.0,
        lra: ELRAType::None,
        bend: EBendType::None,
        pressure: 0.0,
        sphere_offset: Vec3::zero(),
    };
    let settings = large_settings(&large);
    let mut without_rods = settings.clone();
    without_rods.rod_stretch_shear_constraints.clear();
    without_rods.rod_bend_twist_constraints.clear();
    without_rods.optimize().unwrap();
    assert!(without_rods.update_groups.len() > 2);

    let creation = |settings| SoftBodyCreationSettings::new(Arc::new(settings), RVec3::zero(), Quat::identity(), LAYER);
    let (first, second) = (creation(settings), creation(without_rods));
    let run = |num_threads| {
        let system = new_system();
        let bi = system.get_body_interface();
        let id = bi.create_soft_body(&first).unwrap();
        // Hit by nothing
        let sphere = SphereShapeSettings::new(0.5, None).create().unwrap();
        let position = RVec3::new(100.0, 0.0, 0.0);
        let sphere = BodyCreationSettings::new(sphere, position, Quat::identity(), EMotionType::Dynamic, LAYER);
        let other = bi.create_body(&sphere).unwrap();
        let mut lock = system.get_body_lock_interface().write(id).unwrap();
        lock.body().apply_soft_body_creation_settings(&second, &Layers).unwrap();
        drop(lock);
        with_soft_body(&system, id, |motion, com| {
            motion.skin_vertices(com, &[Mat44::identity()], true).unwrap();
            assert!(!motion.rod_states.is_empty());
            for (rod, n) in motion.rod_states.iter_mut().zip(0..) {
                rod.angular_velocity = Vec3::new(1.0, 0.01 * n as f32, 0.0);
            }
        });
        if num_threads == 0 {
            system.custom_update_soft_body(id, 0.02).unwrap();
        } else {
            update_on_threads(&system, id, other, 0.02, num_threads);
        }
        state(system.get_body_lock_interface().read(id).unwrap().body())
    };
    assert_eq!(run(1), run(0));
    assert_eq!(run(3), run(0));
}

/// The body falls: only the first update is slow enough for the sleep timer.
#[test]
fn the_sleep_timer_starts_again() {
    let system = new_system();
    let mut settings = SoftBodySharedSettings::create_cube(2, 1.0).unwrap();
    settings.optimize().unwrap();
    let mut creation = SoftBodyCreationSettings::new(Arc::new(settings), RVec3::zero(), Quat::identity(), LAYER);
    creation.update_position = false; // `set_position` also starts the timer again
    let sleep = [(1, true), (2, true), (1, false)].map(|(num_updates, allow_sleeping)| {
        creation.allow_sleeping = allow_sleeping;
        let id = system.get_body_interface().create_soft_body(&creation).unwrap();
        for _ in 0..num_updates {
            system.custom_update_soft_body(id, 1.0 / 60.0).unwrap();
        }
        let mut lock = system.get_body_lock_interface().write(id).unwrap();
        lock.body().as_step().accumulate_sleep_time(0.01, 0.02)
    });
    assert_eq!(sleep, [ECanSleep::CanSleep, ECanSleep::CannotSleep, ECanSleep::CannotSleep]);
}

/// Without friction, a velocity along the normal has no tangential part to divide by, and two bodies without an inverse
/// mass have no response.
#[test]
fn collisions_that_would_divide_zero_by_zero() {
    let down = Vec3::new(0.0, -1.0, 0.0);
    for (motion_type, scale, expected) in [
        (EMotionType::Static, 1.0, Vec3::zero()),
        (EMotionType::Dynamic, 1.0, Vec3::zero()),
        (EMotionType::Dynamic, 0.0, down),
    ] {
        let hit = VertexHit { vertex: 0, plane: Plane::new(-down, 0.0), shape: 0, has_contact: false };
        let mut serial = Serial { hits: vec![hit], ..Default::default() };
        serial.bodies.shapes.push(CollidingShape {
            center_of_mass_transform: Mat44::identity(),
            shapes: Vec::new(),
            body_id: BodyID::INVALID,
            motion_type,
            inv_mass: 0.0,
            friction: 0.0,
            restitution: 0.0,
            soft_body_inv_mass_scale: scale,
            update_velocities: false,
            inv_inertia: Mat44::zero(),
            linear_velocity: Vec3::zero(),
            angular_velocity: Vec3::zero(),
            original_linear_velocity: Vec3::zero(),
            original_angular_velocity: Vec3::zero(),
        });
        let mut motion = SoftBodyMotionProperties::default();
        motion.vertices = vec![SoftBodyVertex::new(down, Vec3::zero(), 1.0)];
        let context = ConstraintContext { motion: &motion, sub_step_delta_time: 1.0, next_iteration: 1 };
        let mut flat = FlatStorage::new(&motion.vertices, Vec::new());
        apply_collision_constraints(&context, Vec3::zero(), &mut flat.as_flat(), &mut serial);
        assert_eq!(flat.velocities[0], expected, "{motion_type:?} {scale}");
    }
}
