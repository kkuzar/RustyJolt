// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Runs the scenes of `oracle/scenes` as `oracle/src/SceneFile.h` and `oracle/src/Trace.cpp` do.

mod scene_constraints;

use rustyjolt_core::sync::{AtomicU32, Ordering::Relaxed};
use rustyjolt_core::{HASH_SEED, JobSystem, JobSystemThreadPool, quick_sort};
use rustyjolt_geometry::{IndexedTriangle, Plane};
use rustyjolt_math::{Float3, Quat, RVec3, Real, Vec3};
use rustyjolt_physics::*;
use rustyjolt_stream::BinaryState;
use rustyjolt_testkit::Trace;
use std::str::FromStr;
use std::sync::{Arc, Mutex};

mod scene_character;
mod scene_character_virtual;
mod scene_ragdoll;
mod scene_vehicle;
mod scene_vehicle_motorcycle;
mod scene_vehicle_tracked;
mod scene_vehicle_wheeled;

/// The commands and objects of one kind, in a file of their own.
trait SceneGroup {
    /// Executes a command of this group. `false` for a command of another one, then the line must not be read.
    fn execute(
        &mut self,
        _command: &str,
        _system: &PhysicsSystem,
        _bodies: &mut Vec<BodyID>,
        _line: &mut Line,
    ) -> bool {
        false
    }

    fn before_update(&mut self, _system: &PhysicsSystem, _delta_time: f32) {}

    fn after_update(&mut self, _system: &PhysicsSystem) {}

    /// Adds the state that is not in `save_state` to the hash.
    fn hash(&self, hash: u64) -> u64 {
        hash
    }
}

const NON_MOVING: ObjectLayer = ObjectLayer(0);
const MOVING: ObjectLayer = ObjectLayer(1);

#[path = "logging_soft_body_contact_listener.rs"]
mod logging_soft_body_contact_listener;
#[path = "scene_soft_body.rs"]
mod scene_soft_body;

/// `PerformanceTest/Layers.h`: layer 0 does not move and collides only with layer 1. The broad phase layers are the
/// same.
pub struct Layers;

impl BroadPhaseLayerInterface for Layers {
    fn get_num_broad_phase_layers(&self) -> u32 {
        2
    }

    fn get_broad_phase_layer(&self, layer: ObjectLayer) -> BroadPhaseLayer {
        BroadPhaseLayer(layer.0 as u8)
    }
}

impl ObjectVsBroadPhaseLayerFilter for Layers {
    fn should_collide(&self, layer1: ObjectLayer, layer2: BroadPhaseLayer) -> bool {
        layer1 == MOVING || layer2.0 == 1
    }
}

impl ObjectLayerPairFilter for Layers {
    fn should_collide(&self, layer1: ObjectLayer, layer2: ObjectLayer) -> bool {
        layer1 == MOVING || layer2 == MOVING
    }
}

/// A world with these layers.
pub fn system([max_bodies, max_body_pairs, max_contact_constraints]: [u32; 3]) -> PhysicsSystem {
    let settings = PhysicsSystemSettings {
        max_bodies,
        num_body_mutexes: 0,
        max_body_pairs,
        max_contact_constraints,
        broad_phase_layer_interface: Arc::new(Layers),
        object_vs_broad_phase_layer_filter: Arc::new(Layers),
        object_layer_pair_filter: Arc::new(Layers),
    };
    PhysicsSystem::new(settings).unwrap()
}

/// Jobs for this number of threads, the calling one included.
pub fn jobs(num_threads: usize) -> Jobs {
    let pool = JobSystemThreadPool::new(Some(rustyjolt_testkit::workers(num_threads - 1))).unwrap();
    Jobs { jobs: pool.job_system(), _pool: pool }
}

/// A job system with its threads, which stop when the pool is dropped.
pub struct Jobs {
    jobs: Arc<dyn JobSystem>,
    _pool: JobSystemThreadPool,
}

impl std::ops::Deref for Jobs {
    type Target = Arc<dyn JobSystem>;

    fn deref(&self) -> &Self::Target {
        &self.jobs
    }
}

/// The callbacks of a step, see `CallbackLog` in `Trace.cpp`.
#[derive(Default)]
struct CallbackLog {
    entries: Mutex<Vec<Vec<u32>>>,
    change_contacts: bool,
}

impl CallbackLog {
    fn add(&self, entry: Vec<u32>) {
        self.entries.lock().unwrap().push(entry);
    }

    fn add_manifold(&self, kind: u32, ids: [BodyID; 2], manifold: &ContactManifold, settings: &ContactSettings) {
        let mut o = pair(kind, ids, [manifold.sub_shape_id1, manifold.sub_shape_id2]);
        push_rvec3(&mut o, manifold.base_offset);
        push_vec3(&mut o, manifold.world_space_normal);
        push(&mut o, manifold.penetration_depth);
        o.push(manifold.relative_contact_points_on1.len() as u32);
        let points = manifold.relative_contact_points_on1.iter().chain(manifold.relative_contact_points_on2.iter());
        points.for_each(|&point| push_vec3(&mut o, point));
        for value in [
            settings.combined_friction,
            settings.combined_restitution,
            settings.inv_mass_scale1,
            settings.inv_inertia_scale1,
            settings.inv_mass_scale2,
            settings.inv_inertia_scale2,
        ] {
            push(&mut o, value);
        }
        o.push(settings.is_sensor.into());
        push_vec3(&mut o, settings.relative_linear_surface_velocity);
        push_vec3(&mut o, settings.relative_angular_surface_velocity);
        self.add(o);
    }

    /// Asks for the impulses and changes the masses.
    fn change(&self, body1: BodyRef, body2: BodyRef, s: &mut ContactSettings) {
        if self.change_contacts {
            const SCALES: [[f32; 4]; 4] = [[1.0; 4], [0.0; 4], [0.5, 2.0, 2.0, 0.5], [0.0, 0.0, 1.0, 3.0]];
            let row = (body1.get_user_data() + 2 * body2.get_user_data()) % 4;
            s.report_contact_solved = true;
            [s.inv_mass_scale1, s.inv_inertia_scale1, s.inv_mass_scale2, s.inv_inertia_scale2] = SCALES[row as usize];
        }
    }
}

fn pair(kind: u32, ids: [BodyID; 2], sub_shapes: [SubShapeID; 2]) -> Vec<u32> {
    let [id1, id2] = ids.map(BodyID::get_index_and_sequence_number);
    vec![kind, id1, sub_shapes[0].get_value(), id2, sub_shapes[1].get_value()]
}

fn push(o: &mut Vec<u32>, value: f32) {
    o.push(if value.is_nan() { 0x7fc0_0000 } else { value.to_bits() });
}

fn push_vec3(o: &mut Vec<u32>, v: Vec3) {
    (0..3).for_each(|i| push(o, v[i]));
}

fn push_rvec3(o: &mut Vec<u32>, v: RVec3) {
    for i in 0..3 {
        o.extend(v[i].to_le_bytes().chunks(4).map(|b| u32::from_le_bytes([b[0], b[1], b[2], b[3]])));
    }
}

fn body_event(kind: u32, id: BodyID, user_data: u64) -> Vec<u32> {
    vec![kind, id.get_index_and_sequence_number(), user_data as u32, (user_data >> 32) as u32]
}

impl ContactListener for CallbackLog {
    fn on_contact_validate(
        &self,
        _: StepContext,
        body1: BodyRef,
        body2: BodyRef,
        base_offset: RVec3,
        result: &CollideShapeResult,
    ) -> ValidateResult {
        let mut o = pair(0, [body1.get_id(), body2.get_id()], [result.sub_shape_id1, result.sub_shape_id2]);
        push_rvec3(&mut o, base_offset);
        push_vec3(&mut o, result.contact_point_on1);
        push_vec3(&mut o, result.contact_point_on2);
        push_vec3(&mut o, result.penetration_axis);
        push(&mut o, result.penetration_depth);
        for face in [&result.shape1_face, &result.shape2_face] {
            o.push(face.len() as u32);
            face.iter().for_each(|&vertex| push_vec3(&mut o, vertex));
        }
        self.add(o);
        ValidateResult::AcceptAllContactsForThisBodyPair
    }

    fn on_contact_added(
        &self,
        _: StepContext,
        body1: BodyRef,
        body2: BodyRef,
        manifold: &ContactManifold,
        settings: &mut ContactSettings,
    ) {
        self.add_manifold(1, [body1.get_id(), body2.get_id()], manifold, settings);
        self.change(body1, body2, settings);
    }

    fn on_contact_persisted(
        &self,
        _: StepContext,
        body1: BodyRef,
        body2: BodyRef,
        manifold: &ContactManifold,
        settings: &mut ContactSettings,
    ) {
        self.add_manifold(2, [body1.get_id(), body2.get_id()], manifold, settings);
        self.change(body1, body2, settings);
    }

    fn on_contact_solved(&self, _: StepContext, body1: BodyRef, body2: BodyRef, m: &SolvedContactManifold) {
        let mut o = pair(6, [body1.get_id(), body2.get_id()], [m.sub_shape_id1, m.sub_shape_id2]);
        push_rvec3(&mut o, m.friction_point);
        for v in [m.world_space_normal, m.linear_impulse, m.angular_impulse1, m.angular_impulse2, m.friction_impulse] {
            push_vec3(&mut o, v);
        }
        push(&mut o, m.angular_friction_impulse);
        m.relative_contact_points.iter().for_each(|&point| (0..4).for_each(|i| push(&mut o, point[i])));
        o.extend([body1, body2].map(|body| u32::from(body.is_active())));
        self.add(o);
    }

    fn on_contact_removed(&self, _: StepContext, p: &SubShapeIDPair) {
        self.add(pair(3, [p.body1_id, p.body2_id], [p.sub_shape_id1, p.sub_shape_id2]));
    }
}

impl BodyActivationListener for CallbackLog {
    fn on_body_activated(&self, id: BodyID, user_data: u64) {
        self.add(body_event(4, id, user_data));
    }

    fn on_body_deactivated(&self, id: BodyID, user_data: u64) {
        self.add(body_event(5, id, user_data));
    }
}

/// Counts the collision steps from 0 and changes a body in some of them.
struct Listener(BodyID, AtomicU32);

impl PhysicsStepListener for Listener {
    fn on_step(&self, context: &StepListenerContext) {
        match self.1.fetch_add(1, Relaxed) % 40 {
            10 => context.body_interface().activate_bodies(&[self.0]),
            20 => context.body_interface().add_torque(self.0, Vec3::new(100.0, 200.0, 300.0), EActivation::Activate),
            21 => context.body_interface().add_force(self.0, Vec3::new(1000.0, 2000.0, 0.0), EActivation::Activate),
            _ => {}
        }
    }
}

/// The words of a line.
struct Line<'a>(std::slice::Iter<'a, String>);

impl<'a> Line<'a> {
    fn word(&mut self) -> &'a str {
        self.0.next().expect("the line is too short")
    }

    fn get<T: FromStr<Err: std::fmt::Debug>>(&mut self) -> T {
        self.word().parse().unwrap()
    }

    fn vec3(&mut self) -> Vec3 {
        let [x, y, z] = std::array::from_fn(|_| self.get());
        Vec3::new(x, y, z)
    }

    fn rvec3(&mut self) -> RVec3 {
        let [x, y, z] = std::array::from_fn(|_| self.get());
        RVec3::new(x, y, z)
    }

    fn quat(&mut self) -> Quat {
        let [x, y, z, w] = std::array::from_fn(|_| self.get());
        Quat::new(x, y, z, w)
    }
}

/// A scene of `oracle/scenes` with its world.
pub struct SceneFile {
    pub system: PhysicsSystem,
    /// With more threads the result is not always the same.
    pub max_threads: usize,
    /// If the contact listener changes the settings of contacts.
    pub change_contacts: bool,
    delta_time: f32,
    collision_steps: u32,
    commands: Vec<(Option<usize>, Vec<String>)>,
    bodies: Vec<BodyID>,
    soft: scene_soft_body::SoftScene,
    constraints: scene_constraints::SceneConstraints,
    groups: Vec<Box<dyn SceneGroup>>,
}

impl SceneFile {
    /// A scene without commands.
    pub fn new(system: PhysicsSystem) -> Self {
        Self {
            system,
            max_threads: usize::MAX,
            change_contacts: false,
            delta_time: 1.0 / 60.0,
            collision_steps: 1,
            commands: Vec::new(),
            bodies: Vec::new(),
            soft: Default::default(),
            constraints: Default::default(),
            groups: vec![
                Box::<scene_character::Group>::default(),
                Box::<scene_character_virtual::Group>::default(),
                Box::<scene_ragdoll::Group>::default(),
                Box::<scene_vehicle::Group>::default(),
            ],
        }
    }

    /// Reads the file and makes the world, without bodies.
    pub fn load(name: &str) -> Self {
        let (mut max_threads, mut limits, mut change_contacts) = (usize::MAX, [1024; 3], false);
        let mut settings = PhysicsSettings::default();
        let mut commands = Vec::new();
        let mut at = None;
        for words in rustyjolt_testkit::scene(name) {
            let mut line = Line(words.iter());
            match line.word() {
                "threads" => max_threads = line.get(),
                "limits" => limits = std::array::from_fn(|_| line.get()),
                "position_steps" => settings.num_position_steps = line.get(),
                "in_flight_body_pairs" => settings.max_in_flight_body_pairs = line.get(),
                "change_contacts" => change_contacts = true,
                "step" => at = Some(line.get()),
                "steps" | "hashes" | "expect" => {}
                _ => commands.push((at, words)),
            }
        }
        let system = system(limits);
        system.set_physics_settings(settings);
        Self { max_threads, change_contacts, commands, ..Self::new(system) }
    }

    /// Executes the commands before this step, and the step.
    pub fn update(&mut self, step: usize, jobs: &Jobs) -> EPhysicsUpdateError {
        self.execute(Some(step));
        self.groups.iter_mut().for_each(|group| group.before_update(&self.system, self.delta_time));
        let error = self.system.update(self.delta_time, self.collision_steps, jobs);
        self.groups.iter_mut().for_each(|group| group.after_update(&self.system));
        error
    }

    /// Executes the commands before this step, or with `None` those at the start.
    pub fn execute(&mut self, step: Option<usize>) {
        for (_, words) in self.commands.iter().filter(|(at, _)| *at == step) {
            let mut line = Line(words.iter());
            match words[0].as_str() {
                "time_step" => {
                    line.word();
                    (self.delta_time, self.collision_steps) = (line.get(), line.get());
                }
                "listener" => {
                    line.word();
                    let body = self.bodies[line.get::<usize>()];
                    self.system.add_step_listener(Arc::new(Listener(body, AtomicU32::new(0))));
                }
                "soft_attributes" | "soft_body" | "soft_listener" | "custom_update" | "skin" | "vertex_velocity"
                | "vertex_inv_mass" => self.soft.execute(&self.system, &mut self.bodies, &mut line),
                _ if self.constraints.execute(&self.system, &self.bodies, &mut line) => {}
                command => {
                    let mut rest = Line(words[1..].iter());
                    let (system, bodies) = (&self.system, &mut self.bodies);
                    if self.groups.iter_mut().any(|group| group.execute(command, system, bodies, &mut rest)) {
                        line = rest;
                    } else {
                        execute(system.get_body_interface(), bodies, &mut line);
                    }
                }
            }
            assert_eq!(line.0.len(), 0, "{words:?} is too long");
        }
        if step.is_some() {
            self.soft.update(&self.system, self.delta_time);
        }
    }
}

/// Runs as many steps of a scene as the golden trace has and records each one, for [`Trace::compare`].
pub fn trace(name: &str, num_threads: usize, golden: &Trace) -> Trace {
    let mut scene = SceneFile::load(name);
    let log = Arc::new(CallbackLog { change_contacts: scene.change_contacts, ..Default::default() });
    scene.system.set_contact_listener(Some(log.clone()));
    scene.system.set_body_activation_listener(Some(log.clone()));
    scene.execute(None);
    // Only for these scenes: with a listener, sensors are handled differently
    if !scene.soft.listener.is_empty() {
        let listener = logging_soft_body_contact_listener::LoggingSoftBodyContactListener {
            log: log.clone(),
            modes: scene.soft.listener.clone(),
        };
        scene.system.set_soft_body_contact_listener(Some(Arc::new(listener)));
    }
    scene.system.optimize_broad_phase().unwrap();

    let jobs = jobs(num_threads.min(scene.max_threads));
    let mut trace = Trace::default();
    for step in 0..golden.num_steps() {
        let error = scene.update(step, &jobs);
        let callbacks = std::mem::take(&mut *log.entries.lock().unwrap());
        let hash = scene.groups.iter().fold(HASH_SEED, |hash, group| group.hash(hash));
        trace.push(&record(&scene.system, error, callbacks, hash));
    }
    trace
}

/// The bytes of a step, see `Trace.cpp`.
fn record(system: &PhysicsSystem, error: EPhysicsUpdateError, mut callbacks: Vec<Vec<u32>>, hash: u64) -> Vec<u8> {
    let (mut num_bodies, mut o) = (0, Vec::new());
    for id in system.get_bodies() {
        let lock = system.get_body_lock_interface().read(id).unwrap();
        let body = lock.body();
        if body.is_in_broad_phase() {
            num_bodies += 1;
            o.extend([id.get_index_and_sequence_number(), body.can_be_kinematic_or_dynamic().into()]);
            let bounds = body.get_world_space_bounds();
            push_vec3(&mut o, bounds.min);
            push_vec3(&mut o, bounds.max);
        }
    }
    o.push(callbacks.len() as u32);
    quick_sort(&mut callbacks, |a, b| a < b);
    for callback in callbacks {
        o.push(callback.len() as u32);
        o.extend(callback);
    }
    let mut stream = StateRecorder::default();
    error.0.save_binary_state(&mut stream).unwrap();
    u32::save_binary_state(&num_bodies, &mut stream).unwrap();
    o.iter().for_each(|word| word.save_binary_state(&mut stream).unwrap());
    hash.save_binary_state(&mut stream).unwrap();
    system.save_state(&mut stream, EStateRecorderState::ALL, None).unwrap();
    stream.get_data().to_vec()
}

fn execute(interface: BodyInterface, bodies: &mut Vec<BodyID>, line: &mut Line) {
    let command = line.word();
    if command == "add" {
        return add(interface, bodies, line);
    }
    let id = bodies[line.get::<usize>()];
    match command {
        "remove" => interface.remove_body(id),
        "destroy" => interface.destroy_body(id),
        "insert" => interface.add_body(id, EActivation::Activate).unwrap(),
        "activate" => interface.activate_body(id),
        "deactivate" => interface.deactivate_body(id),
        "velocity" => interface.set_linear_velocity(id, line.vec3()),
        "force" => interface.add_force(id, line.vec3(), EActivation::Activate),
        "position" => interface.set_position(id, line.rvec3(), EActivation::Activate),
        "motion" => {
            let motion_type = motion_type(line);
            interface.set_motion_type(id, motion_type, EActivation::Activate);
        }
        "move_kinematic" => {
            let (position, rotation) = (line.rvec3(), line.quat());
            interface.move_kinematic(id, position, rotation, 1.0 / 60.0);
        }
        _ if command.starts_with("compound_") => edit_compound(interface, id, command, line),
        _ => panic!("unknown command {command}"),
    }
}

/// Changes a mutable compound and tells the system.
fn edit_compound(interface: BodyInterface, id: BodyID, command: &str, line: &mut Line) {
    let shape = interface.get_shape(id).unwrap();
    let compound = shape.as_mutable_compound().unwrap();
    let center_of_mass = shape.get_center_of_mass();
    if command == "compound_adjust" {
        compound.adjust_center_of_mass().unwrap();
    } else {
        let index = line.get();
        if command == "compound_remove" {
            compound.remove_shape(index).unwrap();
        } else {
            let (position, rotation) = (line.vec3(), line.quat());
            let mut child = || shape_settings(line).create().unwrap();
            match command {
                "compound_add" => {
                    compound.add_shape(position, rotation, child(), 0, index).unwrap();
                }
                "compound_modify" => compound.modify_shape(index, position, rotation, None).unwrap(),
                "compound_replace" => compound.modify_shape(index, position, rotation, Some(child())).unwrap(),
                _ => panic!("unknown command {command}"),
            }
        }
    }
    interface.notify_shape_changed(id, center_of_mass, true, EActivation::Activate).unwrap();
}

/// The heights of `mesh_grid` and `height_field`: 5 different ones.
fn height(x: u32, z: u32, height: f32) -> f32 {
    height * (((3 * x + z * z) % 5) as f32 / 4.0)
}

fn mesh_grid(n: u32, size: f32, max_height: f32) -> MeshShapeSettings {
    let position = |i: u32| (i as f32 - 0.5 * n as f32) * size;
    let vertices = (0..=n).flat_map(|z| (0..=n).map(move |x| (x, z)));
    let vertices = vertices.map(|(x, z)| Float3::new(position(x), height(x, z, max_height), position(z))).collect();
    let squares = (0..n).flat_map(|z| (0..n).map(move |x| z * (n + 1) + x));
    let triangles = squares.flat_map(|v| {
        let next_row = v + n + 1;
        [[v, next_row, next_row + 1], [v, next_row + 1, v + 1]].map(|[a, b, c]| IndexedTriangle::new(a, b, c, 0, 0))
    });
    MeshShapeSettings::from_indexed(vertices, triangles.collect(), Vec::new())
}

fn height_field(n: u32, size: f32, max_height: f32) -> HeightFieldShapeSettings {
    let samples = (0..n).flat_map(|z| (0..n).map(move |x| height(x, z, max_height))).collect();
    let offset = -0.5 * (n - 1) as f32 * size;
    let (offset, scale) = (Vec3::new(offset, 0.0, offset), Vec3::new(size, 1.0, size));
    HeightFieldShapeSettings::new(samples, offset, scale, n, Vec::new(), Vec::new())
}

fn shape_settings(line: &mut Line) -> Arc<dyn ShapeSettings> {
    match line.word() {
        "sphere" => Arc::new(SphereShapeSettings::new(line.get(), None)),
        "box" => Arc::new(BoxShapeSettings::new(line.vec3(), line.get(), None)),
        "capsule" => Arc::new(CapsuleShapeSettings::new(line.get(), line.get(), None)),
        "tapered_capsule" => Arc::new(TaperedCapsuleShapeSettings::new(line.get(), line.get(), line.get(), None)),
        "cylinder" => Arc::new(CylinderShapeSettings::new(line.get(), line.get(), line.get(), None)),
        "tapered_cylinder" => {
            Arc::new(TaperedCylinderShapeSettings::new(line.get(), line.get(), line.get(), line.get(), None))
        }
        "hull" => {
            let convex_radius = line.get();
            let points = (0..line.get()).map(|_| line.vec3()).collect();
            Arc::new(ConvexHullShapeSettings::new(points, convex_radius, None))
        }
        "mesh_grid" => Arc::new(mesh_grid(line.get(), line.get(), line.get())),
        "height_field" => {
            let mut settings = height_field(line.get(), line.get(), line.get());
            (settings.block_size, settings.bits_per_sample) = (line.get(), line.get());
            Arc::new(settings)
        }
        "plane" => Arc::new(PlaneShapeSettings::new(Plane::new(line.vec3(), line.get()), None, line.get())),
        "compound" => {
            let kind = line.word();
            let mut base = CompoundShapeSettings::default();
            for i in 0..line.get() {
                base.add_shape(line.vec3(), line.quat(), shape_settings(line), i);
            }
            match kind {
                "static" => Arc::new(StaticCompoundShapeSettings { base }),
                "mutable" => Arc::new(MutableCompoundShapeSettings { base }),
                _ => panic!("unknown compound {kind}"),
            }
        }
        "scaled" => {
            let scale = line.vec3();
            Arc::new(ScaledShapeSettings::new(shape_settings(line), scale))
        }
        "rotated_translated" => {
            Arc::new(RotatedTranslatedShapeSettings::new(line.vec3(), line.quat(), shape_settings(line)))
        }
        "offset_center_of_mass" => Arc::new(OffsetCenterOfMassShapeSettings::new(line.vec3(), shape_settings(line))),
        word => panic!("unknown shape {word}"),
    }
}

fn motion_type(line: &mut Line) -> EMotionType {
    match line.word() {
        "static" => EMotionType::Static,
        "kinematic" => EMotionType::Kinematic,
        "dynamic" => EMotionType::Dynamic,
        word => panic!("unknown motion type {word}"),
    }
}

fn add(interface: BodyInterface, bodies: &mut Vec<BodyID>, line: &mut Line) {
    let motion_type = motion_type(line);
    let shape = shape_settings(line).create().unwrap();
    let position = line.rvec3();
    let is_static = motion_type == EMotionType::Static;
    let layer = if is_static { NON_MOVING } else { MOVING };
    let mut settings = BodyCreationSettings::new(shape, position, Quat::identity(), motion_type, layer);
    let mut activation = if is_static { EActivation::DontActivate } else { EActivation::Activate };
    let (mut grid, mut spacing) = ([1; 3], RVec3::zero());
    while let Some(word) = line.0.next() {
        match word.as_str() {
            "rotation" => settings.rotation = line.quat(),
            "velocity" => settings.linear_velocity = line.vec3(),
            "angular_velocity" => settings.angular_velocity = line.vec3(),
            "friction" => settings.friction = line.get(),
            "restitution" => settings.restitution = line.get(),
            "damping" => [settings.linear_damping, settings.angular_damping] = std::array::from_fn(|_| line.get()),
            "gravity_factor" => settings.gravity_factor = line.get(),
            "dofs" => settings.allowed_dofs = EAllowedDOFs(line.get()),
            "sensor" => settings.is_sensor = true,
            "linear_cast" => settings.motion_quality = EMotionQuality::LinearCast,
            "no_sleep" => settings.allow_sleeping = false,
            "asleep" => activation = EActivation::DontActivate,
            "grid" => {
                grid = std::array::from_fn(|_| line.get());
                spacing = line.rvec3();
            }
            _ => panic!("unknown option {word}"),
        }
    }
    for x in 0..grid[0] {
        for y in 0..grid[1] {
            for z in 0..grid[2] {
                settings.position = position + spacing * RVec3::new(x as Real, y as Real, z as Real);
                settings.user_data = bodies.len() as u64;
                bodies.push(interface.create_and_add_body(&settings, activation).unwrap_or(BodyID::INVALID));
            }
        }
    }
}
