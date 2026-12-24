// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! What `phys.hair_update` cannot compare with C++: errors, the order of the commands, buffers that stay, and locks.

#[path = "common/scene.rs"]
#[allow(dead_code)] // Only the world
mod scene;

use rustyjolt_compute::cpu::ComputeSystemCPU;
use rustyjolt_compute::*;
use rustyjolt_geometry::IndexedTriangleNoMaterial;
use rustyjolt_math::*;
use rustyjolt_physics::hair::*;
use rustyjolt_physics::*;
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::sync::{Arc, Mutex, Weak};

/// Changes the settings before `init`.
type Configure = fn(&mut HairSettings);

const DELTA_TIME: f32 = 1.0 / 60.0;

/// Two strands along the x axis, a grid of 8 cells, and one render vertex.
fn settings(configure: Configure) -> Arc<HairSettings> {
    let mut settings = HairSettings { materials: vec![Material::default()], ..Default::default() };
    settings.grid_size = UVec4::new(2, 2, 2, 0);
    for s in 0..2 {
        for v in 0..4 {
            let position = Float3::new(0.1 * v as f32, 0.0, 0.1 * s as f32);
            settings.sim_vertices.push(SVertex::new(position, if v == 0 { 0.0 } else { 1.0 }));
        }
        settings.sim_strands.push(SStrand::new(4 * s, 4 * s + 4, 0));
    }
    let mut vertex = RVertex { position: Float3::new(0.3, 0.1, 0.0), ..Default::default() };
    vertex.influences[0].vertex_index = 3;
    settings.render_vertices = vec![vertex];
    configure(&mut settings);
    settings.init().unwrap();
    Arc::new(settings)
}

fn no_change(_: &mut HairSettings) {}

/// One triangle under the roots.
fn scalp(settings: &mut HairSettings) {
    settings.scalp_vertices =
        vec![Float3::new(-1.0, 0.0, -1.0), Float3::new(-1.0, 0.0, 1.0), Float3::new(1.0, 0.0, 0.0)];
    settings.scalp_triangles = vec![IndexedTriangleNoMaterial::new(0, 1, 2)];
}

/// The scalp with one joint.
fn skin(settings: &mut HairSettings) {
    scalp(settings);
    settings.scalp_inverse_bind_pose = vec![Mat44::identity()];
    settings.scalp_skin_weights = vec![SkinWeight { joint_idx: 0, weight: 1.0 }; 3];
    settings.scalp_num_skin_weights_per_vertex = 1;
}

fn hull(size: f32) -> Shape {
    let corner = |i: u32| {
        let sign = |bit: u32| if i & bit != 0 { size } else { -size };
        Vec3::new(sign(1), sign(2), sign(4))
    };
    let settings = ConvexHullShapeSettings::new((0..8).map(corner).collect(), 0.0, None);
    ConvexHullShape::from_settings(&settings).unwrap().into()
}

fn add_hull(system: &PhysicsSystem, position: Vec3, motion_type: EMotionType) -> BodyID {
    let position = RVec3::zero() + position;
    let body = BodyCreationSettings::new(hull(0.1), position, Quat::identity(), motion_type, ObjectLayer(1));
    system.get_body_interface().create_and_add_body(&body, EActivation::Activate).unwrap()
}

struct Test {
    compute: Arc<dyn ComputeSystem>,
    shaders: HairShaders,
    queue: Box<dyn ComputeQueue>,
    system: Arc<PhysicsSystem>,
    hair: Hair,
}

impl Test {
    fn new(configure: Configure) -> Self {
        let mut compute = ComputeSystemCPU::default();
        hair_register_shaders(&mut compute);
        Self::with_system(Arc::new(compute), configure)
    }

    /// Without `Hair::init`.
    fn with_system(compute: Arc<dyn ComputeSystem>, configure: Configure) -> Self {
        let groom = settings(configure).init_compute(&*compute).unwrap();
        Self {
            shaders: HairShaders::new(&*compute).unwrap(),
            queue: compute.create_compute_queue().unwrap(),
            system: Arc::new(scene::system([16, 16, 16])),
            hair: Hair::new(groom, RVec3::zero(), Quat::identity(), ObjectLayer(1)),
            compute,
        }
    }

    fn init(mut self) -> Self {
        self.hair.init(&*self.compute).unwrap();
        self
    }

    fn try_update(&mut self, delta_time: f32, joints: Option<&[Mat44]>) -> Result<(), HairError> {
        let Self { compute, shaders, queue, system, hair } = self;
        hair.update(delta_time, Mat44::identity(), joints, system, shaders, &**compute, &mut **queue)
    }

    fn update(&mut self) {
        self.try_update(DELTA_TIME, None).unwrap();
    }

    fn read_back(&mut self) -> Result<(), HairError> {
        self.hair.read_back_gpu_state(&mut *self.queue)
    }

    /// The bits of all results.
    fn state(&mut self) -> Vec<u32> {
        self.read_back().unwrap();
        let hair = &self.hair;
        let floats = hair.get_positions().iter().chain(hair.get_render_positions()).flat_map(|v| [v.x, v.y, v.z]);
        let rotations = hair.get_rotations().iter().flat_map(|q| [q.get_x(), q.get_y(), q.get_z(), q.get_w()]);
        let velocities = hair.get_velocities().iter().flat_map(|v| {
            let (v, w) = (v.velocity, v.angular_velocity);
            [v.x, v.y, v.z, w.x, w.y, w.z]
        });
        floats.chain(rotations).chain(velocities).map(f32::to_bits).collect()
    }
}

fn assert_invalid(result: Result<(), HairError>, part: &str) {
    match result {
        Err(HairError::Invalid(text)) => assert!(text.contains(part), "{text}"),
        other => panic!("{part}: {other:?}"),
    }
}

#[test]
fn before_init() {
    let mut test = Test::new(no_change);
    assert_invalid(test.try_update(DELTA_TIME, None), "init");
    assert_invalid(test.read_back(), "buffers");
    assert!(test.hair.get_positions_cb().is_none() && test.hair.get_render_positions_cb().is_none());
    assert!(test.hair.get_positions().is_empty() && test.hair.get_scalp_triangles_cb().is_none());
    let mut test = test.init();
    test.update();
    assert_eq!(test.hair.get_positions_cb().unwrap().get_size(), 8);
    assert_eq!(test.hair.get_velocities_cb().unwrap().get_size(), 8);
    assert_eq!(test.hair.get_velocity_and_density_cb().unwrap().get_size(), 8);
    assert_eq!(test.hair.get_render_positions_cb().unwrap().get_size(), 1);
}

/// Wrong arguments are errors, and the next update does not see them.
#[test]
fn an_error_changes_nothing() {
    let unlimited: Configure = |settings| settings.max_delta_time = f32::INFINITY;
    let run = |with_errors: bool| {
        let mut test = Test::new(unlimited).init();
        for step in 0..4 {
            if with_errors {
                for delta_time in [-DELTA_TIME, -1.0 / 360.0, f32::NAN, f32::INFINITY, 1.0e9] {
                    assert_invalid(test.try_update(delta_time, None), "time step");
                }
                test.hair.set_position(RVec3::new(Real::NAN, 0.0, 0.0));
                assert_invalid(test.try_update(DELTA_TIME, None), "finite");
                test.hair.set_position(RVec3::new(0.0, Real::INFINITY, 0.0));
                assert_invalid(test.try_update(DELTA_TIME, None), "finite");
                test.hair.set_rotation(Quat::new(f32::NAN, 0.0, 0.0, 1.0));
            }
            test.hair.set_position(RVec3::new(0.1 * step as Real, 0.0, 0.0));
            if with_errors {
                assert_invalid(test.try_update(DELTA_TIME, None), "finite");
            }
            test.hair.set_rotation(Quat::rotation(Vec3::axis_x(), 0.1 * step as f32));
            test.update();
        }
        test.state()
    };
    assert!(run(true) == run(false));
}

#[test]
fn skinning_needs_all_its_data() {
    let mut test = Test::new(skin).init();
    let joint = [Mat44::translation(Vec3::new(0.0, 0.5, 0.0)); 2];
    for joints in [None, Some(&joint[..0]), Some(&joint)] {
        assert_invalid(test.try_update(DELTA_TIME, joints), "matrix");
    }
    test.try_update(DELTA_TIME, Some(&joint[..1])).unwrap();
    test.read_back().unwrap();
    assert_eq!(test.hair.get_scalp_vertices()[2], Float3::new(1.0, 0.5, 0.0));
    assert_eq!(test.hair.get_positions()[0].y, 0.5);
    // Without matrices, the last ones count, but never those of an update that failed or of another `init`
    let other = [Mat44::translation(Vec3::new(0.0, 0.7, 0.0))];
    assert_invalid(test.try_update(-DELTA_TIME, Some(&other)), "time step");
    test.try_update(DELTA_TIME, None).unwrap();
    test.read_back().unwrap();
    assert_eq!(test.hair.get_scalp_vertices()[2], Float3::new(1.0, 0.5, 0.0));
    let mut test = test.init();
    assert_invalid(test.try_update(DELTA_TIME, None), "matrix");

    // Vertices of the application without triangles, and for hair that is not attached
    for configure in [scalp as Configure, no_change] {
        let mut test = Test::new(configure).init();
        let vertices = [[-1.0, 0.0, -1.0], [-1.0, 0.0, 1.0], [1.0, 0.0, 0.0]];
        let vertices = vertices.map(|[x, y, z]| hlsl::Float3::new(x, y + 0.25, z));
        let vertices = create_buffer(&*test.compute, EBufferType::Buffer, &vertices).unwrap();
        // Also after the first read back
        test.update();
        test.read_back().unwrap();
        test.hair.set_scalp_vertices_cb(vertices);
        assert_invalid(test.try_update(DELTA_TIME, None), "triangles");
        let triangles = create_buffer(&*test.compute, EBufferType::Buffer, &[0_u32, 1, 2]).unwrap();
        test.hair.set_scalp_triangles_cb(triangles);
        test.hair.on_teleported();
        if test.hair.get_groom().skin_points.is_none() {
            assert_invalid(test.try_update(DELTA_TIME, None), "skin points");
            continue;
        }
        test.update();
        test.read_back().unwrap();
        assert_eq!(test.hair.get_scalp_vertices().len(), 3);
        assert_eq!(test.hair.get_positions()[0].y, 0.25);
        // Another buffer after a read back
        let higher = test.hair.get_scalp_vertices().iter().map(|v| hlsl::Float3::new(v.x, v.y + 0.25, v.z));
        let higher: Vec<_> = higher.collect();
        test.hair.set_scalp_vertices_cb(create_buffer(&*test.compute, EBufferType::Buffer, &higher).unwrap());
        test.update();
        test.read_back().unwrap();
        assert_eq!(test.hair.get_scalp_vertices()[0].y, 0.5);
    }
}

/// After an error of the queue, `on_teleported` makes the hair as new.
#[test]
fn an_error_of_the_queue() {
    let mut test = Test::new(no_change).init();
    test.update();
    test.queue.dispatch([1, 1, 1]); // No shader
    test.hair.set_position(RVec3::new(1.0, 0.0, 0.0));
    test.update(); // It is ignored
    assert!(matches!(test.read_back(), Err(HairError::Compute(ComputeError::Command(_)))));
    test.hair.on_teleported();
    test.update();
    let mut new = Test::new(no_change).init();
    new.update();
    assert!(test.state() == new.state());
    // `init` also starts again
    test.update();
    let mut test = test.init();
    test.update();
    assert!(test.state() == new.state());
}

/// Each iteration needs a buffer, so their number in one update has a limit.
#[test]
fn too_many_iterations() {
    let mut test = Test::new(|settings| {
        settings.max_delta_time = f32::INFINITY;
        settings.num_iterations_per_second = 65_536;
    });
    test.hair.init(&*test.compute).unwrap();
    let state = test.state();
    for delta_time in [1.0 + 1.0 / 65_536.0, 2.0] {
        assert_invalid(test.try_update(delta_time, None), "time step");
    }
    assert!(test.state() == state);
    test.try_update(1.0, None).unwrap();
}

/// A time step without iterations moves the hair, but simulates nothing.
#[test]
fn no_iterations() {
    let run_with = |configure, delta_time| {
        let mut test = Test::new(configure).init();
        test.update();
        test.hair.set_position(RVec3::new(0.0, 0.1, 0.0));
        test.try_update(delta_time, None).unwrap();
        test.state()
    };
    let run = |delta_time| run_with(no_change, delta_time);
    // Also when the limit rounds to no iteration
    let limit: Configure = |settings| settings.max_delta_time = -1.0e-3;
    assert!(run_with(limit, DELTA_TIME) == run_with(limit, 0.0));
    assert!(
        run(0.0) == run(1.0e-3) && run(0.0) == run(-0.0) && run(0.0) == run(-1.0e-3) && run(0.0) != run(DELTA_TIME)
    );
}

/// Hair without strands does nothing, as in C++, also with collisions and a grid, and without any vertex.
#[test]
fn no_strands() {
    let clear: Configure = |settings| {
        scalp(settings);
        settings.sim_strands.clear();
        settings.render_vertices.clear();
        settings.materials[0].grid_velocity_factor = Gradient::constant(0.5);
    };
    let clear_all: Configure = |settings| {
        settings.sim_vertices.clear();
        settings.sim_strands.clear();
        settings.render_vertices.clear();
    };
    for configure in [clear, clear_all] {
        let mut test = Test::new(configure).init();
        add_hull(&test.system, Vec3::zero(), EMotionType::Static);
        for step in 0..3 {
            test.hair.set_position(RVec3::zero() + Vec3::new(0.1 * step as f32, 0.0, 0.0));
            test.update();
        }
        test.queue.execute().unwrap();
        test.read_back().unwrap();
        assert_eq!(test.hair.get_positions_cb().unwrap().get_size(), 0);
        assert_eq!(test.hair.get_grid_velocity_and_density(), [Float4::new(0.0, 0.0, 0.0, 0.0); 8]);

        // The application may give a scalp, with and without triangles: no root uses it
        let vertices = [hlsl::Float3::new(1.0, 2.0, 3.0); 3];
        test.hair.set_scalp_vertices_cb(create_buffer(&*test.compute, EBufferType::Buffer, &vertices).unwrap());
        test.update();
        test.hair.set_scalp_triangles_cb(create_buffer(&*test.compute, EBufferType::Buffer, &[0_u32, 1, 2]).unwrap());
        test.update();
        test.hair.on_teleported();
        test.update();
        test.queue.execute().unwrap();
        test.read_back().unwrap();
        assert_eq!(test.hair.get_grid_velocity_and_density(), [Float4::new(0.0, 0.0, 0.0, 0.0); 8]);
    }
}

/// Render positions with an own format: here the buffer of the application is larger than necessary.
#[test]
fn own_render_positions() {
    let mut test = Test::new(no_change);
    test.hair.override_render_positions_cb(Box::new(|buffer, num_vertices| {
        let vertices = read_buffer::<hlsl::Float3>(buffer)?;
        Ok(vertices[..num_vertices].iter().map(|v| Float3::new(v.x, v.y, v.z)).collect())
    }));
    let mut test = test.init();
    assert_invalid(test.try_update(DELTA_TIME, None), "render_positions");
    assert_invalid(test.read_back(), "buffers");
    let mut expected = Test::new(no_change).init();
    // Another buffer in each frame
    for _ in 0..3 {
        let buffer = create_empty_buffer::<hlsl::Float3>(&*test.compute, EBufferType::RWBuffer, 5).unwrap();
        test.hair.set_render_positions_cb(buffer);
        test.update();
        expected.update();
        assert!(test.state() == expected.state());
    }
}

/// In a callback of the physics system and in a thread with a locked body, hair that collides panics in place of waiting
/// forever. Hair that does not collide works there.
#[test]
#[cfg_attr(panic = "abort", ignore = "catches a panic")]
fn locks() {
    struct Listener(Weak<PhysicsSystem>, Mutex<Vec<(Test, Option<String>)>>);

    impl Listener {
        fn update_hairs(&self) {
            for (test, message) in &mut *self.1.lock().unwrap() {
                test.system = self.0.upgrade().unwrap();
                let result = catch_unwind(AssertUnwindSafe(|| test.update()));
                *message = result.err().map(|panic| *panic.downcast::<String>().unwrap());
            }
        }

        fn check(&self, part: &str) {
            for (i, (test, message)) in self.1.lock().unwrap().iter_mut().enumerate() {
                match message.take() {
                    Some(message) => assert!(i == 0 && message.contains(part), "{message}"),
                    None => assert!(i == 1, "{part}"),
                }
                // Outside it works
                test.update();
            }
        }
    }

    impl PhysicsStepListener for Listener {
        fn on_step(&self, _: &StepListenerContext) {
            self.update_hairs();
        }
    }

    impl BodyActivationListener for Listener {
        fn on_body_activated(&self, _: BodyID, _: u64) {
            self.update_hairs();
        }

        fn on_body_deactivated(&self, _: BodyID, _: u64) {}
    }

    let no_collision: Configure = |settings| settings.materials[0].enable_collision = false;
    let hairs = [no_change as Configure, no_collision].map(|configure| (Test::new(configure).init(), None));
    let system = Arc::new(scene::system([16, 16, 16]));
    let listener = Arc::new(Listener(Arc::downgrade(&system), Mutex::new(hairs.into())));

    // There is no body near the hair, but it must not depend on that
    let id = add_hull(&system, Vec3::new(100.0, 0.0, 0.0), EMotionType::Dynamic);
    system.add_step_listener(listener.clone());
    assert_eq!(system.update(DELTA_TIME, 1, &scene::jobs(1)), EPhysicsUpdateError::NONE);
    listener.check("`Hair::update` locks a part of the physics system");

    let lock = system.get_body_lock_interface().read(id).unwrap();
    listener.update_hairs();
    drop(lock);
    listener.check("PerBody");

    let bodies = system.get_body_interface();
    bodies.deactivate_body(id);
    system.set_body_activation_listener(Some(listener.clone()));
    bodies.activate_body(id);
    listener.check("BodyActivationListener");
}

/// What a hair does with the compute system.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Event {
    Create,
    /// The number of a buffer.
    Write(usize),
    Set(usize),
    SetRW(usize),
    Dispatch,
}

/// A compute system that only writes the calls down.
#[derive(Clone, Default)]
struct Log(Arc<Mutex<Vec<Event>>>);

impl Log {
    fn add(&self, event: Event) {
        self.0.lock().unwrap().push(event);
    }

    fn take(&self) -> Vec<Event> {
        std::mem::take(&mut self.0.lock().unwrap())
    }
}

struct LogShader([u32; 3]);

impl ComputeShader for LogShader {
    fn get_group_size(&self) -> [u32; 3] {
        self.0
    }
}

struct LogBuffer(Log, EBufferType, [usize; 2]);

fn number(buffer: &Arc<dyn ComputeBuffer>) -> usize {
    Arc::as_ptr(buffer).cast::<()>().addr()
}

impl ComputeBuffer for LogBuffer {
    fn get_type(&self) -> EBufferType {
        self.1
    }

    fn get_size(&self) -> usize {
        self.2[0]
    }

    fn get_stride(&self) -> usize {
        self.2[1]
    }

    fn write_words(&self, data: &[u32]) -> Result<(), ComputeError> {
        assert!(data.len() <= self.2[0] * self.2[1] && data.len().is_multiple_of(self.2[1]));
        assert!(matches!(self.1, EBufferType::UploadBuffer | EBufferType::ConstantBuffer));
        self.0.add(Event::Write(std::ptr::from_ref(self).addr()));
        Ok(())
    }

    fn read_words(&self) -> Result<Vec<u32>, ComputeError> {
        unreachable!()
    }

    fn create_read_back_buffer(&self) -> Result<Arc<dyn ComputeBuffer>, ComputeError> {
        unreachable!()
    }
}

impl ComputeSystem for Log {
    fn create_compute_shader(&self, _: &str, size: [u32; 3]) -> Result<Arc<dyn ComputeShader>, ComputeError> {
        Ok(Arc::new(LogShader(size)))
    }

    fn create_compute_buffer(
        &self,
        buffer_type: EBufferType,
        size: usize,
        stride: usize,
        _: Option<&[u32]>,
    ) -> Result<Arc<dyn ComputeBuffer>, ComputeError> {
        self.add(Event::Create);
        Ok(Arc::new(LogBuffer(self.clone(), buffer_type, [size, stride])))
    }

    fn create_compute_queue(&self) -> Result<Box<dyn ComputeQueue>, ComputeError> {
        Ok(Box::new(self.clone()))
    }
}

impl ComputeQueue for Log {
    fn set_shader(&mut self, _: &Arc<dyn ComputeShader>) {}

    fn set_constant_buffer(&mut self, name: &str, buffer: Option<&Arc<dyn ComputeBuffer>>) {
        self.set_buffer(name, buffer);
    }

    fn set_buffer(&mut self, _: &str, buffer: Option<&Arc<dyn ComputeBuffer>>) {
        buffer.into_iter().for_each(|buffer| self.add(Event::Set(number(buffer))));
    }

    fn set_rw_buffer(&mut self, _: &str, buffer: Option<&Arc<dyn ComputeBuffer>>) {
        self.add(Event::SetRW(number(buffer.unwrap())));
    }

    fn dispatch(&mut self, _: [u32; 3]) {
        self.add(Event::Dispatch);
    }

    fn schedule_readback(&mut self, _: &Arc<dyn ComputeBuffer>, _: &Arc<dyn ComputeBuffer>) {}

    fn execute(&mut self) -> Result<(), ComputeError> {
        Ok(())
    }

    fn try_wait(&mut self) -> Result<bool, ComputeError> {
        Ok(true)
    }

    fn wait(&mut self) -> Result<(), ComputeError> {
        Ok(())
    }
}

/// Each update writes its buffers first, then sets them, and creates only buffers that are missing or too small.
#[test]
fn commands() {
    let log = Log::default();
    let mut test = Test::with_system(Arc::new(log.clone()), skin).init();
    let ids = [0.0, 0.1, 0.2].map(|x| add_hull(&test.system, Vec3::new(x, 0.0, 0.0), EMotionType::Static));
    ids.iter().for_each(|&id| test.system.get_body_interface().remove_body(id));
    // Its bounds end 5 cm above the hair
    add_hull(&test.system, Vec3::new(0.1, 0.25, 0.0), EMotionType::Static);
    log.take();
    let add = |system: &PhysicsSystem, i: usize| {
        system.get_body_interface().add_body(ids[i], EActivation::DontActivate).unwrap();
    };

    // The number of new buffers: joints, materials and 6 iterations, then the targets of the roots
    let update = |test: &mut Test, delta_time: f32, new_buffers: usize| {
        test.try_update(delta_time, Some(&[Mat44::identity()])).unwrap();
        let events = log.take();
        assert_eq!(events.iter().filter(|&&e| e == Event::Create).count(), new_buffers);
        let first_set = events.iter().position(|e| matches!(e, Event::Set(_))).unwrap();
        assert!(events[first_set..].iter().all(|e| !matches!(e, Event::Create | Event::Write(_))));
        for dispatch in events[first_set..].split(|&e| e == Event::Dispatch) {
            let is_set = |n| dispatch.contains(&Event::Set(n));
            assert!(dispatch.iter().all(|&e| !matches!(e, Event::SetRW(n) if is_set(n))));
        }
    };
    update(&mut test, DELTA_TIME, 2 + 6);
    update(&mut test, DELTA_TIME, 2);
    update(&mut test, 1.0, 6);
    update(&mut test, DELTA_TIME, 0);
    add(&test.system, 0);
    update(&mut test, DELTA_TIME, 4);
    add(&test.system, 1);
    add(&test.system, 2);
    update(&mut test, DELTA_TIME, 4);
    test.system.get_body_interface().remove_body(ids[1]);
    update(&mut test, DELTA_TIME, 0);
    add(&test.system, 1);
    update(&mut test, DELTA_TIME, 0);
}

/// The materials of one hair change, not those of the other hairs of the groom.
#[test]
fn materials() {
    let mut test = Test::new(no_change).init();
    let mut other = Hair::new(test.hair.get_groom().clone(), RVec3::zero(), Quat::identity(), ObjectLayer(1));
    let mut materials = test.hair.get_materials().to_vec();
    materials[0].gravity_factor = Gradient::constant(0.0);
    assert_invalid(test.hair.set_materials(Vec::new()), "number of materials");
    assert!(test.hair.get_materials() == other.get_materials());
    test.hair.set_materials(materials.clone()).unwrap();
    assert!(test.hair.get_materials() == materials && other.get_materials() != materials);
    test.update();
    let state = test.state();
    other.init(&*test.compute).unwrap();
    test.hair = other;
    test.update();
    assert!(test.state() != state);
}

/// The grid costs nothing when no material uses it.
#[test]
fn no_grid() {
    let no_grid: Configure = |settings| {
        settings.materials[0].grid_velocity_factor = Gradient { min: 0.0, max: 0.0, ..Default::default() };
        settings.materials[0].grid_density_force_factor = 0.0;
    };
    let [with, without] = [no_change as Configure, no_grid].map(|configure| {
        let log = Log::default();
        let mut test = Test::with_system(Arc::new(log.clone()), configure).init();
        test.update();
        log.take().iter().filter(|&&event| event == Event::Dispatch).count()
    });
    // Three shaders, once in each update
    assert_eq!(with, without + 3);
}

/// The golden test has no damping, because `exp` of the C library is not the same on each system.
#[test]
fn damping() {
    let linear: Configure = |settings| settings.materials[0].linear_damping = 1.0e6;
    let angular: Configure = |settings| settings.materials[0].angular_damping = 1.0e6;
    let [linear, angular] = [linear, angular].map(|configure| {
        let mut test = Test::new(configure).init();
        for _ in 0..10 {
            test.update();
        }
        test.read_back().unwrap();
        test.hair.get_positions()[3].y
    });
    // Gravity cannot move a strand that loses all its linear velocity
    assert!(linear > -1.0e-6 && angular < -1.0e-4, "{linear} {angular}");
}

/// The planes of the last collision stay in their buffer, but count no more when the last hull is gone.
#[test]
fn hulls_that_leave() {
    let mut test = Test::new(no_change).init();
    let id = add_hull(&test.system, Vec3::new(0.2, -0.05, 0.0), EMotionType::Static);
    let mut new = Test::new(no_change).init();
    test.update();
    new.update();
    assert!(test.state() != new.state());
    test.system.get_body_interface().remove_body(id);
    test.hair.on_teleported();
    test.update();
    assert!(test.state() == new.state());
}

/// The lines and triangles that `hair` draws.
#[cfg(feature = "debug-renderer")]
fn drawn(hair: &Hair, settings: &HairDrawSettings) -> (Vec<rustyjolt_debug::RecordedLine>, usize) {
    use rustyjolt_debug::{Command, DebugRendererRecorder};
    let recorder = DebugRendererRecorder::default();
    hair.draw(settings, &recorder);
    recorder.end_frame();
    let bytes = recorder.take_bytes();
    let Some(Command::EndFrame(frame)) = Command::read(&mut bytes.as_slice()).unwrap() else { panic!("one frame") };
    (frame.lines, frame.triangles.len())
}

/// Before the first read-back the copies are empty, and before the first update they are zero.
#[cfg(feature = "debug-renderer")]
#[test]
fn draw_only_a_state_after_an_update() {
    let all = HairDrawSettings {
        draw_orientations: true,
        draw_unloaded_rods: true,
        draw_grid_density: true,
        draw_grid_velocity: true,
        ..Default::default()
    };
    let without_strands: Configure = |settings| {
        settings.sim_vertices.clear();
        settings.sim_strands.clear();
        settings.render_vertices.clear();
    };
    for (configure, strands) in [(no_change as Configure, true), (without_strands, false)] {
        let mut test = Test::new(configure);
        assert!(drawn(&test.hair, &all).0.is_empty());
        test = test.init();
        assert!(drawn(&test.hair, &all).0.is_empty());
        test.read_back().unwrap();
        // Without strands there is no rotation that could show that there was no update
        if strands {
            assert!(drawn(&test.hair, &all).0.is_empty());
        }
        test.update();
        test.read_back().unwrap();
        assert!(!drawn(&test.hair, &all).0.is_empty());
    }
}

/// Each of the three drawings of the grid also draws its box.
#[cfg(feature = "debug-renderer")]
#[test]
fn draw_the_box_of_the_grid() {
    let mut test = Test::new(no_change).init();
    test.update();
    test.read_back().unwrap();
    let none = HairDrawSettings { draw_rods: false, draw_initial_gravity: false, ..Default::default() };
    assert!(drawn(&test.hair, &none).0.is_empty());
    for settings in [
        HairDrawSettings { draw_neutral_density: true, ..none },
        HairDrawSettings { draw_grid_density: true, ..none },
        HairDrawSettings { draw_grid_velocity: true, ..none },
    ] {
        let lines = drawn(&test.hair, &settings).0;
        assert_eq!(lines.iter().filter(|line| line.color == Color::GREY).count(), 12);
    }
}
