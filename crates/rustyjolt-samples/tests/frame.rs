// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The parts of the frame that the finished samples do not use: listener, labels, keys, state, camera and settings.

#![cfg_attr(not(feature = "double-precision"), allow(clippy::useless_conversion))]

use rustyjolt_core::JobSystemThreadPool;
use rustyjolt_debug::*;
use rustyjolt_geometry::AABox;
use rustyjolt_math::*;
use rustyjolt_physics::*;
use rustyjolt_samples::*;
use rustyjolt_stream::{BinaryState, StreamIn};
use std::cell::RefCell;
use std::sync::atomic::{AtomicU32, Ordering::Relaxed};
use std::sync::{Arc, Mutex, Weak};

/// Keeps the texts.
#[derive(Default)]
struct Texts(DebugRendererBase, Mutex<Vec<(RVec3, String, f32)>>);

impl DebugRenderer for Texts {
    fn base(&self) -> &DebugRendererBase {
        &self.0
    }
    fn draw_line(&self, _: RVec3, _: RVec3, _: Color) {}
    fn draw_triangle(&self, _: [RVec3; 3], _: Color, _: CastShadow) {}
    fn create_triangle_batch(&self, _: &[Triangle]) -> Batch {
        Batch::new(())
    }
    fn create_indexed_batch(&self, _: &[Vertex], _: &[u32]) -> Batch {
        Batch::new(())
    }
    fn draw_geometry_with_bounds(&self, _: &GeometryInstance, _: &GeometryRef) {}
    fn draw_text_3d(&self, position: RVec3, text: &str, _: Color, height: f32) {
        log(format!("draw_text_3d {text}"));
        self.1.lock().unwrap().push((position, text.into(), height));
    }
}

#[derive(Default)]
struct Contacts {
    count: AtomicU32,
    /// Must not keep the world alive.
    system: Mutex<Weak<PhysicsSystem>>,
}

impl ContactListener for Contacts {
    fn on_contact_added(&self, _: StepContext, _: BodyRef, _: BodyRef, _: &ContactManifold, _: &mut ContactSettings) {
        assert!(self.system.lock().unwrap().upgrade().is_some());
        self.count.fetch_add(1, Relaxed);
    }
}

/// A ball that the keys push, and that the camera follows.
#[derive(Default)]
struct Ball {
    contacts: Arc<Contacts>,
    body: BodyID,
    push: f32,
    frames: u32,
    height: f32,
    jump: bool,
    triangles: bool,
}

impl Sample for Ball {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        *self.contacts.system.lock().unwrap() = Arc::downgrade(&context.system);
        if self.triangles {
            context.create_large_triangle_floor()?
        } else {
            context.create_floor(200.0)?
        };
        let (position, motion) = (RVec3::new(0.0, Real::from(self.height), 0.0), EMotionType::Dynamic);
        let shape = SphereShape::new(1.0, None)?;
        let settings = BodyCreationSettings::new(shape, position, Quat::identity(), motion, layers::MOVING);
        self.body = context.body_interface().create_and_add_body(&settings, EActivation::Activate)?;
        context.set_body_label(self.body, "wrong");
        context.set_body_label(self.body, "ball");
        Ok(())
    }

    fn contact_listener(&self) -> Option<Arc<dyn ContactListener>> {
        Some(self.contacts.clone())
    }

    fn process_input(&mut self, _: &mut SampleContext, params: &InputParams) {
        self.push = if params.keyboard.is_key_pressed(Key::Up) { params.camera.forward.get_x() } else { 0.0 };
    }

    fn pre_physics_update(&mut self, context: &mut SampleContext, _: &PreUpdateParams) {
        self.frames += 1;
        let velocity = Vec3::new(self.push, 0.0, 0.0);
        context.body_interface().add_linear_velocity(self.body, velocity);
        if std::mem::take(&mut self.jump) {
            context.body_interface().add_linear_velocity(self.body, Vec3::new(0.0, 50.0, 0.0));
        }
    }

    fn save_input_state(&self, _: &SampleContext, stream: &mut StateRecorder) -> std::io::Result<()> {
        self.push.save_binary_state(stream)
    }

    fn restore_input_state(&mut self, _: &SampleContext, stream: &mut StateRecorder) -> std::io::Result<()> {
        self.push.restore_binary_state(&mut StreamIn::without_factory(stream))
    }

    fn save_state(&self, _: &SampleContext, stream: &mut StateRecorder) -> std::io::Result<()> {
        self.frames.save_binary_state(stream)
    }

    fn restore_state(&mut self, _: &SampleContext, stream: &mut StateRecorder) -> std::io::Result<()> {
        self.frames.restore_binary_state(&mut StreamIn::without_factory(stream))
    }

    fn get_initial_camera(&self, camera: &mut CameraState) {
        camera.pos = RVec3::new(-10.0, 0.0, 0.0);
        camera.forward = Vec3::axis_x();
    }

    fn get_camera_pivot(&self, context: &SampleContext, heading: f32, pitch: f32) -> RMat44 {
        assert_eq!((heading, pitch), (0.0, 0.0));
        RMat44::translation(context.body_interface().get_position(self.body))
    }

    fn get_world_scale(&self) -> f32 {
        2.0
    }

    fn settings(&mut self) -> Vec<Setting<'_>> {
        let height = Value::Float { value: &mut self.height, min: 0.0, max: 10.0, step: 0.5 };
        vec![
            Setting { name: "Height".into(), value: height, restart: true },
            Setting { name: "Triangles".into(), value: Value::Bool(&mut self.triangles), restart: true },
            Setting { name: "Jump".into(), value: Value::Button(&mut self.jump), restart: false },
        ]
    }
}

fn state(runner: &Runner) -> StateRecorder {
    let mut stream = StateRecorder::default();
    runner.save_state(&mut stream).unwrap();
    stream
}

#[test]
fn a_sample_with_all_parts() {
    let renderer = Arc::new(Texts::default());
    let pool = JobSystemThreadPool::new(Some(0)).unwrap();
    let create = || Box::new(Ball { height: 1.0, ..Ball::default() }) as Box<dyn Sample>;
    let mut runner = Runner::new(create, pool.job_system(), renderer.clone()).ok().unwrap();
    assert_eq!(runner.world_camera().pos, RVec3::new(-10.0, 1.0, 0.0));

    let mut up = Keyboard::default();
    up.press(Key::Up);
    for keyboard in [Keyboard::default(), up] {
        let mut draws = 0;
        assert_eq!(runner.step(keyboard, |_| draws += 1), EPhysicsUpdateError::NONE);
        assert_eq!(draws, 1);
    }
    let texts = renderer.1.lock().unwrap().clone();
    assert_eq!(texts.len(), 2);
    assert_eq!(texts[0], (RVec3::new(0.0, 1.0, 0.0), "ball".into(), 1.0));
    assert!(runner.world_camera().pos.get_x() > -10.0, "the key pushes the ball and the camera follows");

    // The same frame again after a restore
    let mut before = state(&runner);
    runner.step(up, |_| ());
    let after = state(&runner);
    assert!(!before.is_equal(&after));
    runner.restore_state(&mut before).unwrap();
    runner.step(up, |_| ());
    assert!(state(&runner).is_equal(&after));

    // A restart keeps the settings but not a pressed button, and frees the old world
    for mut setting in runner.settings() {
        match &mut setting.value {
            Value::Float { value, .. } => **value = 3.0,
            Value::Bool(value) | Value::Button(value) => **value = true,
            _ => unreachable!(),
        }
    }
    let old = Arc::downgrade(&runner.context().system);
    let mut runner = runner.restart().ok().unwrap();
    assert!(old.upgrade().is_none());
    assert_eq!(runner.world_camera().pos, RVec3::new(-10.0, 3.0, 0.0));
    let jump = runner.settings().into_iter().find(|setting| setting.name == "Jump").unwrap();
    assert!(matches!(jump.value, Value::Button(false)));
    (0..120).for_each(|_| _ = runner.step(Keyboard::default(), |_| ()));
    let height = runner.world_camera().pos.get_y();
    assert!((height - 1.0).abs() < 0.05, "{height}: lies on the triangles");
}

#[test]
fn a_sample_that_fails_gives_its_error() {
    struct Bad;
    impl Sample for Bad {
        fn initialize(&mut self, _: &mut SampleContext) -> Result<(), Error> {
            assets::read_asset("no_such_file")?;
            Ok(())
        }
    }
    let pool = JobSystemThreadPool::new(Some(0)).unwrap();
    let error = Runner::new(|| Box::new(Bad), pool.job_system(), Arc::new(Texts::default())).err().unwrap();
    assert!(error.to_string().contains("no_such_file"), "{error}");
}

/// Two settings with one name are an error, because a restart could not tell which value is whose.
#[test]
fn the_names_of_the_settings_are_unique() {
    #[derive(Default)]
    struct Twice(bool, bool);
    impl Sample for Twice {
        fn initialize(&mut self, _: &mut SampleContext) -> Result<(), Error> {
            Ok(())
        }
        fn settings(&mut self) -> Vec<Setting<'_>> {
            let setting = |value| Setting { name: "Limit Min".into(), value: Value::Bool(value), restart: true };
            vec![setting(&mut self.0), setting(&mut self.1)]
        }
    }
    let pool = JobSystemThreadPool::new(Some(0)).unwrap();
    let error = Runner::new(|| Box::<Twice>::default(), pool.job_system(), Arc::new(Texts::default())).err().unwrap();
    assert_eq!(error.to_string(), "two settings have the name Limit Min");
}

thread_local! {
    /// The calls of `Calls` in this thread. Without other threads the callbacks of the update are here too.
    static LOG: RefCell<Vec<String>> = const { RefCell::new(Vec::new()) };
}

thread_local! {
    /// What `find_bodies` gives at the end of `Calls::initialize`.
    static FOUND: RefCell<Vec<BodyID>> = const { RefCell::new(Vec::new()) };
}

fn log(line: impl Into<String>) {
    LOG.with_borrow_mut(|log| log.push(line.into()));
}

fn take_log() -> Vec<String> {
    LOG.take()
}

struct LogListener;

impl Drop for LogListener {
    fn drop(&mut self) {
        log("drop listener");
    }
}

impl ContactListener for LogListener {
    fn on_contact_added(&self, _: StepContext, _: BodyRef, _: BodyRef, _: &ContactManifold, _: &mut ContactSettings) {
        log("contact");
    }
}

struct LogStep;

impl PhysicsStepListener for LogStep {
    fn on_step(&self, context: &StepListenerContext) {
        log(format!("update {} {} {}", context.delta_time, context.is_first_step, context.is_last_step));
    }
}

/// The bodies in the order in which the broad phase finds them.
fn find_bodies(context: &SampleContext) -> Vec<BodyID> {
    let mut found = AllHitCollisionCollector::default();
    let bounds = AABox::new(Vec3::replicate(-1000.0), Vec3::replicate(1000.0));
    context.system.get_broad_phase_query().collide_aabox(&bounds, &mut found, &(), &());
    found.hits
}

/// Writes each call and its values to the log. A part of its state changes in each phase of the frame.
#[derive(Default)]
struct Calls {
    /// Counts the calls that can move the camera.
    moves: f32,
}

impl Sample for Calls {
    fn get_world_scale(&self) -> f32 {
        log("get_world_scale");
        2.0
    }

    fn contact_listener(&self) -> Option<Arc<dyn ContactListener>> {
        log("contact_listener");
        Some(Arc::new(LogListener))
    }

    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        let character = CharacterID::next_character_id().get_value();
        let max_bodies = context.system.get_max_bodies();
        log(format!("initialize, scale {}, character {character}, {max_bodies} bodies", context.world_scale));
        context.system.add_step_listener(Arc::new(LogStep));
        context.create_floor(10.0)?;
        for i in 0..10 {
            let position = RVec3::new(Real::from((i * 7 % 10) as f32 * 3.0), 0.9, 0.0);
            let (shape, motion) = (SphereShape::new(1.0, None)?, EMotionType::Dynamic);
            let settings = BodyCreationSettings::new(shape, position, Quat::identity(), motion, layers::MOVING);
            let body = context.body_interface().create_and_add_body(&settings, EActivation::DontActivate)?;
            if i == 0 {
                context.body_interface().activate_body(body);
                context.set_body_label(body, "label");
            }
        }
        FOUND.set(find_bodies(context));
        Ok(())
    }

    fn get_initial_camera(&self, camera: &mut CameraState) {
        let expected = RVec3::new(60.0, 20.0, 60.0);
        assert_eq!(*camera, CameraState { pos: expected, forward: -Vec3::from(expected).normalized(), ..*camera });
        log("get_initial_camera");
        camera.pos = RVec3::new(1.0, 2.0, 3.0);
        camera.forward = Vec3::new(0.0, 0.6, 0.8);
    }

    /// Turns around the x axis by 90 degrees.
    fn get_camera_pivot(&self, _: &SampleContext, heading: f32, pitch: f32) -> RMat44 {
        log(format!("get_camera_pivot {heading:.4} {pitch:.4}"));
        let translation = RVec3::new(Real::from(self.moves), 0.0, 0.0);
        RMat44::rotation_translation(Quat::rotation(Vec3::axis_x(), 0.5 * JPH_PI), translation)
    }

    fn process_input(&mut self, _: &mut SampleContext, params: &InputParams) {
        let up = params.keyboard.is_key_pressed(Key::Up);
        log(format!("process_input {} {up} {}", params.delta_time, show(&params.camera)));
        self.moves += 1.0;
    }

    fn pre_physics_update(&mut self, _: &mut SampleContext, params: &PreUpdateParams) {
        log(format!("pre_physics_update {} {}", params.delta_time, show(&params.camera)));
        self.moves += 10.0;
    }

    fn post_physics_update(&mut self, _: &mut SampleContext, delta_time: f32) {
        log(format!("post_physics_update {delta_time}"));
        self.moves += 100.0;
    }

    fn save_input_state(&self, _: &SampleContext, _: &mut StateRecorder) -> std::io::Result<()> {
        log("save_input_state");
        Ok(())
    }

    fn save_state(&self, _: &SampleContext, _: &mut StateRecorder) -> std::io::Result<()> {
        log("save_state");
        Ok(())
    }

    fn restore_input_state(&mut self, _: &SampleContext, _: &mut StateRecorder) -> std::io::Result<()> {
        log("restore_input_state");
        Ok(())
    }

    fn restore_state(&mut self, _: &SampleContext, _: &mut StateRecorder) -> std::io::Result<()> {
        log("restore_state");
        Ok(())
    }
}

fn show(camera: &CameraState) -> String {
    let number = |v: f32| (v * 10.0).round() / 10.0 + 0.0;
    let vec = |v: Vec3| [v.get_x(), v.get_y(), v.get_z()].map(number);
    format!("{:?} {:?} {:?}", vec(Vec3::from(camera.pos)), vec(camera.forward), vec(camera.up))
}

/// The order of `Run` in `oracle/samples/Main.cpp`, and the values that each call gets.
#[test]
fn a_frame_has_the_order_of_c_plus_plus() {
    let pool = JobSystemThreadPool::new(Some(0)).unwrap();
    let new = || Runner::new(|| Box::<Calls>::default(), pool.job_system(), Arc::new(Texts::default())).ok().unwrap();
    let start =
        ["get_world_scale", "contact_listener", "initialize, scale 2, character 1, 10240 bodies", "get_initial_camera"];
    drop(new());
    take_log();
    let mut runner = new();
    assert_eq!(take_log(), start);
    let found = find_bodies(runner.context());
    assert_ne!(FOUND.take(), found, "optimize_broad_phase makes a new tree, which has another order");
    assert_eq!(found.len(), 11);

    let mut up = Keyboard::default();
    up.press(Key::Up);
    for (x, keyboard, pressed) in [(1.0, up, true), (112.0, Keyboard::default(), false)] {
        assert_eq!(runner.step(keyboard, |_| log("draw_world")), EPhysicsUpdateError::NONE);
        // The camera from before the keys
        let camera = format!("[{x:.1}, -3.0, 2.0] [0.0, -0.8, 0.6] [0.0, 0.0, 1.0]");
        let mut expected = vec![
            "get_camera_pivot 1.5708 0.6435".into(),
            format!("process_input {DELTA_TIME} {pressed} {camera}"),
            "draw_world".into(),
            "draw_text_3d label".into(),
            format!("pre_physics_update {DELTA_TIME} {camera}"),
            format!("update {DELTA_TIME} true true"),
        ];
        if pressed {
            expected.push("contact".into());
        }
        expected.push(format!("post_physics_update {DELTA_TIME}"));
        assert_eq!(take_log(), expected);
    }

    let mut stream = state(&runner);
    runner.restore_state(&mut stream).unwrap();
    assert_eq!(take_log(), ["save_input_state", "save_state", "restore_input_state", "restore_state"]);

    // The end of the runner takes the listener from a world that lives on
    let system = runner.context().system.clone();
    drop(runner);
    assert_eq!(take_log(), ["drop listener"]);
    drop(system);
}

/// The terrains against the formulas of `Test.cpp`, because no sample with one is ported yet.
#[test]
fn terrains() {
    /// The highest point of a terrain with n * n points.
    fn highest(n: usize, max_height: f32) -> f32 {
        let at = |i: usize| i as f32 * 8.0 / n as f32;
        let points = (0..n * n).map(|i| perlin_noise3(at(i % n), 0.0, at(i / n), 256, 256, 256));
        max_height * points.fold(f32::MIN, |a, b| if b > a { b } else { a })
    }
    struct Terrains;
    impl Sample for Terrains {
        fn get_world_scale(&self) -> f32 {
            2.0
        }
        fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
            let bodies = context.system.get_body_lock_interface();
            let bounds = |id| bodies.read(id).unwrap().body().get_world_space_bounds();
            let id = context.create_mesh_terrain()?;
            assert!((bounds(id).max.get_y() - highest(100, 6.0)).abs() < 0.01);
            assert_eq!((bounds(id).min.get_x(), bounds(id).max.get_z()), (-100.0, 100.0));
            // One ray for each of the two triangles of a cell: both look up
            for (x, z) in [(0.5, 1.5), (1.5, 0.5)] {
                let ray = RRayCast { origin: RVec3::new(x, 50.0, z), direction: Vec3::new(0.0, -100.0, 0.0) };
                let hit = context.system.get_narrow_phase_query().cast_ray(&ray, 1.1, &(), &(), &()).unwrap();
                assert_eq!(hit.body_id, id);
                let normal = |body: BodyRef| body.get_world_space_surface_normal(hit.sub_shape_id2, ray.origin);
                assert!(normal(bodies.read(id).unwrap().body()).get_y() > 0.0);
            }

            // After the rays, because they cannot hit a height field yet
            let height_field = bounds(context.create_height_field_terrain()?);
            assert!((height_field.max.get_y() - highest(128, 10.0)).abs() < 0.01, "{height_field:?}");
            assert_eq!((height_field.min.get_x(), height_field.min.get_z()), (-128.0, -128.0));
            Ok(())
        }
    }
    let pool = JobSystemThreadPool::new(Some(0)).unwrap();
    assert!(Runner::new(|| Box::new(Terrains), pool.job_system(), Arc::new(Texts::default())).is_ok());
}
