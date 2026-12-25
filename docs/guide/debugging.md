# Debugging

After this page you can see what the engine sees, record a run and play it again, and measure what costs time.

The functions of this page need features:

```sh
cargo add rustyjolt --git https://github.com/kkuzar/RustyJolt --tag v0.1.0 --features debug-renderer,profile
```

First run your program in a debug build. The engine then checks what it gets, and stops with a message for many mistakes. If you call a function at a place where it cannot lock, it panics, also in a release build:

- In a callback, or in the closure of `with_constraint`, the message has the name of the function.
- While you hold a body lock, the message has the names of the two locks, for example `PerBody`. A backtrace (`RUST_BACKTRACE=1`) shows the function.

## Drawing

Implement [`SimpleOutput`](../api/rustyjolt_debug/trait.SimpleOutput.html) with the lines of your renderer. All else is ready.

```rust
# use rustyjolt::core::{JobSystem, JobSystemSingleThreaded};
# use rustyjolt::math::{Quat, RVec3, Vec3};
# use rustyjolt::physics::*;
# use std::sync::Arc;
#
# const NON_MOVING: ObjectLayer = ObjectLayer(0);
# const MOVING: ObjectLayer = ObjectLayer(1);
#
# fn main() -> Result<(), Box<dyn std::error::Error>> {
# let mut pairs = ObjectLayerPairFilterTable::new(2);
# pairs.enable_collision(NON_MOVING, MOVING);
# pairs.enable_collision(MOVING, MOVING);
# let mut layers = BroadPhaseLayerInterfaceTable::new(2, 2);
# layers.map_object_to_broad_phase_layer(NON_MOVING, BroadPhaseLayer(0));
# layers.map_object_to_broad_phase_layer(MOVING, BroadPhaseLayer(1));
# let system = PhysicsSystem::new(PhysicsSystemSettings {
#     max_bodies: 1024,
#     num_body_mutexes: 0,
#     max_body_pairs: 1024,
#     max_contact_constraints: 1024,
#     object_vs_broad_phase_layer_filter: Arc::new(ObjectVsBroadPhaseLayerFilterTable::new(&layers, 2, &pairs, 2)),
#     broad_phase_layer_interface: Arc::new(layers),
#     object_layer_pair_filter: Arc::new(pairs),
# })?;
# let bodies = system.get_body_interface();
# let jobs: Arc<dyn JobSystem> = Arc::new(JobSystemSingleThreaded);
# let step = |seconds: f32| {
#     for _ in 0..(seconds * 60.0) as u32 {
#         assert_eq!(system.update(1.0 / 60.0, 1, &jobs), EPhysicsUpdateError::NONE);
#     }
# };
#
# // The floor: its top is at height 0
# let shape = BoxShape::new(Vec3::new(100.0, 1.0, 100.0), DEFAULT_CONVEX_RADIUS, None)?;
# let position = RVec3::new(0.0, -1.0, 0.0);
# let floor = BodyCreationSettings::new(shape, position, Quat::identity(), EMotionType::Static, NON_MOVING);
# let floor = bodies.create_and_add_body(&floor, EActivation::DontActivate)?;
# #[cfg(feature = "debug-renderer")]
# {
use rustyjolt::debug::*;
use rustyjolt::math::Color;
use std::sync::Mutex;

#[derive(Default)]
struct Lines(Mutex<Vec<(RVec3, RVec3, Color)>>);

impl SimpleOutput for Lines {
    fn draw_line(&self, from: RVec3, to: RVec3, color: Color) {
        self.0.lock().unwrap().push((from, to, color)); // Your renderer
    }

    fn draw_text_3d(&self, _position: RVec3, _text: &str, _color: Color, _height: f32) {}
}

let renderer = DebugRendererSimple::new(Lines::default());
renderer.set_camera_pos(RVec3::new(0.0, 2.0, 10.0)); // Far shapes get less detail

// After each step
let settings = BodyDrawSettings { draw_shape_color: EShapeColor::SleepColor, ..Default::default() };
system.draw_bodies(&settings, &renderer, None);
system.draw_constraints(&renderer);
system.draw_constraint_limits(&renderer);
(&renderer as &dyn DebugRenderer).next_frame();
# assert!(!renderer.output.0.lock().unwrap().is_empty());
# }
# Ok(())
# }
```

- Without your own `draw_triangle`, a triangle is three lines. Large meshes then give many lines.
- For a fast renderer that keeps the triangles on the GPU, implement [`DebugRenderer`](../api/rustyjolt_debug/trait.DebugRenderer.html) itself.
- [`BodyDrawSettings`](../api/rustyjolt_physics/struct.BodyDrawSettings.html) can also draw bounding boxes, velocities, masses and the constraints of soft bodies. The last argument of `draw_bodies` is a filter for bodies.

| [`EShapeColor`](../api/rustyjolt_physics/enum.EShapeColor.html) | Shows |
|---|---|
| `SleepColor` | Yellow moves, red sleeps, grey is static |
| `MotionTypeColor` | Grey is static, green is kinematic, each dynamic body has its own color |
| `IslandColor` | Which bodies are solved together |
| `ShapeTypeColor` | The class of the shape |

What happens inside a step, such as contact points, is drawn during the update:

```rust
# use rustyjolt::core::{JobSystem, JobSystemSingleThreaded};
# use rustyjolt::math::{Quat, RVec3, Vec3};
# use rustyjolt::physics::*;
# use std::sync::Arc;
#
# const NON_MOVING: ObjectLayer = ObjectLayer(0);
# const MOVING: ObjectLayer = ObjectLayer(1);
#
# fn main() -> Result<(), Box<dyn std::error::Error>> {
# let mut pairs = ObjectLayerPairFilterTable::new(2);
# pairs.enable_collision(NON_MOVING, MOVING);
# pairs.enable_collision(MOVING, MOVING);
# let mut layers = BroadPhaseLayerInterfaceTable::new(2, 2);
# layers.map_object_to_broad_phase_layer(NON_MOVING, BroadPhaseLayer(0));
# layers.map_object_to_broad_phase_layer(MOVING, BroadPhaseLayer(1));
# let system = PhysicsSystem::new(PhysicsSystemSettings {
#     max_bodies: 1024,
#     num_body_mutexes: 0,
#     max_body_pairs: 1024,
#     max_contact_constraints: 1024,
#     object_vs_broad_phase_layer_filter: Arc::new(ObjectVsBroadPhaseLayerFilterTable::new(&layers, 2, &pairs, 2)),
#     broad_phase_layer_interface: Arc::new(layers),
#     object_layer_pair_filter: Arc::new(pairs),
# })?;
# let bodies = system.get_body_interface();
# let jobs: Arc<dyn JobSystem> = Arc::new(JobSystemSingleThreaded);
# let step = |seconds: f32| {
#     for _ in 0..(seconds * 60.0) as u32 {
#         assert_eq!(system.update(1.0 / 60.0, 1, &jobs), EPhysicsUpdateError::NONE);
#     }
# };
#
# // The floor: its top is at height 0
# let shape = BoxShape::new(Vec3::new(100.0, 1.0, 100.0), DEFAULT_CONVEX_RADIUS, None)?;
# let position = RVec3::new(0.0, -1.0, 0.0);
# let floor = BodyCreationSettings::new(shape, position, Quat::identity(), EMotionType::Static, NON_MOVING);
# let floor = bodies.create_and_add_body(&floor, EActivation::DontActivate)?;
# #[cfg(feature = "debug-renderer")]
# {
use rustyjolt::debug::*;

let renderer = Arc::new(DebugRendererRecorder::new());
let switches = DrawSwitches { contact_point: true, ..Default::default() };
system.set_debug_renderer(Some(renderer.clone()), switches);
# let shape = SphereShape::new(0.5, None)?;
# let position = RVec3::new(0.0, 0.5, 0.0);
# let ball = BodyCreationSettings::new(shape, position, Quat::identity(), EMotionType::Dynamic, MOVING);
# bodies.create_and_add_body(&ball, EActivation::Activate)?;
step(0.1);
system.set_debug_renderer(None, DrawSwitches::default()); // Off again
# }
# Ok(())
# }
```

## Recording

[`DebugRendererRecorder`](../api/rustyjolt_debug/struct.DebugRendererRecorder.html) is a renderer that writes all that is drawn to a `.jor` file. You can record on one computer and look at it on another.

```rust
# use rustyjolt::core::{JobSystem, JobSystemSingleThreaded};
# use rustyjolt::math::{Quat, RVec3, Vec3};
# use rustyjolt::physics::*;
# use std::sync::Arc;
#
# const NON_MOVING: ObjectLayer = ObjectLayer(0);
# const MOVING: ObjectLayer = ObjectLayer(1);
#
# fn main() -> Result<(), Box<dyn std::error::Error>> {
# let mut pairs = ObjectLayerPairFilterTable::new(2);
# pairs.enable_collision(NON_MOVING, MOVING);
# pairs.enable_collision(MOVING, MOVING);
# let mut layers = BroadPhaseLayerInterfaceTable::new(2, 2);
# layers.map_object_to_broad_phase_layer(NON_MOVING, BroadPhaseLayer(0));
# layers.map_object_to_broad_phase_layer(MOVING, BroadPhaseLayer(1));
# let system = PhysicsSystem::new(PhysicsSystemSettings {
#     max_bodies: 1024,
#     num_body_mutexes: 0,
#     max_body_pairs: 1024,
#     max_contact_constraints: 1024,
#     object_vs_broad_phase_layer_filter: Arc::new(ObjectVsBroadPhaseLayerFilterTable::new(&layers, 2, &pairs, 2)),
#     broad_phase_layer_interface: Arc::new(layers),
#     object_layer_pair_filter: Arc::new(pairs),
# })?;
# let bodies = system.get_body_interface();
# let jobs: Arc<dyn JobSystem> = Arc::new(JobSystemSingleThreaded);
# let step = |seconds: f32| {
#     for _ in 0..(seconds * 60.0) as u32 {
#         assert_eq!(system.update(1.0 / 60.0, 1, &jobs), EPhysicsUpdateError::NONE);
#     }
# };
#
# // The floor: its top is at height 0
# let shape = BoxShape::new(Vec3::new(100.0, 1.0, 100.0), DEFAULT_CONVEX_RADIUS, None)?;
# let position = RVec3::new(0.0, -1.0, 0.0);
# let floor = BodyCreationSettings::new(shape, position, Quat::identity(), EMotionType::Static, NON_MOVING);
# let floor = bodies.create_and_add_body(&floor, EActivation::DontActivate)?;
# #[cfg(feature = "debug-renderer")]
# {
use rustyjolt::debug::*;
use std::io::Write;

let recorder = DebugRendererRecorder::new();
# let mut file = Vec::new();
# /*
let mut file = std::fs::File::create("run.jor")?;
# */
for _ in 0..3 {
    system.update(1.0 / 60.0, 1, &jobs);
    system.draw_bodies(&BodyDrawSettings::default(), &recorder, None);
    recorder.end_frame();
    file.write_all(&recorder.take_bytes())?;
}
# struct Nothing;
# impl SimpleOutput for Nothing {
#     fn draw_line(&self, _: RVec3, _: RVec3, _: rustyjolt::math::Color) {}
#     fn draw_text_3d(&self, _: RVec3, _: &str, _: rustyjolt::math::Color, _: f32) {}
# }
# let target = DebugRendererSimple::new(Nothing);
# let mut playback = DebugRendererPlayback::new(&target);
# playback.parse(&mut file.as_slice())?;
# assert_eq!(playback.num_frames(), 3);
# }
# Ok(())
# }
```

To look at it, clone the [repository](https://github.com/kkuzar/RustyJolt) with its submodule, and start the viewer there. The viewer uses shaders of Jolt, which are in the submodule:

```sh
git clone --recurse-submodules https://github.com/kkuzar/RustyJolt
cd RustyJolt
cargo run --release -p rustyjolt-testbed -- view /path/to/run.jor
```

- The viewer needs Rust 1.95 or newer.
- For a file from a program with `double-precision`, give the viewer `--features double-precision` too.
- With [`DebugRendererPlayback`](../api/rustyjolt_debug/struct.DebugRendererPlayback.html) you can play the file in your own program.

## Measuring

With the feature `profile` the engine measures its parts. Without it, the calls are not in the program.

```rust
# use rustyjolt::core::{JobSystem, JobSystemSingleThreaded};
# use rustyjolt::math::{Quat, RVec3, Vec3};
# use rustyjolt::physics::*;
# use std::sync::Arc;
#
# const NON_MOVING: ObjectLayer = ObjectLayer(0);
# const MOVING: ObjectLayer = ObjectLayer(1);
#
# fn main() -> Result<(), Box<dyn std::error::Error>> {
# let mut pairs = ObjectLayerPairFilterTable::new(2);
# pairs.enable_collision(NON_MOVING, MOVING);
# pairs.enable_collision(MOVING, MOVING);
# let mut layers = BroadPhaseLayerInterfaceTable::new(2, 2);
# layers.map_object_to_broad_phase_layer(NON_MOVING, BroadPhaseLayer(0));
# layers.map_object_to_broad_phase_layer(MOVING, BroadPhaseLayer(1));
# let system = PhysicsSystem::new(PhysicsSystemSettings {
#     max_bodies: 1024,
#     num_body_mutexes: 0,
#     max_body_pairs: 1024,
#     max_contact_constraints: 1024,
#     object_vs_broad_phase_layer_filter: Arc::new(ObjectVsBroadPhaseLayerFilterTable::new(&layers, 2, &pairs, 2)),
#     broad_phase_layer_interface: Arc::new(layers),
#     object_layer_pair_filter: Arc::new(pairs),
# })?;
# let bodies = system.get_body_interface();
# let jobs: Arc<dyn JobSystem> = Arc::new(JobSystemSingleThreaded);
# let step = |seconds: f32| {
#     for _ in 0..(seconds * 60.0) as u32 {
#         assert_eq!(system.update(1.0 / 60.0, 1, &jobs), EPhysicsUpdateError::NONE);
#     }
# };
#
# // The floor: its top is at height 0
# let shape = BoxShape::new(Vec3::new(100.0, 1.0, 100.0), DEFAULT_CONVEX_RADIUS, None)?;
# let position = RVec3::new(0.0, -1.0, 0.0);
# let floor = BodyCreationSettings::new(shape, position, Quat::identity(), EMotionType::Static, NON_MOVING);
# let floor = bodies.create_and_add_body(&floor, EActivation::DontActivate)?;
# #[cfg(feature = "profile")]
# {
use rustyjolt::core::profiler;

profiler::start();
system.update(1.0 / 60.0, 1, &jobs);
{
    rustyjolt::core::profile!("My game"); // Your own code, until the end of the block
}
let frame = profiler::next_frame(); // Call it once for each frame
profiler::stop();

for thread in &frame.threads {
    for sample in thread.samples.iter().filter(|sample| sample.depth == 0) {
        println!("{}: {} ns", sample.name, sample.end - sample.start);
    }
}
# assert!(frame.threads[0].samples.iter().any(|sample| sample.name == "My game"));
let json = frame.to_json(); // A file for https://ui.perfetto.dev
# assert!(json.contains("PhysicsSystem::Update"));
# }
# Ok(())
# }
```

On `wasm32-unknown-unknown` there is no clock, so the profiler measures nothing there.

## Finding a difference

If two runs should be equal and are not, save the state after each step and compare: see [Determinism](determinism.md#find-the-first-difference).

## More

- API: [`DebugRenderer`](../api/rustyjolt_debug/trait.DebugRenderer.html), [`DebugRendererSimple`](../api/rustyjolt_debug/struct.DebugRendererSimple.html), [`BodyDrawSettings`](../api/rustyjolt_physics/struct.BodyDrawSettings.html), [`DrawSwitches`](../api/rustyjolt_debug/struct.DrawSwitches.html), [`ProfileFrame`](../api/rustyjolt_core/profiler/struct.ProfileFrame.html).
- Next: [Determinism](determinism.md)
