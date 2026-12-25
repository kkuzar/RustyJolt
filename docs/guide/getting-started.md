# Getting started

After this page you have a program with a world in which a ball falls on a floor, and a loop with a fixed time step.

## Install

You need Rust 1.93 or newer. RustyJolt is on GitHub, not on crates.io:

```sh
cargo add rustyjolt --git https://github.com/kkuzar/RustyJolt --tag v0.1.0
```

This writes the line below into `Cargo.toml`:

```toml
[dependencies]
rustyjolt = { git = "https://github.com/kkuzar/RustyJolt", tag = "v0.1.0" }
```

Simulate with a release build, or let the debug build optimize its dependencies. Without optimization the engine is slow:

```toml
[profile.dev.package."*"]
opt-level = 3
```

| Feature | What it does |
|---|---|
| `double-precision` | Positions have `f64`, for large worlds |
| `object-layer-32` | An object layer has 32 bits and not 16 |
| `debug-renderer` | The `draw` functions, see [Debugging](debugging.md) |
| `profile` | Measures the parts of a step, see [Debugging](debugging.md) |

All features are off by default.

On x86-64, do not use Rust 1.95 or 1.96 with `-C target-feature=+avx`: the compiler gives wrong results in ray casts.

## The first world

```rust
use rustyjolt::core::JobSystemThreadPool;
use rustyjolt::math::{Quat, RVec3, Vec3};
use rustyjolt::physics::*;
use std::sync::Arc;

// Each body is in an object layer. The layers decide what collides.
const NON_MOVING: ObjectLayer = ObjectLayer(0);
const MOVING: ObjectLayer = ObjectLayer(1);

fn main() -> Result<(), Box<dyn std::error::Error>> {
    // Bodies that do not move do not need to collide with each other
    let mut pairs = ObjectLayerPairFilterTable::new(2);
    pairs.enable_collision(NON_MOVING, MOVING);
    pairs.enable_collision(MOVING, MOVING);

    // Two search trees: one for the static world and one for what moves
    let mut layers = BroadPhaseLayerInterfaceTable::new(2, 2);
    layers.map_object_to_broad_phase_layer(NON_MOVING, BroadPhaseLayer(0));
    layers.map_object_to_broad_phase_layer(MOVING, BroadPhaseLayer(1));
    let object_vs_broad = ObjectVsBroadPhaseLayerFilterTable::new(&layers, 2, &pairs, 2);

    let system = PhysicsSystem::new(PhysicsSystemSettings {
        max_bodies: 1024,
        num_body_mutexes: 0, // The default
        max_body_pairs: 1024,
        max_contact_constraints: 1024,
        broad_phase_layer_interface: Arc::new(layers),
        object_vs_broad_phase_layer_filter: Arc::new(object_vs_broad),
        object_layer_pair_filter: Arc::new(pairs),
    })?;
    let bodies = system.get_body_interface();

    // The floor. A box has its origin in its center, so the top is at height 0.
    let shape = BoxShape::new(Vec3::new(100.0, 1.0, 100.0), DEFAULT_CONVEX_RADIUS, None)?;
    let position = RVec3::new(0.0, -1.0, 0.0);
    let floor = BodyCreationSettings::new(shape, position, Quat::identity(), EMotionType::Static, NON_MOVING);
    bodies.create_and_add_body(&floor, EActivation::DontActivate)?;

    // A ball with a radius of 0.5 m, 10 m above the floor
    let shape = SphereShape::new(0.5, None)?;
    let position = RVec3::new(0.0, 10.0, 0.0);
    let ball = BodyCreationSettings::new(shape, position, Quat::identity(), EMotionType::Dynamic, MOVING);
    let ball = bodies.create_and_add_body(&ball, EActivation::Activate)?;

    // The worker threads. Keep the pool as long as you simulate.
    let pool = JobSystemThreadPool::new(None)?;
    let jobs = pool.job_system();

    // One second
    for _ in 0..60 {
        assert_eq!(system.update(1.0 / 60.0, 1, &jobs), EPhysicsUpdateError::NONE);
    }
    let height = bodies.get_position(ball)[1];
    println!("After 1 s the ball is at {height} m");
    assert!(height > 4.9 && height < 5.3);

    // Four more: now it lies on the floor and sleeps
    for _ in 0..240 {
        assert_eq!(system.update(1.0 / 60.0, 1, &jobs), EPhysicsUpdateError::NONE);
    }
    assert!((bodies.get_position(ball)[1] - 0.5).abs() < 0.05);
    assert!(!bodies.is_active(ball));
    Ok(())
}
```

What the parts are:

| Part | What it does |
|---|---|
| [`PhysicsSystem`](../api/rustyjolt_physics/struct.PhysicsSystem.html) | The world: all bodies and constraints |
| [`BodyInterface`](../api/rustyjolt_physics/struct.BodyInterface.html) | Creates, changes and reads bodies by their [`BodyID`](../api/rustyjolt_physics/struct.BodyID.html) |
| [`BodyCreationSettings`](../api/rustyjolt_physics/struct.BodyCreationSettings.html) | The description of a body: shape, position, motion type, layer and more |
| [`JobSystemThreadPool`](../api/rustyjolt_core/struct.JobSystemThreadPool.html) | The threads for a step. [`JobSystemSingleThreaded`](../api/rustyjolt_core/struct.JobSystemSingleThreaded.html) needs none |
| [`PhysicsSystem::update`](../api/rustyjolt_physics/struct.PhysicsSystem.html#method.update) | Moves the world forward by one time step |

Look at the result of `update`. A value other than `NONE` means that the engine ignored some contacts: see [The world](world.md#errors-of-a-step).

## The loop with a fixed time step

Frames do not have the same length, but the simulation needs steps of the same length. If the length changes, joints and stacks are less stable, and the result is different in each run. Collect the time of the frames, and simulate only full steps:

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
const STEP: f32 = 1.0 / 60.0;

# let shape = SphereShape::new(0.5, None)?;
# let position = RVec3::new(0.0, 10.0, 0.0);
# let ball = BodyCreationSettings::new(shape, position, Quat::identity(), EMotionType::Dynamic, MOVING);
# let ball = bodies.create_and_add_body(&ball, EActivation::Activate)?;
let mut time_left = 0.0;
let mut previous = bodies.get_position(ball);
let mut num_steps = 0;

// The lengths of four frames. Your program measures them with a clock.
for frame_time in [0.010_f32, 0.020, 0.033, 0.500] {
    // After a long break, do not simulate all of it: the next frame would be even longer
    time_left += frame_time.min(0.25);
    while time_left >= STEP {
        time_left -= STEP;
        previous = bodies.get_position(ball);
        assert_eq!(system.update(STEP, 1, &jobs), EPhysicsUpdateError::NONE);
        num_steps += 1;
    }

    // Draw between the last two steps, so that the movement is smooth
    let fraction = time_left / STEP;
    let current = bodies.get_position(ball);
    let to_draw = previous + fraction * Vec3::from(current - previous);
    assert!(to_draw[1] <= previous[1] && to_draw[1] >= current[1]);
}
assert_eq!(num_steps, 18);
# Ok(())
# }
```

- 1/60 s for each step is a good start.
- For slower steps, such as 1/30 s, give `update` 2 collision steps. It then simulates two steps of 1/60 s.
- Read input and apply forces before each step, not once for each frame: a force acts only for one call of `update`.

## The other pages

The examples of the next pages use the world of this page. Its lines are hidden: the button with the eye shows them. In the hidden lines there is also a function `step(seconds)`, which calls `update` 60 times for each second.

## More

- Complete programs: [`crates/rustyjolt/examples`](https://github.com/kkuzar/RustyJolt/tree/v0.1.0/crates/rustyjolt/examples).
- API: [`PhysicsSystem`](../api/rustyjolt_physics/struct.PhysicsSystem.html), [`BodyInterface`](../api/rustyjolt_physics/struct.BodyInterface.html), [`BodyCreationSettings`](../api/rustyjolt_physics/struct.BodyCreationSettings.html).
- Next: [The world](world.md)
