# The world

After this page you can set up a world for your project: its limits, its layers, its settings and its threads. You also know what an error of a step means.

```rust
use rustyjolt::core::{JobSystem, JobSystemSingleThreaded};
use rustyjolt::physics::*;
use std::sync::Arc;

// One layer, in which all bodies collide. `()` is the filter that lets everything collide.
let system = PhysicsSystem::new(PhysicsSystemSettings {
    max_bodies: 65536,
    num_body_mutexes: 0,
    max_body_pairs: 65536,
    max_contact_constraints: 10240,
    broad_phase_layer_interface: Arc::new(BroadPhaseLayerInterfaceTable::new(1, 1)),
    object_vs_broad_phase_layer_filter: Arc::new(()),
    object_layer_pair_filter: Arc::new(()),
})?;
let jobs: Arc<dyn JobSystem> = Arc::new(JobSystemSingleThreaded);
assert_eq!(system.update(1.0 / 60.0, 1, &jobs), EPhysicsUpdateError::NONE);
assert_eq!((system.get_num_bodies(), system.get_max_bodies()), (0, 65536));
# Ok::<(), InitError>(())
```

This is enough for a first test. For a real project use at least two layers, as in [Getting started](getting-started.md).

A program can have several worlds. They share nothing.

## Limits

The limits are fixed when you make the world. The memory for them is reserved then.

| Field | What it limits | When there are more |
|---|---|---|
| `max_bodies` | All bodies, at most 8388608 | `create_body` returns `CreateBodyError::Full` |
| `max_body_pairs` | Pairs of bodies whose bounding boxes touch, in one step | Some collisions are ignored |
| `max_contact_constraints` | Contacts between bodies, in one step | Some collisions are ignored |
| `num_body_mutexes` | The number of locks: a power of 2 up to 64, or 0 for the default | |

For a small game, 1024 for the first three is enough. For a real project start with 65536, 65536 and 10240.

## Layers

There are two kinds of layers:

- An [`ObjectLayer`](../api/rustyjolt_physics/struct.ObjectLayer.html) is a property of a body. It says what the body is, for example "static world", "moving", "debris" or "sensor".
- A [`BroadPhaseLayer`](../api/rustyjolt_physics/struct.BroadPhaseLayer.html) is a search tree. Each object layer belongs to one. Use few: for example one for what never moves and one for the rest. Then the engine does not update the tree of the static world in each step.

Three objects connect them:

| Field of the settings | Question | Ready to use |
|---|---|---|
| `broad_phase_layer_interface` | In which tree is an object layer? | [`BroadPhaseLayerInterfaceTable`](../api/rustyjolt_physics/struct.BroadPhaseLayerInterfaceTable.html) |
| `object_vs_broad_phase_layer_filter` | Does an object layer collide with anything in a tree? | [`ObjectVsBroadPhaseLayerFilterTable`](../api/rustyjolt_physics/struct.ObjectVsBroadPhaseLayerFilterTable.html) |
| `object_layer_pair_filter` | Do two object layers collide? | [`ObjectLayerPairFilterTable`](../api/rustyjolt_physics/struct.ObjectLayerPairFilterTable.html) |

You can also implement the traits yourself, as the [example in the API](../api/rustyjolt/index.html) does. The functions are called very often and from several threads, so make them short.

Debris that collides only with the static world:

```rust
use rustyjolt::physics::*;

const STATIC: ObjectLayer = ObjectLayer(0);
const MOVING: ObjectLayer = ObjectLayer(1);
const DEBRIS: ObjectLayer = ObjectLayer(2);

// In a new table nothing collides
let mut pairs = ObjectLayerPairFilterTable::new(3);
pairs.enable_collision(STATIC, MOVING);
pairs.enable_collision(MOVING, MOVING);
pairs.enable_collision(STATIC, DEBRIS);

let mut layers = BroadPhaseLayerInterfaceTable::new(3, 2);
layers.map_object_to_broad_phase_layer(STATIC, BroadPhaseLayer(0));
layers.map_object_to_broad_phase_layer(MOVING, BroadPhaseLayer(1));
layers.map_object_to_broad_phase_layer(DEBRIS, BroadPhaseLayer(1));

// This filter follows from the two others
let object_vs_broad = ObjectVsBroadPhaseLayerFilterTable::new(&layers, 2, &pairs, 3);
assert!(object_vs_broad.should_collide(DEBRIS, BroadPhaseLayer(0)));
assert!(!pairs.should_collide(DEBRIS, MOVING));
```

For layers that are made of group bits and mask bits, there are [`ObjectLayerPairFilterMask`](../api/rustyjolt_physics/struct.ObjectLayerPairFilterMask.html), [`BroadPhaseLayerInterfaceMask`](../api/rustyjolt_physics/struct.BroadPhaseLayerInterfaceMask.html) and [`ObjectVsBroadPhaseLayerFilterMask`](../api/rustyjolt_physics/struct.ObjectVsBroadPhaseLayerFilterMask.html).

To let single bodies ignore each other, for example the parts of one machine, use a collision group: see [Constraints](constraints.md#bodies-that-must-not-collide).

## Settings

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
system.set_gravity(Vec3::new(0.0, -1.62, 0.0)); // The moon

let mut settings = system.get_physics_settings();
settings.num_velocity_steps = 15; // Stiffer stacks and joints, but slower
system.set_physics_settings(settings);

# let ball = SphereShape::new(0.5, None)?;
# let position = RVec3::new(0.0, 10.0, 0.0);
# let ball = BodyCreationSettings::new(ball, position, Quat::identity(), EMotionType::Dynamic, MOVING);
# let ball = bodies.create_and_add_body(&ball, EActivation::Activate)?;
step(1.0);
let height = bodies.get_position(ball)[1];
assert!((height - 9.2).abs() < 0.05); // It fell 0.8 m
# Ok(())
# }
```

The [`PhysicsSettings`](../api/rustyjolt_physics/struct.PhysicsSettings.html) that you change most often:

| Field | Default | Meaning |
|---|---|---|
| `num_velocity_steps` | 10 | Iterations of the solver for velocities, at least 2. More is stiffer and slower |
| `num_position_steps` | 2 | Iterations that push bodies out of each other |
| `penetration_slop` | 0.02 m | How deep bodies can rest in each other |
| `speculative_contact_distance` | 0.02 m | The distance at which contacts start |
| `time_before_sleep` | 0.5 s | How long a body must be still before it sleeps |
| `point_velocity_sleep_threshold` | 0.03 m/s | What counts as still |
| `min_velocity_for_restitution` | 1 m/s | Slower bodies do not bounce |
| `allow_sleeping` | true | If bodies can sleep |

If your bodies are much smaller than 0.1 m, lower the two distances and the velocity for the sleep.

After you add many bodies at the start of a level, call [`PhysicsSystem::optimize_broad_phase`](../api/rustyjolt_physics/struct.PhysicsSystem.html#method.optimize_broad_phase) once. It makes the search trees better. It is slow, so do not call it for each step.

## Threads

`update` splits a step into jobs, and a [`JobSystem`](../api/rustyjolt_core/trait.JobSystem.html) runs them.

| Job system | When |
|---|---|
| `JobSystemThreadPool::new(None)` | The usual choice: one worker less than the number of CPUs, because the thread that calls `update` works too |
| `JobSystemThreadPool::new(Some(3))` | A fixed number of workers. 0 is valid |
| [`JobSystemSingleThreaded`](../api/rustyjolt_core/struct.JobSystemSingleThreaded.html) | Tests, small worlds, and targets without threads |
| Your own type | To use the threads that your program already has: implement [`JobSystem::max_concurrency`](../api/rustyjolt_core/trait.JobSystem.html#tymethod.max_concurrency) and [`JobSystem::queue_jobs`](../api/rustyjolt_core/trait.JobSystem.html#tymethod.queue_jobs) |

- A step uses at most 32 threads.
- The number of threads does not change the result of a step. [Determinism](determinism.md) has the exceptions.
- All functions of the world take `&self`, so you can share a `PhysicsSystem` between threads in an `Arc`.
- While a step runs, a function that needs a body waits in the other threads until the step ends.
- In a callback of the step such a function panics, because it would wait forever. See [Events](events.md#what-is-allowed).

## Errors of a step

`update` returns [`EPhysicsUpdateError`](../api/rustyjolt_physics/struct.EPhysicsUpdateError.html). The step is always complete, and the world stays valid. The error says that some contacts were ignored, so bodies can fall through each other.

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
# let system = PhysicsSystem::new(PhysicsSystemSettings {
#     max_bodies: 1024,
#     num_body_mutexes: 0,
#     max_body_pairs: 4,
#     max_contact_constraints: 4,
#     broad_phase_layer_interface: Arc::new(BroadPhaseLayerInterfaceTable::new(1, 1)),
#     object_vs_broad_phase_layer_filter: Arc::new(()),
#     object_layer_pair_filter: Arc::new(()),
# })?;
# let bodies = system.get_body_interface();
# // 1000 balls at one place, but the world has room for only 4 pairs and 4 contacts
# let shape = Shape::from(SphereShape::new(0.5, None)?);
# for _ in 0..1000 {
#     let (position, layer) = (RVec3::zero(), ObjectLayer(0));
#     let ball = BodyCreationSettings::new(shape.clone(), position, Quat::identity(), EMotionType::Dynamic, layer);
#     bodies.create_and_add_body(&ball, EActivation::Activate)?;
# }
let errors = system.update(1.0 / 60.0, 1, &jobs);
if errors != EPhysicsUpdateError::NONE {
    println!("A limit of the world is too low: {errors:?}");
}
# assert_ne!(errors, EPhysicsUpdateError::NONE);
# Ok(())
# }
```

| Flag | Fix |
|---|---|
| `BODY_PAIR_CACHE_FULL` | Raise `max_body_pairs` |
| `MANIFOLD_CACHE_FULL` | Raise `max_contact_constraints` |
| `CONTACT_CONSTRAINTS_FULL` | Raise `max_contact_constraints` |

If the numbers are very high, first look if many bodies are at the same place.

A panic in one of your callbacks comes out of `update`. The next update works, but the contacts of the last step are forgotten.

## More

- API: [`PhysicsSystemSettings`](../api/rustyjolt_physics/struct.PhysicsSystemSettings.html), [`PhysicsSettings`](../api/rustyjolt_physics/struct.PhysicsSettings.html), [`PhysicsSystem`](../api/rustyjolt_physics/struct.PhysicsSystem.html), [`JobSystem`](../api/rustyjolt_core/trait.JobSystem.html).
- Next: [Bodies](bodies.md)
