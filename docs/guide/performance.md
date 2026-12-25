# Performance

After this page you know which settings make a program fast, what costs time in a step, and how fast RustyJolt is compared with the C++ library.

First measure your own program. This is the smallest way; the [profiler](debugging.md#measuring) shows the parts of a step:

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
use std::time::Instant;

let shape = Shape::from(BoxShape::new(Vec3::replicate(0.5), DEFAULT_CONVEX_RADIUS, None)?);
for i in 0..200 {
    let position = RVec3::zero() + Vec3::new((i % 10) as f32 * 1.5, 0.5 + (i / 10) as f32 * 1.1, 0.0);
    let settings =
        BodyCreationSettings::new(shape.clone(), position, Quat::identity(), EMotionType::Dynamic, MOVING);
    bodies.create_and_add_body(&settings, EActivation::Activate)?;
}
system.optimize_broad_phase()?;

let mut slowest = std::time::Duration::ZERO;
for _ in 0..60 {
    let start = Instant::now();
    system.update(1.0 / 60.0, 1, &jobs);
    slowest = slowest.max(start.elapsed());
}
let active = system.get_num_active_bodies(EBodyType::RigidBody);
println!("The slowest step: {slowest:?}, {active} active bodies");
# assert!(slowest > std::time::Duration::ZERO && active <= 200);
# Ok(())
# }
```

## Build

| Do | Why |
|---|---|
| Use `--release`, or `opt-level = 3` for dependencies in the `dev` profile | See [Getting started](getting-started.md#install) |
| Set `lto = "thin"` and `codegen-units = 1` in your release profile | The benchmarks use these settings |
| Leave `double-precision`, `debug-renderer` and `profile` off if you do not need them | They add work. How much was not measured |

On x86-64, `-C target-cpu=x86-64-v3` made most of the measured scenes up to 5% faster, but one scene 9% slower. Equal results are not promised for this setting yet. Do not use `-C target-feature=+avx` with Rust 1.95 or 1.96: ray casts give wrong results.

## Threads

- Make one [`JobSystemThreadPool`](../api/rustyjolt_core/struct.JobSystemThreadPool.html) for the program and use it for all worlds.
- For a small world, also try [`JobSystemSingleThreaded`](../api/rustyjolt_core/struct.JobSystemSingleThreaded.html): it does not need to wake threads. From which size more threads are faster was not measured, so measure your world.

## What costs time

This table comes from how the engine works. The gains were not measured, so measure before and after a change.

| Costs | Do this |
|---|---|
| Active bodies | Let them sleep. A body that sleeps costs almost nothing. Do not wake all bodies in each step |
| Pairs that only a listener or a sensor refuses | Use object layers. They are the cheapest filter |
| Moving bodies in the tree of the static world | Give the static world its own broad phase layer |
| Hulls with many corners, cylinders, compounds with many parts | Spheres, capsules, boxes. For debris almost nobody sees the difference |
| `LinearCast` | Only for small and fast bodies |
| `enhanced_internal_edge_removal` | Only for bodies that slide over meshes |
| `num_velocity_steps` | Raise it for one joint, not for the world |
| 2 collision steps | Twice the work. Use one with 1/60 s |
| Queries with all hits | [`AnyHitCollisionCollector`](../api/rustyjolt_physics/struct.AnyHitCollisionCollector.html) or `cast_ray`, and filters |
| Adding many bodies one by one | [Together](bodies.md#many-bodies-at-once), and then [`PhysicsSystem::optimize_broad_phase`](../api/rustyjolt_physics/struct.PhysicsSystem.html#method.optimize_broad_phase) |
| Making large meshes at the start | [Save the shapes](saving.md#shapes) |
| Soft bodies with many vertices, hair | Fewer vertices and iterations |

## Memory

The limits of the world take memory when it is made, also when it is empty. A contact takes 672 bytes. In a measurement, a world with 1.05 million boxes needed 2117 MiB, and one with 2.1 million boxes needed 4358 MiB. A program with a mesh of 2 million triangles needed 290 MiB, and with 8 million 1154 MiB.

Bodies with the same shape should share it: clone the [`Shape`](../api/rustyjolt_physics/enum.Shape.html), do not make it again.

## Compared with C++

A step takes 1.00 to 1.45 times as long as in Jolt with one thread, and up to 1.49 times with 8 threads on 4 processors. Some scenes with one thread:

| Scene | arm64 | x86-64 |
|---|---|---|
| 160 ragdolls with motors fall on a level | 1.29 | 1.45 |
| 200 cars | 1.23 | 1.30 |
| Boxes and spheres on two height fields | 1.20 | 1.24 |
| A pyramid of 1,240 boxes | 1.12 | 1.15 |
| 100 virtual characters among boxes and stairs | 1.08 | 1.12 |
| A cloth of 100 x 100 vertices and 9 boxes | 1.00 | 1.06 |

The numbers are from Linux machines. macOS, Windows and phones were not measured. [BENCHMARKS.md](https://github.com/kkuzar/RustyJolt/blob/master/BENCHMARKS.md) has all scenes, the way of measuring and the limits of these numbers.

## More

- API: [`JobSystemThreadPool`](../api/rustyjolt_core/struct.JobSystemThreadPool.html), [`PhysicsSettings`](../api/rustyjolt_physics/struct.PhysicsSettings.html), [`PhysicsSystem::get_body_stats`](../api/rustyjolt_physics/struct.PhysicsSystem.html#method.get_body_stats).
- Next: [Troubleshooting](troubleshooting.md)
