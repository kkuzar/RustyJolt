# Determinism

After this page you know what makes two runs equal, and what in your own code can break it. You need this for lockstep network games, for rollback and for replays.

RustyJolt promises: the same calls in the same order give the same result in every bit. This holds for different CPUs, operating systems and numbers of threads.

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
use rustyjolt::core::JobSystemThreadPool;

let shape = Shape::from(BoxShape::new(Vec3::replicate(0.5), DEFAULT_CONVEX_RADIUS, None)?);
for i in 0..20 {
    let position = RVec3::zero() + Vec3::new(0.1 * (i % 3) as f32, 1.0 + 1.1 * i as f32, 0.0);
    let settings =
        BodyCreationSettings::new(shape.clone(), position, Quat::identity(), EMotionType::Dynamic, MOVING);
    bodies.create_and_add_body(&settings, EActivation::Activate)?;
}
let mut start = StateRecorder::default();
system.save_state(&mut start, EStateRecorderState::ALL, None)?;

let run = |jobs: &Arc<dyn JobSystem>| -> std::io::Result<StateRecorder> {
    for _ in 0..120 {
        system.update(1.0 / 60.0, 1, jobs);
    }
    let mut end = StateRecorder::default();
    system.save_state(&mut end, EStateRecorderState::ALL, None)?;
    Ok(end)
};
let one_thread = run(&jobs)?;

start.rewind();
system.restore_state(&mut start, None)?;
let pool = JobSystemThreadPool::new(Some(3))?;
let four_threads = run(&pool.job_system())?;
assert!(one_thread.is_equal(&four_threads));
# Ok(())
# }
```

## What you must do

| Do | Because |
|---|---|
| Use the same version of RustyJolt and the same features | Another version or `double-precision` gives other numbers |
| Use a fixed time step | The length of a frame is different in each run |
| Add, change and remove bodies and constraints in the same order, between the same steps | The IDs and the order of the solver depend on it |
| Give the same input in the same step | |
| Choose limits that are never full | Which contacts are lost is not fixed. Look at the result of `update` |
| Do not enable CPU features such as `-C target-cpu=x86-64-v3` | Equal results are not promised for them yet |

### A computer that joins later

It cannot repeat the old calls, so it builds the present world and then restores the state of the server. For this:

- All computers create all bodies with [`BodyInterface::create_body_with_id`](../api/rustyjolt_physics/struct.BodyInterface.html#method.create_body_with_id) from the start, with IDs that the server chooses. Do not call `create_body` in such a world: which ID it takes depends on the bodies that were destroyed before, and that is not in the state.
- The server keeps the settings from which it created each body and each constraint, and sends them. Do not use [`BodyRef::get_body_creation_settings`](../api/rustyjolt_physics/struct.BodyRef.html#method.get_body_creation_settings) for this: it calculates the mass back from its inverse, and the simulation is then not equal bit for bit. If you change a body or a constraint later, for example the friction or the limits of a hinge, keep that too: it is not in the state.
- The new computer adds the constraints in the present order of the server, which [`PhysicsSystem::get_constraints`](../api/rustyjolt_physics/struct.PhysicsSystem.html#method.get_constraints) gives. The state has the constraints by their place in this list, and [`PhysicsSystem::remove_constraint`](../api/rustyjolt_physics/struct.PhysicsSystem.html#method.remove_constraint) moves the last one to the free place. So the order in which you added them is not sufficient. The order of the bodies is free.
- Give the points of a constraint relative to the bodies (`EConstraintSpace::LocalToBodyCOM`), because the bodies are at another place when the new computer creates it.
- For virtual characters, set the `id` in the settings.

## What in your code breaks it

- **`f32::sin`, `cos`, `tan`, `exp`, `powf` and others of the standard library.** Their last bits differ between platforms. Use the functions of `rustyjolt::math`. `+`, `-`, `*`, `/` and `sqrt` are the same everywhere.
- **`HashMap`.** Its order is different in each run. Use a `Vec` or a `BTreeMap`.
- **The order of callbacks.** It depends on the threads. Collect the events and sort them by the IDs, before you do something that changes the world.
- **Random numbers and clocks.** Save the seed, and count steps, not seconds.

```rust
use rustyjolt::math::{cos, sin};

// The same bits on every computer
let (x, z) = (10.0 * cos(0.5), 10.0 * sin(0.5));
assert!((x * x + z * z - 100.0_f32).abs() < 0.001);
```

## Exceptions

The number of threads does not change the result, with a few exceptions, for example for gears in large groups of bodies. [From Jolt C++ to RustyJolt](migration.md#determinism-and-threads) has the list.

[Hair](hair.md) on a GPU does not give equal bits.

## Find the first difference

1. In both runs, save the state after each step, or a hash of [`StateRecorder::get_data`](../api/rustyjolt_physics/struct.StateRecorder.html#method.get_data).
2. Find the first step that differs.
3. In that step, compare the positions of the bodies. The first body that differs is near the cause.
4. Look at what your code did just before: input, new bodies, forces.

Most often the cause is a different order of calls, not the engine.

## How it is checked

After each change, tests compare the results with those of the C++ library, on arm64 and x86-64. [Verification](https://github.com/kkuzar/RustyJolt/blob/master/docs/verification.md) has the details, and also says what is not checked.

## More

- API: [`StateRecorder`](../api/rustyjolt_physics/struct.StateRecorder.html), [`PhysicsSettings`](../api/rustyjolt_physics/struct.PhysicsSettings.html), [`CharacterID`](../api/rustyjolt_physics/struct.CharacterID.html).
- Next: [Performance](performance.md)
