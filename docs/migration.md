# From Jolt C++ to RustyJolt

For people who know Jolt. The details are in the documentation of each type (`cargo doc --open`).

## Names

- Types keep their name: `PhysicsSystem`, `BodyInterface`, `EMotionType`.
- Functions are in snake case, without the `s` prefix: `Vec3::sReplicate` is `Vec3::replicate`, `GetPosition` is `get_position`.
- Members have no `m` prefix: `mFriction` is `friction`.
- Where a name differs more, the documentation gives the C++ name.

## Crates

Add only `rustyjolt`. Its modules: `math` (vectors), `core` (job systems), `physics` (the world), `stream` (saving), `debug` (drawing, with the feature `debug-renderer`), `geometry`, `compute`. There is no `RegisterDefaultAllocator`, `Factory` setup or `RegisterTypes` to start a world.

## Ref, RefConst and lifetimes

- `Ref<T>` and `RefConst<T>` are `Arc<T>`.
- A shape is a `Shape`: a shared value that does not change. A clone is the same shape.
- Bodies are not pointers. You keep a `BodyID`.
- The system owns a constraint. You keep its `ConstraintId`. Read or change it with `with_constraint`.
- A character or ragdoll has `destroy(&system)`. When you only drop it, its bodies stay in the world.

## Errors

C++ `Result` types and failed calls are `Result` or `Option`. The error types implement `std::error::Error`, so `?` works. A getter with a bad ID returns a default value, as in C++.

```rust
# use rustyjolt::physics::*;
# fn f(bodies: BodyInterface, settings: &BodyCreationSettings) {
match SphereShape::new(-1.0, None) {
    Ok(_) => {}
    Err(error) => println!("{error}"), // A `ShapeError`
}
match bodies.create_body(settings) {
    Ok(id) => bodies.add_body(id, EActivation::Activate).unwrap(), // `OutOfNodes`
    Err(error) => println!("{error:?}"), // For example: all body IDs are in use
}
# }
```

`PhysicsSystem::update` returns `EPhysicsUpdateError` flags, as C++. Look at them.

## Locks and body interfaces

`BodyInterface` locks each call. A body lock gives you the body for several calls. There are no `NoLock` interfaces to choose.

```rust
# use rustyjolt::physics::*;
# fn f(system: &PhysicsSystem, id: BodyID) {
let bodies = system.get_body_interface();
bodies.set_friction(id, 0.5);

// C++: `BodyLockRead`
if let Some(lock) = system.get_body_lock_interface().read(id) {
    let position = lock.body().get_position();
#   let _ = position;
}
# }
```

A thread that has a lock must not call a function that locks the same system again. Where C++ deadlocks or asserts, RustyJolt panics, also in release builds. It sees only the locks of one thread.

## JPH_ASSERT

`JPH_ASSERT` is `debug_assert!`. It runs in debug builds only. A few calls panic in all builds; their documentation has a `# Panics` part.

## Callbacks

Listeners and filters are traits: `ContactListener`, `BodyActivationListener`, `ObjectLayerPairFilter` and more. Several threads can call them. Listeners and the filters of the system take `&self` and are `Send + Sync`. Protect your own data. Give a listener as `Arc`.

Contact listeners get a `StepContext`. Use it to read bodies and to query. In a callback of a step, a locking function of the system panics.

A panic in a callback comes back from `update`. The next update works, but the contacts are forgotten.

## Step listeners

`context.body_interface()` takes no lock. It has only the functions that C++ allows in a listener.

```rust
# use rustyjolt::math::Vec3;
# use rustyjolt::physics::*;
struct Wind(BodyID);

impl PhysicsStepListener for Wind {
    fn on_step(&self, context: &StepListenerContext) {
        context.body_interface().add_force(self.0, Vec3::new(10.0, 0.0, 0.0), EActivation::Activate);
    }
}
# fn f(system: &PhysicsSystem, id: BodyID) {
system.add_step_listener(std::sync::Arc::new(Wind(id)));
# }
```

## Job system

`JobSystemThreadPool` or `JobSystemSingleThreaded`. To use your own threads, implement `JobSystem`: `max_concurrency` and `queue_jobs`. There is no `TempAllocator` argument.

## Saving state

`StateRecorder` is in memory. It has what the simulation changes, not the settings of bodies.

```rust
# use rustyjolt::physics::*;
# fn f(system: &PhysicsSystem) -> std::io::Result<()> {
let mut state = StateRecorder::default();
system.save_state(&mut state, EStateRecorderState::ALL, None)?;
// ... simulate ...
system.restore_state(&mut state, None)?;
# Ok(())
# }
```

Characters have their own `save_state`.

## Scenes and files

The module `stream` has the streams, `SaveBinaryState` / `RestoreBinaryState` (trait `BinaryState`), ObjectStream (`write_object`, `read_object`) and RTTI for serializable classes (the `rtti!` macro). `StreamOut` is `std::io::Write`. A read returns `io::Error` at the first error.

## Determinism and threads

- Results are bit-equal to Jolt built with `CROSS_PLATFORM_DETERMINISTIC`, in single and double precision. A normal C++ build gives other bits.
- RustyJolt follows the x86 (SSE4.1) code of Jolt on every CPU.
- The number of threads does not change the state. As in C++, there are exceptions:
  - The order of callbacks is not fixed.
  - Two step listeners that change one body: the order is not fixed.
  - A gear or rack and pinion in a large island whose hinges or slider touch other dynamic bodies.
  - When a cache is full, which contacts are lost is not fixed.

## What is different on purpose

- Where C++ crashes, loops without end or reads outside an array, RustyJolt returns an error or does nothing. The documentation of the function says it.
- Shape settings also refuse NaN and some values that C++ does not test.
- Where C++ reads memory that was never written, RustyJolt uses 0.
- All jobs that find collisions wait for the islands of the constraints. In C++ only the first job waits. So with vehicles the result does not depend on the threads there: it is that of C++ with one thread.
- Where C++ has a bug with a fixed result, RustyJolt usually has the same result.

## What does not exist

- The web page of the profiler. With the feature `profile`, `core::profiler` gives the samples of a frame as data, or as JSON for https://ui.perfetto.dev. It measures only after `start`. `core::profile!` is `JPH_PROFILE`, `next_frame` is `JPH_PROFILE_NEXTFRAME`. A thread needs no `JPH_PROFILE_THREAD_START`. Not every place that C++ measures is measured, for example no shapes, locks and hair. `wasm32-unknown-unknown` has no clock, so there it measures nothing.
- The helpers behind RTTI and ObjectStream (`sCreateRTTI`, `OSReadData`, the text and binary stream classes): `rtti!`, `write_object` and `read_object` do their work. An `RTTI` has a name, attributes and a way to make an object. It does not know its base classes, so there is no `IsKindOf` (try `dynamic_cast`), and the `Factory` cannot list its classes.
- `Trace`, `AssertFailed` and the classes that change the floating point mode of the CPU (`FPControlWord`, `FPExceptionsEnable`).
- The compute backends for Vulkan, DirectX 12 and Metal (`ComputeSystemVK`, `ComputeSystemDX12`, `ComputeSystemMTL`): the crate `rustyjolt-compute-wgpu` does their work.
- The statistics of `JPH_TRACK_SIMULATION_STATS`, `JPH_TRACK_NARROWPHASE_STATS` and `JPH_TRACK_BROADPHASE_STATS`.
- Custom allocators and `TempAllocator`. Rust programs choose a global allocator.
- `Array`, `String` helpers and similar: use the standard library.
- A global debug renderer: give your `DebugRenderer` to the system.
