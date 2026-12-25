# Bodies

After this page you can create bodies, move them, push them, let them sleep, use them as sensors and remove them.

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
let shape = BoxShape::new(Vec3::replicate(0.5), DEFAULT_CONVEX_RADIUS, None)?;
let position = RVec3::new(0.0, 5.0, 0.0);
let mut settings = BodyCreationSettings::new(shape, position, Quat::identity(), EMotionType::Dynamic, MOVING);
settings.friction = 0.6;
settings.restitution = 0.0;
settings.linear_velocity = Vec3::new(2.0, 0.0, 0.0);
let crate_id = bodies.create_and_add_body(&settings, EActivation::Activate)?;

step(1.0);
let position = bodies.get_position(crate_id);
assert!(position[0] > 1.5 && position[1] < 1.0); // It flew forward and is down

// Two steps to the end: out of the world, then out of the memory
bodies.remove_body(crate_id);
bodies.destroy_body(crate_id);
# Ok(())
# }
```

A body is not an object that you hold. You keep its [`BodyID`](../api/rustyjolt_physics/struct.BodyID.html), and the [`BodyInterface`](../api/rustyjolt_physics/struct.BodyInterface.html) of the world does the work.

## Motion types

| [`EMotionType`](../api/rustyjolt_physics/enum.EMotionType.html) | What moves it | Use it for |
|---|---|---|
| `Static` | Nothing | Ground, walls |
| `Kinematic` | Only the velocity that you give it. No force and no body can stop it | Lifts, doors that your program moves |
| `Dynamic` | Forces, gravity, contacts, constraints | All that falls or can be pushed |

A static body can become dynamic later only if you set `allow_dynamic_or_kinematic` before you create it. Then call [`BodyInterface::set_motion_type`](../api/rustyjolt_physics/struct.BodyInterface.html#method.set_motion_type). Also give it an object layer for moving bodies.

## Settings

These fields of [`BodyCreationSettings`](../api/rustyjolt_physics/struct.BodyCreationSettings.html) are the most useful:

| Field | Default | Meaning |
|---|---|---|
| `friction` | 0.2 | 0 is ice. The engine takes the square root of the product of both bodies |
| `restitution` | 0 | 1 bounces back with all its speed. The engine takes the larger of both bodies |
| `linear_damping`, `angular_damping` | 0.05 | How fast a movement ends without contact, for example by the air |
| `gravity_factor` | 1 | 0 floats, 2 falls twice as fast |
| `motion_quality` | `Discrete` | `LinearCast` for small and fast bodies, see below |
| `allowed_dofs` | `ALL` | Locks axes, for example `PLANE_2D` for a game in a plane |
| `is_sensor` | false | Reports contacts, but nothing collides with it |
| `allow_sleeping` | true | |
| `max_linear_velocity` | 500 m/s | A faster body is slowed down |
| `override_mass_properties` | from the shape | See [Mass](shapes.md#mass) |
| `collision_group` | none | See [Constraints](constraints.md#bodies-that-must-not-collide) |
| `user_data` | 0 | A `u64` for you, for example the number of your game object |

`position` is the origin of the shape, not the center of mass. [`BodyInterface::get_center_of_mass_position`](../api/rustyjolt_physics/struct.BodyInterface.html#method.get_center_of_mass_position) gives the center of mass.

A body with `Discrete` moves in jumps from step to step. A bullet with 300 m/s jumps 5 m, so it can jump over a wall. With `EMotionQuality::LinearCast` the engine looks along the way, and the body stops at the first hit. This costs time, so use it only where you need it.

## Moving a body

| You want | Function | Notes |
|---|---|---|
| A push at once, such as a jump or an explosion | [`BodyInterface::add_impulse`](../api/rustyjolt_physics/struct.BodyInterface.html#method.add_impulse) | kg m/s. Divided by the mass it is the change of the velocity |
| A force over time, such as an engine or wind | [`BodyInterface::add_force`](../api/rustyjolt_physics/struct.BodyInterface.html#method.add_force) | N. It acts in the next update only, so call it before each one |
| A fixed velocity | [`BodyInterface::set_linear_velocity`](../api/rustyjolt_physics/struct.BodyInterface.html#method.set_linear_velocity) | |
| A lift or a door that carries bodies | [`BodyInterface::move_kinematic`](../api/rustyjolt_physics/struct.BodyInterface.html#method.move_kinematic) | Sets the velocity to reach the target after one step |
| A teleport | [`BodyInterface::set_position`](../api/rustyjolt_physics/struct.BodyInterface.html#method.set_position) | It does not see what is between. The body can end in a wall |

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
let shape = SphereShape::new(0.5, None)?;
let position = RVec3::new(0.0, 0.5, 0.0);
let mut settings = BodyCreationSettings::new(shape, position, Quat::identity(), EMotionType::Dynamic, MOVING);
settings.override_mass_properties = EOverrideMassProperties::CalculateInertia;
settings.mass_properties_override.mass = 2.0; // kg
let ball = bodies.create_and_add_body(&settings, EActivation::Activate)?;

// 10 kg m/s / 2 kg = 5 m/s
bodies.add_impulse(ball, Vec3::new(0.0, 10.0, 0.0));
assert_eq!(bodies.get_linear_velocity(ball)[1], 5.0);

// A force that is a bit stronger than the weight of 2 kg x 9.81 m/s²
for _ in 0..60 {
    bodies.add_force(ball, Vec3::new(0.0, 25.0, 0.0), EActivation::Activate);
    system.update(1.0 / 60.0, 1, &jobs);
}
assert!(bodies.get_linear_velocity(ball)[1] > 5.0);
# Ok(())
# }
```

A lift that carries a box. Do not use `set_position` for this: the lift would have no velocity, and the box would not move with it.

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

let shape = BoxShape::new(Vec3::new(2.0, 0.1, 2.0), DEFAULT_CONVEX_RADIUS, None)?;
let start = RVec3::new(0.0, 1.0, 0.0);
let lift = BodyCreationSettings::new(shape, start, Quat::identity(), EMotionType::Kinematic, MOVING);
let lift = bodies.create_and_add_body(&lift, EActivation::Activate)?;

let shape = BoxShape::new(Vec3::replicate(0.5), DEFAULT_CONVEX_RADIUS, None)?;
let position = RVec3::new(0.0, 1.6, 0.0);
let load = BodyCreationSettings::new(shape, position, Quat::identity(), EMotionType::Dynamic, MOVING);
let load = bodies.create_and_add_body(&load, EActivation::Activate)?;

for i in 1..=120 {
    // 1 m/s up
    let target = start + Vec3::new(0.0, i as f32 * STEP, 0.0);
    bodies.move_kinematic(lift, target, Quat::identity(), STEP);
    system.update(STEP, 1, &jobs);
}
bodies.set_linear_velocity(lift, Vec3::zero()); // Without this it goes on
assert!((bodies.get_position(lift)[1] - 3.0).abs() < 0.01);
assert!((bodies.get_position(load)[1] - 3.6).abs() < 0.05);
# Ok(())
# }
```

## Sleeping

A body that is still for 0.5 s goes to sleep, together with all bodies that it touches. A body that sleeps costs almost nothing. It wakes up when an active body touches it.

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
let shape = BoxShape::new(Vec3::replicate(0.5), DEFAULT_CONVEX_RADIUS, None)?;
let position = RVec3::new(0.0, 0.5, 0.0);
let settings = BodyCreationSettings::new(shape, position, Quat::identity(), EMotionType::Dynamic, MOVING);
let id = bodies.create_and_add_body(&settings, EActivation::Activate)?;
step(2.0);
assert!(!bodies.is_active(id));

// These do not wake a body
system.set_gravity(Vec3::new(0.0, 5.0, 0.0));
step(1.0);
assert!(bodies.get_position(id)[1] < 0.6);

bodies.activate_body(id);
step(1.0);
assert!(bodies.get_position(id)[1] > 1.0);
# Ok(())
# }
```

Some changes do not wake a body, although it would move: a new gravity, a removed floor, a changed friction, and a changed constraint. Call [`BodyInterface::activate_body`](../api/rustyjolt_physics/struct.BodyInterface.html#method.activate_body), or [`BodyInterface::activate_bodies_in_aabox`](../api/rustyjolt_physics/struct.BodyInterface.html#method.activate_bodies_in_aabox) for all bodies in a region.

## Sensors

A sensor finds what is in a region, for example at a finish line. Nothing collides with it.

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
let shape = BoxShape::new(Vec3::new(1.0, 1.0, 1.0), DEFAULT_CONVEX_RADIUS, None)?;
let position = RVec3::new(0.0, 3.0, 0.0);
let mut sensor = BodyCreationSettings::new(shape, position, Quat::identity(), EMotionType::Static, NON_MOVING);
sensor.is_sensor = true;
let sensor = bodies.create_and_add_body(&sensor, EActivation::DontActivate)?;

let shape = SphereShape::new(0.2, None)?;
let position = RVec3::new(0.0, 6.0, 0.0);
let ball = BodyCreationSettings::new(shape, position, Quat::identity(), EMotionType::Dynamic, MOVING);
let ball = bodies.create_and_add_body(&ball, EActivation::Activate)?;

let mut num_steps_inside = 0;
for _ in 0..120 {
    system.update(1.0 / 60.0, 1, &jobs);
    num_steps_inside += u32::from(system.were_bodies_in_contact(sensor, ball));
}
assert!(num_steps_inside > 5);
assert!(bodies.get_position(ball)[1] < 0.3); // It fell through
# Ok(())
# }
```

- To get a call when a body enters or leaves, use a contact listener: see [Events](events.md).
- A static sensor finds only active bodies. A body that goes to sleep in it leaves the contact. A kinematic sensor that is active also finds bodies that sleep.
- A sensor finds static bodies only when it is dynamic, or with `collide_kinematic_vs_non_dynamic`.
- `LinearCast` does not find sensors on the way.
- Queries find sensors too. Give sensors their own object layer, so that you can leave them out.

## Many bodies at once

`create_and_add_body` puts each body into the search tree alone. For hundreds of bodies this makes a bad tree. Add them together:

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
let shape = Shape::from(BoxShape::new(Vec3::replicate(0.5), DEFAULT_CONVEX_RADIUS, None)?);
let mut ids = Vec::new();
for i in 0..500 {
    let position = RVec3::zero() + Vec3::new((i % 25) as f32 * 2.0, 0.5, (i / 25) as f32 * 2.0);
    // All bodies share one shape: a clone is cheap
    let settings =
        BodyCreationSettings::new(shape.clone(), position, Quat::identity(), EMotionType::Dynamic, MOVING);
    ids.push(bodies.create_body(&settings)?);
}
let state = bodies.add_bodies_prepare(&mut ids)?; // Also possible in a background thread
bodies.add_bodies_finalize(&mut ids, state, EActivation::DontActivate)?;
assert_eq!(system.get_num_bodies(), 501); // With the floor

bodies.remove_bodies(&mut ids);
bodies.destroy_bodies(&ids);
assert_eq!(system.get_num_bodies(), 1);
# Ok(())
# }
```

These functions sort the list of IDs.

## IDs

- An ID has the index of the body and a number that changes when the index is used again. So an old ID does not find the new body at the same index. After 256 bodies at one index the numbers repeat.
- A function ignores an ID without a body. A getter then returns a default value, such as the position (0, 0, 0). [`BodyInterface::is_added`](../api/rustyjolt_physics/struct.BodyInterface.html#method.is_added) tells you if the body is in the world.
- [`BodyInterface::create_body_with_id`](../api/rustyjolt_physics/struct.BodyInterface.html#method.create_body_with_id) makes a body with an ID of your choice. Do not use both ways in one world.

## Locks

Each function of the `BodyInterface` locks the body for one call. For several calls, or for functions that only [`BodyRef`](../api/rustyjolt_physics/struct.BodyRef.html) has, lock it yourself:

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
let locks = system.get_body_lock_interface();
if let Some(lock) = locks.read(floor) {
    let body = lock.body();
    assert!(body.is_static());
    assert!(body.get_world_space_bounds().max[1].abs() < 0.001);
} // The lock ends here

if let Some(mut lock) = locks.write(floor) {
    lock.body().as_step().set_friction(0.9);
}
assert_eq!(bodies.get_friction(floor), 0.9);
# Ok(())
# }
```

- Hold a lock for a short time. It also locks other bodies.
- While you hold a lock, do not call another function that locks, also not one of the `BodyInterface` or a narrow phase query: it panics.
- For several bodies use [`BodyLockInterface::read_multi`](../api/rustyjolt_physics/struct.BodyLockInterface.html#method.read_multi) or [`BodyLockInterface::write_multi`](../api/rustyjolt_physics/struct.BodyLockInterface.html#method.write_multi).

## More

- API: [`BodyInterface`](../api/rustyjolt_physics/struct.BodyInterface.html), [`BodyCreationSettings`](../api/rustyjolt_physics/struct.BodyCreationSettings.html), [`BodyRef`](../api/rustyjolt_physics/struct.BodyRef.html), [`BodyStep`](../api/rustyjolt_physics/struct.BodyStep.html), [`BodyMut`](../api/rustyjolt_physics/struct.BodyMut.html).
- Next: [Shapes](shapes.md)
