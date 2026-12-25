# Saving

After this page you can go back in time for a rollback or a replay, save a level with its bodies and constraints, and store shapes that take long to make.

There are two kinds of data. Do not mix them up:

| What | Has | Use it for |
|---|---|---|
| State: [`StateRecorder`](../api/rustyjolt_physics/struct.StateRecorder.html) | Only what a step changes: positions, velocities, sleep, contacts, impulses | Rollback, replay, a quick save in the same level |
| Scene: [`PhysicsScene`](../api/rustyjolt_physics/struct.PhysicsScene.html) | What exists: bodies, shapes, constraints | Levels, files, sending a world to another program |

## State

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
let position = RVec3::new(0.0, 5.0, 0.0);
let mut ball = BodyCreationSettings::new(shape, position, Quat::identity(), EMotionType::Dynamic, MOVING);
ball.linear_velocity = Vec3::new(1.0, 0.0, 0.0);
let ball = bodies.create_and_add_body(&ball, EActivation::Activate)?;
step(0.5);

let mut state = StateRecorder::default();
system.save_state(&mut state, EStateRecorderState::ALL, None)?;
step(1.0);
let first = bodies.get_position_and_rotation(ball);

// Back, and the same again
state.rewind();
system.restore_state(&mut state, None)?;
step(1.0);
assert_eq!(bodies.get_position_and_rotation(ball), first); // Equal in every bit
# Ok(())
# }
```

The rules:

- When you restore, the same bodies and constraints must exist, with the same IDs. The state does not have shapes, friction, layers or your own data. If you created or destroyed a body since the save, undo that first.
- `ALL` is what you need for an exact repeat. Without `CONTACTS`, the solver starts cold and the result is different.
- Characters are not in it. Call `save_state` and `restore_state` of each one with the same recorder, always in the same order. Vehicles are constraints, so they are in it.
- Your own state must go back too, for example input and timers.
- With the last argument, a [`StateRecorderFilter`](../api/rustyjolt_physics/trait.StateRecorderFilter.html), you save only some bodies.
- [`StateRecorder::get_data`](../api/rustyjolt_physics/struct.StateRecorder.html#method.get_data) gives the bytes. The restored values are not checked, so do not restore data from strangers.

To find where two runs differ, compare the states of each step with [`StateRecorder::is_equal`](../api/rustyjolt_physics/struct.StateRecorder.html#method.is_equal).

## Scenes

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
use rustyjolt::stream::{Factory, HasRTTI, StreamIn};

// Fill a scene from the world. You can also use `add_body` and `add_constraint` of the scene.
# let shape = SphereShape::new(0.5, None)?;
# let position = RVec3::new(0.0, 2.0, 0.0);
# let ball = BodyCreationSettings::new(shape, position, Quat::identity(), EMotionType::Dynamic, MOVING);
# let ball = bodies.create_and_add_body(&ball, EActivation::Activate)?;
# let hinge = HingeConstraintSettings { point1: position, point2: position, ..Default::default() };
# system.add_constraint(bodies.create_constraint(&hinge, BodyID::INVALID, ball).expect("the ball exists"));
# bodies.set_user_data(ball, 7);
let mut scene = PhysicsScene::default();
scene.from_physics_system(&system)?;
assert_eq!((scene.bodies.len(), scene.constraints.len()), (2, 1)); // The floor, a ball and a hinge

// Write it. The two values: also the shapes, also the group filters.
let mut file = Vec::new();
scene.save_binary_state(&mut file, true, true)?;

// The file does not have the user data of the bodies. Save it yourself, in the order of `scene.bodies`.
let user_data: Vec<u64> = scene.bodies.iter().map(|body| body.user_data).collect();

// Read it. The factory knows the classes that a file can have.
let mut factory = Factory::new();
for class in [HingeConstraintSettings::RTTI, PhysicsMaterialSimple::RTTI, GroupFilterTable::RTTI] {
    factory.register(class);
}
let mut data = file.as_slice();
let mut scene = PhysicsScene::restore_from_binary_state(&mut StreamIn::new(&mut data, &factory))?;
# assert!(scene.bodies.iter().all(|body| body.user_data == 0));
for (body, &user_data) in scene.bodies.iter_mut().zip(&user_data) {
    body.user_data = user_data;
}

// Put it into a world, here a second time into the same one
scene.create_bodies(&system)?;
assert_eq!(system.get_num_bodies(), 4);
let is_ball = |id: &BodyID| bodies.get_user_data(*id) == 7;
assert_eq!(system.get_bodies().iter().filter(|id| is_ball(id)).count(), 2); // The old ball and the new one
# Ok(())
# }
```

- Register each class of constraint, material and group filter that you use, also your own. A class that the factory does not know gives an error.
- Path constraints cannot be taken from a world: `from_physics_system` leaves them out and gives an error at the end. Vehicles and ragdolls are not in a scene. [`RagdollSettings`](../api/rustyjolt_physics/struct.RagdollSettings.html) have their own function to save them.
- A constraint in a scene cannot have a soft body.
- The bodies get new IDs. To find your objects again, use `user_data`. `save_binary_state` leaves it out for rigid bodies and constraints, so save your own data in the order of `scene.bodies`, as above. Soft bodies keep it, and [`write_object`](../api/rustyjolt_stream/fn.write_object.html) saves it for all.
- A file in single precision does not fit a program with `double-precision`.

There is also the format with the names of all fields, as text or binary, which the C++ library uses for its `.bof` and `.tof` files: [`write_object`](../api/rustyjolt_stream/fn.write_object.html) and [`read_object`](../api/rustyjolt_stream/fn.read_object.html). [From Jolt C++ to RustyJolt](migration.md#scenes-and-files) says more.

## Shapes

A large mesh takes time to make, but little time to read. So make it once, in your tools:

```rust
use rustyjolt::math::Vec3;
use rustyjolt::physics::*;
use rustyjolt::stream::{Factory, HasRTTI, StreamIn};

# let points = (0..8).map(|i| Vec3::new((i & 1) as f32, (i >> 1 & 1) as f32, (i >> 2) as f32)).collect();
# let settings = ConvexHullShapeSettings::new(points, DEFAULT_CONVEX_RADIUS, None);
# let shape = Shape::from(ConvexHullShape::from_settings(&settings)?);
let mut file = Vec::new();
shape.save_with_children(&mut file, &mut ShapeToIDMap::default(), &mut MaterialToIDMap::default())?;

let mut factory = Factory::new();
factory.register(PhysicsMaterialSimple::RTTI);
let (mut shapes, mut materials) = (IDToShapeMap::default(), IDToMaterialMap::default());
let mut data = file.as_slice();
let mut stream = StreamIn::new(&mut data, &factory);
let restored = Shape::restore_with_children(&mut stream, &mut shapes, &mut materials)?;
let restored = restored.expect("we saved a shape");
assert_eq!(restored.get_volume(), shape.get_volume());
# Ok::<(), Box<dyn std::error::Error>>(())
```

Keep the four maps when you put several shapes into one file. A shape or a material that several of them use is then in the file only once.

## More

- API: [`StateRecorder`](../api/rustyjolt_physics/struct.StateRecorder.html), [`PhysicsScene`](../api/rustyjolt_physics/struct.PhysicsScene.html), [`Factory`](../api/rustyjolt_stream/struct.Factory.html), [`StreamIn`](../api/rustyjolt_stream/struct.StreamIn.html).
- Next: [Debugging](debugging.md)
