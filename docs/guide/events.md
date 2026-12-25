# Events

After this page you can run your own code when bodies touch, wake up or fall asleep, and before each step.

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
use std::sync::Mutex;

#[derive(Default)]
struct Impacts(Mutex<Vec<(BodyID, BodyID, f32)>>);

impl ContactListener for Impacts {
    fn on_contact_added(
        &self,
        _context: StepContext,
        body1: BodyRef,
        body2: BodyRef,
        manifold: &ContactManifold,
        _settings: &mut ContactSettings,
    ) {
        // The speed with which the bodies hit each other
        let relative = body1.get_linear_velocity() - body2.get_linear_velocity();
        let speed = relative.dot(manifold.world_space_normal);
        self.0.lock().unwrap().push((body1.get_id(), body2.get_id(), speed));
    }
}

let impacts = Arc::new(Impacts::default());
system.set_contact_listener(Some(impacts.clone()));

let shape = SphereShape::new(0.5, None)?;
let position = RVec3::new(0.0, 5.5, 0.0);
let ball = BodyCreationSettings::new(shape, position, Quat::identity(), EMotionType::Dynamic, MOVING);
let ball = bodies.create_and_add_body(&ball, EActivation::Activate)?;
step(2.0);

// After the update there are no more limits: play sounds, remove bodies, ...
let list = std::mem::take(&mut *impacts.0.lock().unwrap());
let (body1, body2, speed) = list[0];
assert!(body1 == ball || body2 == ball);
assert!(speed.abs() > 9.0 && speed.abs() < 10.0); // m/s, after 5 m
# Ok(())
# }
```

This is the best pattern: in the callback only write down what happened, and work on the list after `update`.

## Contacts

A world has one [`ContactListener`](../api/rustyjolt_physics/trait.ContactListener.html). All its functions have a default, so write only those that you need:

| Function | When | What you can do |
|---|---|---|
| [`ContactListener::on_contact_validate`](../api/rustyjolt_physics/trait.ContactListener.html#method.on_contact_validate) | Before a contact is made | Refuse it |
| [`ContactListener::on_contact_added`](../api/rustyjolt_physics/trait.ContactListener.html#method.on_contact_added) | A contact is new | Change its [`ContactSettings`](../api/rustyjolt_physics/struct.ContactSettings.html) |
| [`ContactListener::on_contact_persisted`](../api/rustyjolt_physics/trait.ContactListener.html#method.on_contact_persisted) | It was also there in the last step | The same |
| [`ContactListener::on_contact_solved`](../api/rustyjolt_physics/trait.ContactListener.html#method.on_contact_solved) | After the solver, if you set `report_contact_solved` in this step | Read the impulses |
| [`ContactListener::on_contact_removed`](../api/rustyjolt_physics/trait.ContactListener.html#method.on_contact_removed) | It is gone, or the bodies went to sleep | Use the two IDs. A body can be destroyed already |

- A contact is between two parts of bodies. A body with several parts, or a mesh, can give several contacts for one pair of bodies.
- A contact starts a little before the bodies touch, because of `speculative_contact_distance`. For a sound, look at the speed.
- With `LinearCast` a contact can be added that then does not happen.
- A body that sleeps has no contacts. So "removed" does not always mean "moved away". When it wakes up, the contact is added again.

### Changing a contact

Set the values in both `on_contact_added` and `on_contact_persisted`: they hold only for one step. This is a conveyor belt:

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
struct Belt(BodyID);

impl Belt {
    fn apply(&self, body1: BodyRef, body2: BodyRef, settings: &mut ContactSettings) {
        // The velocity of the surface of body 2 minus that of body 1
        let velocity = Vec3::new(2.0, 0.0, 0.0);
        if body1.get_id() == self.0 {
            settings.relative_linear_surface_velocity = -velocity;
        } else if body2.get_id() == self.0 {
            settings.relative_linear_surface_velocity = velocity;
        }
    }
}

impl ContactListener for Belt {
    fn on_contact_added(
        &self,
        _: StepContext,
        body1: BodyRef,
        body2: BodyRef,
        _: &ContactManifold,
        settings: &mut ContactSettings,
    ) {
        self.apply(body1, body2, settings);
    }

    fn on_contact_persisted(
        &self,
        _: StepContext,
        body1: BodyRef,
        body2: BodyRef,
        _: &ContactManifold,
        settings: &mut ContactSettings,
    ) {
        self.apply(body1, body2, settings);
    }
}

system.set_contact_listener(Some(Arc::new(Belt(floor))));
let shape = BoxShape::new(Vec3::replicate(0.5), DEFAULT_CONVEX_RADIUS, None)?;
let position = RVec3::new(0.0, 0.5, 0.0);
let load = BodyCreationSettings::new(shape, position, Quat::identity(), EMotionType::Dynamic, MOVING);
let load = bodies.create_and_add_body(&load, EActivation::Activate)?;
step(3.0);
assert!((bodies.get_linear_velocity(load)[0] - 2.0).abs() < 0.1);
# Ok(())
# }
```

| Field of [`ContactSettings`](../api/rustyjolt_physics/struct.ContactSettings.html) | Use |
|---|---|
| `combined_friction`, `combined_restitution` | Ice, rubber, a friction for each material |
| `is_sensor` | This contact does not push the bodies |
| `inv_mass_scale1`, `inv_mass_scale2`, `inv_inertia_scale1`, `inv_inertia_scale2` | A body that others cannot push. Use the same values for a pair in all steps |
| `relative_linear_surface_velocity`, `relative_angular_surface_velocity` | Conveyor belts |
| `report_contact_solved` | Asks for `on_contact_solved` |

If one rule for all bodies is enough, use [`PhysicsSystem::set_combine_friction`](../api/rustyjolt_physics/struct.PhysicsSystem.html#method.set_combine_friction) and [`PhysicsSystem::set_combine_restitution`](../api/rustyjolt_physics/struct.PhysicsSystem.html#method.set_combine_restitution).

### One-way platforms

Refuse the contact in `on_contact_validate`:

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
struct OneWay(BodyID);

impl ContactListener for OneWay {
    fn on_contact_validate(
        &self,
        _: StepContext,
        body1: BodyRef,
        body2: BodyRef,
        _: RVec3,
        _: &CollideShapeResult,
    ) -> ValidateResult {
        let other = if body1.get_id() == self.0 {
            body2
        } else if body2.get_id() == self.0 {
            body1
        } else {
            return ValidateResult::AcceptAllContactsForThisBodyPair;
        };
        if other.get_linear_velocity()[1] > 0.0 {
            ValidateResult::RejectAllContactsForThisBodyPair // It goes up: let it through
        } else {
            ValidateResult::AcceptAllContactsForThisBodyPair
        }
    }
}

let shape = BoxShape::new(Vec3::new(2.0, 0.1, 2.0), DEFAULT_CONVEX_RADIUS, None)?;
let position = RVec3::new(0.0, 2.0, 0.0);
let platform = BodyCreationSettings::new(shape, position, Quat::identity(), EMotionType::Static, NON_MOVING);
let platform = bodies.create_and_add_body(&platform, EActivation::DontActivate)?;
system.set_contact_listener(Some(Arc::new(OneWay(platform))));

let shape = SphereShape::new(0.3, None)?;
let position = RVec3::new(0.0, 0.5, 0.0);
let mut ball = BodyCreationSettings::new(shape, position, Quat::identity(), EMotionType::Dynamic, MOVING);
ball.linear_velocity = Vec3::new(0.0, 9.0, 0.0);
let ball = bodies.create_and_add_body(&ball, EActivation::Activate)?;
step(4.0);
assert!((bodies.get_position(ball)[1] - 2.4).abs() < 0.05); // It lies on the platform
# Ok(())
# }
```

## Waking up and sleeping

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
use std::sync::atomic::{AtomicU32, Ordering};

#[derive(Default)]
struct Sleepers(AtomicU32);

impl BodyActivationListener for Sleepers {
    fn on_body_activated(&self, _id: BodyID, _user_data: u64) {}
    fn on_body_deactivated(&self, _id: BodyID, _user_data: u64) {
        self.0.fetch_add(1, Ordering::Relaxed);
    }
}

let sleepers = Arc::new(Sleepers::default());
system.set_body_activation_listener(Some(sleepers.clone()));
# let shape = SphereShape::new(0.5, None)?;
# let position = RVec3::new(0.0, 0.5, 0.0);
# let ball = BodyCreationSettings::new(shape, position, Quat::identity(), EMotionType::Dynamic, MOVING);
# bodies.create_and_add_body(&ball, EActivation::Activate)?;
step(3.0);
assert_eq!(sleepers.0.load(Ordering::Relaxed), 1);
# Ok(())
# }
```

Use it, for example, to update only the graphics of bodies that move. The `user_data` is the number from the settings of the body.

## Before each step

A [`PhysicsStepListener`](../api/rustyjolt_physics/trait.PhysicsStepListener.html) runs at the start of each collision step. If `update` makes 2 collision steps, it runs twice. Vehicles use it. For most forces a call before `update` is enough.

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
/// Pulls a body to a point.
struct Magnet(BodyID);

impl PhysicsStepListener for Magnet {
    fn on_step(&self, context: &StepListenerContext) {
        let bodies = context.body_interface();
        let to_magnet = Vec3::from(RVec3::new(0.0, 3.0, 0.0) - bodies.get_position(self.0));
        let velocity = bodies.get_linear_velocity(self.0);
        // A spring with damping, and the weight
        let acceleration = 40.0 * to_magnet - 10.0 * velocity - context.gravity;
        bodies.set_linear_velocity(self.0, velocity + acceleration * context.delta_time);
    }
}

# let shape = SphereShape::new(0.5, None)?;
# let position = RVec3::new(1.0, 0.5, 0.0);
# let ball = BodyCreationSettings::new(shape, position, Quat::identity(), EMotionType::Dynamic, MOVING);
# let ball = bodies.create_and_add_body(&ball, EActivation::Activate)?;
system.add_step_listener(Arc::new(Magnet(ball)));
step(3.0);
assert!((bodies.get_position(ball)[1] - 3.0).abs() < 0.05);
# Ok(())
# }
```

## What is allowed

Callbacks run in the middle of a step, in several threads at the same time. A `BodyActivationListener` is also called outside of a step, for example by `add_body`, `activate_body` and `remove_body`, in the thread that calls them. The list of active bodies is locked then, so the rules below are the same there. It gets no context: only write down the ID.

- Only read the bodies, except where a function gives you something to change.
- Use the [`StepContext`](../api/rustyjolt_physics/struct.StepContext.html) that you get: `body(id)`, `narrow_phase_query()`, `broad_phase_query()` and `were_bodies_in_contact(id1, id2)`. A step listener also gets `body_interface()` and `with_constraint_as`.
- Do not call the `PhysicsSystem` or the `BodyInterface` that you hold outside. If the function needs a lock, it panics, and the panic comes out of `update`.
- Do not create, add, remove or destroy bodies. Write the ID down and do it after the update.
- The order of the calls is not fixed. If the order changes your result, sort the list by the IDs first: see [Determinism](determinism.md).
- Keep callbacks short. They are a part of the time of the step.
- In `on_contact_removed`, do not read the position of a moving body: another thread can be writing it.

For soft bodies there is another listener: see [Soft bodies](soft-bodies.md). For virtual characters too: see [Characters](characters.md).

## More

- API: [`ContactListener`](../api/rustyjolt_physics/trait.ContactListener.html), [`ContactSettings`](../api/rustyjolt_physics/struct.ContactSettings.html), [`ContactManifold`](../api/rustyjolt_physics/struct.ContactManifold.html), [`BodyActivationListener`](../api/rustyjolt_physics/trait.BodyActivationListener.html), [`PhysicsStepListener`](../api/rustyjolt_physics/trait.PhysicsStepListener.html), [`StepListenerContext`](../api/rustyjolt_physics/struct.StepListenerContext.html).
- Next: [Characters](characters.md)
