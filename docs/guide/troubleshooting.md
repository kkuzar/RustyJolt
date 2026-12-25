# Troubleshooting

After this page you can find the cause of the usual problems. Look for the symptom, then read the fix.

Always do these three things first:

1. Run a debug build: many mistakes stop there with a message.
2. Look at the result of `update`.
3. [Draw the world](debugging.md#drawing). The picture often shows the mistake: a shape at the wrong place, a body that sleeps, a mesh that is inside out.

This small check finds the most frequent mistakes for one body:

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
let why_not_moving = |id: BodyID| -> &'static str {
    let Some(lock) = system.get_body_lock_interface().read(id) else {
        return "it does not exist";
    };
    let body = lock.body();
    if !body.is_in_broad_phase() {
        "it was created, but not added"
    } else if !body.is_dynamic() {
        "it is static or kinematic"
    } else if !body.is_active() {
        "it sleeps"
    } else {
        "it can move: look at gravity, mass, damping and allowed_dofs"
    }
};
assert_eq!(why_not_moving(floor), "it is static or kinematic");
assert_eq!(why_not_moving(BodyID::INVALID), "it does not exist");

let shape = SphereShape::new(0.5, None)?;
let position = RVec3::new(0.0, 2.0, 0.0);
let ball = BodyCreationSettings::new(shape, position, Quat::identity(), EMotionType::Dynamic, MOVING);
let ball = bodies.create_body(&ball)?;
assert_eq!(why_not_moving(ball), "it was created, but not added");
bodies.add_body(ball, EActivation::DontActivate)?;
assert_eq!(why_not_moving(ball), "it sleeps");
# Ok(())
# }
```

## Bodies do not move

| Symptom | Cause | Fix |
|---|---|---|
| A new body hangs in the air | It was added with `DontActivate` | Use `EActivation::Activate`, or [`BodyInterface::activate_body`](../api/rustyjolt_physics/struct.BodyInterface.html#method.activate_body) |
| | `create_body` without `add_body` | [`BodyInterface::create_and_add_body`](../api/rustyjolt_physics/struct.BodyInterface.html#method.create_and_add_body) |
| It hangs in the air after you removed the floor | It sleeps, and a removed body wakes nobody | [`BodyInterface::activate_bodies_in_aabox`](../api/rustyjolt_physics/struct.BodyInterface.html#method.activate_bodies_in_aabox) before you remove the floor |
| A motor or a car does not react | The bodies sleep | [`BodyInterface::activate_constraint`](../api/rustyjolt_physics/struct.BodyInterface.html#method.activate_constraint) or `activate_body` |
| `add_force` does almost nothing | It acts for one step only, and it is in newtons. A box of 1 m weighs 1000 kg | Call it before each step, and look at the [mass](shapes.md#mass) |
| `set_position` for each frame makes a body shake or push wrongly | The body has no velocity | [`BodyInterface::move_kinematic`](../api/rustyjolt_physics/struct.BodyInterface.html#method.move_kinematic) |

## Bodies fall through

| Symptom | Cause | Fix |
|---|---|---|
| Through everything | The layers do not collide | Look at the pair filter **and** the broad phase filter. [Layers](world.md#layers) |
| Through a mesh, from above | The triangles are the wrong way around | Counter clockwise when you look at the front |
| A mesh through a mesh | They never collide | Use hulls for the moving body. [Which shape](shapes.md#which-shape) |
| Only fast and small bodies | They jump over the wall in one step | `EMotionQuality::LinearCast`, thicker walls |
| Only when there are many bodies | A limit of the world is full | Look at the result of `update`. [Errors](world.md#errors-of-a-step) |
| Two bodies ignore each other | One collision group with a filter, or `is_sensor` | [Groups](constraints.md#bodies-that-must-not-collide) |

## The movement looks wrong

| Symptom | Cause | Fix |
|---|---|---|
| All falls slowly, like in water or on the moon | The world is too large: 1 unit is not 1 m | Use meters. A crate of 100 units is a house |
| It is slow, but correct | A debug build, or one step for each slow frame | [Build](performance.md#build), [fixed time step](getting-started.md#the-loop-with-a-fixed-time-step) |
| It jerks although the steps are fast | The frames and the steps do not fit | Draw between two steps |
| A high stack shakes or sinks | Too few iterations, or heavy on light | `num_velocity_steps`, similar masses |
| A body stumbles on a flat mesh | It hits the edges between triangles | `enhanced_internal_edge_removal`, or a capsule or sphere |
| Joints stretch | Too much mass at the end, too few iterations | [Soft joints](constraints.md#if-a-joint-is-soft-or-shakes) |
| Joined bodies explode | They overlap and collide with each other | A collision group |
| A long body spins in a strange way | A very small inertia around one axis | `inertia_multiplier` in the settings of the body |
| A box does not bounce | `restitution` is 0, or it is slower than 1 m/s | Set it on one of the bodies |

## Panics and errors

| Symptom | Cause | Fix |
|---|---|---|
| A panic with the name of a function, from a callback | The function needs a lock, and the step has it | [What is allowed](events.md#what-is-allowed) |
| The same outside of a callback | You are in the closure of `with_constraint` | Do it after the closure |
| A panic "this thread takes the lock ... while it has ..." | You hold a body lock and call a function that also locks. The message names the two locks, not the function | End the first lock before the call. `RUST_BACKTRACE=1` shows the place. [Locks](bodies.md#locks) |
| `create_body` gives `Full` | `max_bodies` is too low, or old bodies were only removed and not destroyed | [`BodyInterface::destroy_body`](../api/rustyjolt_physics/struct.BodyInterface.html#method.destroy_body) |
| `create_body` gives a mass error | A dynamic or kinematic body with a mesh, a plane or a height field | [Mass](shapes.md#mass) |
| `BoxShape::new` gives an error | A half edge is smaller than the convex radius | A smaller radius |
| A getter gives (0, 0, 0) | There is no body with this ID | [`BodyInterface::is_added`](../api/rustyjolt_physics/struct.BodyInterface.html#method.is_added) |
| A panic with a NaN or "is_finite" in a debug build | A number of yours is not finite, often a normalized zero vector | Check it before you give it to the engine |

## Queries

| Symptom | Cause | Fix |
|---|---|---|
| A ray hits the player that shoots | The ray starts in its body | [`IgnoreSingleBodyFilter`](../api/rustyjolt_physics/struct.IgnoreSingleBodyFilter.html) |
| A ray stops at nothing | It hits a sensor | Filter the layer of the sensors |
| A ray is too short | `direction` is not the direction only: it has the length of the ray | Multiply it by the distance |
| Nothing sees the virtual character | It is not a body | [Who sees the character](characters.md#who-sees-the-character) |
| `collide_shape` is wrong for a compound or a hull | It takes the center of mass, not the position | [Overlap](queries.md#overlap) |

## Two runs are different

See [Determinism](determinism.md#what-in-your-code-breaks-it).

## Something else

Look into the [issues](https://github.com/kkuzar/RustyJolt/issues). For a new issue, a small program that shows the problem helps most, or a [recording](debugging.md#recording).

## More

- API: [`BodyInterface`](../api/rustyjolt_physics/struct.BodyInterface.html), [`CreateBodyError`](../api/rustyjolt_physics/enum.CreateBodyError.html), [`EPhysicsUpdateError`](../api/rustyjolt_physics/struct.EPhysicsUpdateError.html).
- Back to the [Introduction](introduction.md)
