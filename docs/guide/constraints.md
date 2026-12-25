# Constraints

After this page you can join bodies with hinges, sliders, springs and other joints, limit how they move, and drive them with motors.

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
use rustyjolt::math::JPH_PI;

let shape = BoxShape::new(Vec3::new(0.5, 1.0, 0.05), DEFAULT_CONVEX_RADIUS, None)?;
let position = RVec3::new(0.5, 1.1, 0.0);
let door = BodyCreationSettings::new(shape, position, Quat::identity(), EMotionType::Dynamic, MOVING);
let door = bodies.create_and_add_body(&door, EActivation::Activate)?;

// The hinge is at the left edge. The positions and axes are in the world.
let edge = RVec3::new(0.0, 1.1, 0.0);
let hinge = HingeConstraintSettings {
    point1: edge,
    point2: edge,
    hinge_axis1: Vec3::axis_y(),
    hinge_axis2: Vec3::axis_y(),
    normal_axis1: Vec3::axis_x(),
    normal_axis2: Vec3::axis_x(),
    limits_min: 0.0,
    limits_max: 0.5 * JPH_PI,
    ..Default::default()
};
// `INVALID` as a body means the world
let hinge = bodies.create_constraint(&hinge, BodyID::INVALID, door).expect("the door exists");
let hinge = system.add_constraint(hinge);

// Push the door open
bodies.set_angular_velocity(door, Vec3::new(0.0, 3.0, 0.0));
step(2.0);
let angle = system.with_constraint_and_bodies(hinge, |hinge: &mut HingeConstraint, world, door| {
    hinge.get_current_angle(world, door)
});
assert!(angle.unwrap() > 1.4 && angle.unwrap() < 1.65); // It stopped at 90 degrees
# Ok(())
# }
```

The steps are always the same:

1. Put both bodies in the world in the position in which the joint is at rest.
2. Fill the settings.
3. [`BodyInterface::create_constraint`](../api/rustyjolt_physics/struct.BodyInterface.html#method.create_constraint) makes the constraint. It gives `None` if a body does not exist, or if both bodies are the same.
4. [`PhysicsSystem::add_constraint`](../api/rustyjolt_physics/struct.PhysicsSystem.html#method.add_constraint) adds it to the world and gives you a [`ConstraintId`](../api/rustyjolt_physics/struct.ConstraintId.html).

Remove a constraint with [`PhysicsSystem::remove_constraint`](../api/rustyjolt_physics/struct.PhysicsSystem.html#method.remove_constraint) before you destroy one of its bodies.

## Which constraint

| Settings | What stays possible | Use it for |
|---|---|---|
| [`FixedConstraintSettings`](../api/rustyjolt_physics/struct.FixedConstraintSettings.html) | Nothing | Bodies that are glued together, until your program breaks them |
| [`PointConstraintSettings`](../api/rustyjolt_physics/struct.PointConstraintSettings.html) | All rotations around one point | Chains |
| [`HingeConstraintSettings`](../api/rustyjolt_physics/struct.HingeConstraintSettings.html) | Rotation around one axis | Doors, wheels, levers |
| [`SliderConstraintSettings`](../api/rustyjolt_physics/struct.SliderConstraintSettings.html) | Movement along one axis | Drawers, pistons, lifts |
| [`DistanceConstraintSettings`](../api/rustyjolt_physics/struct.DistanceConstraintSettings.html) | All, but two points stay in a range of distances | Ropes, springs |
| [`ConeConstraintSettings`](../api/rustyjolt_physics/struct.ConeConstraintSettings.html) | Rotation in a cone, and any twist | Simple shoulders, lamps |
| [`SwingTwistConstraintSettings`](../api/rustyjolt_physics/struct.SwingTwistConstraintSettings.html) | Rotation in a cone, with a limited twist | Shoulders, hips, necks of a ragdoll |
| [`SixDOFConstraintSettings`](../api/rustyjolt_physics/struct.SixDOFConstraintSettings.html) | You choose for each of the 6 axes | All others |
| [`PathConstraintSettings`](../api/rustyjolt_physics/struct.PathConstraintSettings.html) | Movement along a curve | Rails, roller coasters |
| [`PulleyConstraintSettings`](../api/rustyjolt_physics/struct.PulleyConstraintSettings.html) | Two bodies on one rope over two fixed points | Lifts with a counterweight |
| [`GearConstraintSettings`](../api/rustyjolt_physics/struct.GearConstraintSettings.html) | Couples the rotation of two hinges | Gears |
| [`RackAndPinionConstraintSettings`](../api/rustyjolt_physics/struct.RackAndPinionConstraintSettings.html) | Couples a hinge and a slider | Steering, gates |

- The points and axes are in world space. For positions relative to the center of mass of each body, set `space` to `EConstraintSpace::LocalToBodyCOM`.
- Fixed and slider constraints have `auto_detect_point`: then the engine takes a point between the bodies.
- For a distance or a length, a negative value means "as it is now".
- Gears and racks also need the hinges and the slider: a gear only couples them. Give it their references with [`GearConstraint::set_constraints`](../api/rustyjolt_physics/struct.GearConstraint.html#method.set_constraints), or the teeth slip after some time.

## Limits and springs

Hinge, slider, distance and six-axis constraints have limits. The two angles of a hinge must be from -π to 0 and from 0 to π: 0 is the position in which you made the constraint.

A limit is hard, or it has a [`SpringSettings`](../api/rustyjolt_physics/struct.SpringSettings.html). In a six-axis constraint only the limits of the translation can have one: those of the rotation are always hard.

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
let shape = SphereShape::new(0.25, None)?;
let position = RVec3::new(0.0, 5.0, 0.0);
let mut ball = BodyCreationSettings::new(shape, position, Quat::identity(), EMotionType::Dynamic, MOVING);
ball.linear_damping = 0.5;
ball.allow_sleeping = false;
let ball = bodies.create_and_add_body(&ball, EActivation::Activate)?;

// The ball hangs on a spring of 3 m
let spring = DistanceConstraintSettings {
    point1: RVec3::new(0.0, 8.0, 0.0),
    point2: position,
    min_distance: 3.0,
    max_distance: 3.0,
    limits_spring_settings: SpringSettings::new(ESpringMode::FrequencyAndDamping, 1.0, 0.2),
    ..Default::default()
};
let spring = bodies.create_constraint(&spring, BodyID::INVALID, ball).expect("the ball exists");
system.add_constraint(spring);

step(10.0);
// It hangs lower than 5 m: gravity / (2 pi frequency)² = 0.25 m
let height = bodies.get_position(ball)[1];
assert!((height - 4.75).abs() < 0.03);
# Ok(())
# }
```

| Mode | First number | Second number |
|---|---|---|
| `FrequencyAndDamping` | Swings per second; 0 is a hard limit | 0 swings on, 1 stops without a swing |
| `StiffnessAndDamping` | k in N/m | c in N s/m |
| `MassNormalizedStiffnessAndDamping` | k for a mass of 1 kg | c for a mass of 1 kg |

The frequency is the easiest: it does not depend on the mass. It must be lower than half of the number of steps in a second.

## Motors

A motor drives a hinge, a slider, a path, or an axis of a swing-twist or six-axis constraint:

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
let shape = BoxShape::new(Vec3::new(1.0, 0.2, 1.0), DEFAULT_CONVEX_RADIUS, None)?;
let start = RVec3::new(0.0, 1.0, 0.0);
let lift = BodyCreationSettings::new(shape, start, Quat::identity(), EMotionType::Dynamic, MOVING);
let lift = bodies.create_and_add_body(&lift, EActivation::Activate)?;

let slider = SliderConstraintSettings {
    auto_detect_point: true,
    slider_axis1: Vec3::axis_y(),
    slider_axis2: Vec3::axis_y(),
    normal_axis1: Vec3::axis_x(),
    normal_axis2: Vec3::axis_x(),
    limits_min: 0.0,
    limits_max: 5.0,
    motor_settings: MotorSettings::new(ESpringMode::FrequencyAndDamping, 2.0, 1.0),
    ..Default::default()
};
let slider = bodies.create_constraint(&slider, BodyID::INVALID, lift).expect("the lift exists");
let slider = system.add_constraint(slider);

system.with_constraint_as(slider, |slider: &mut SliderConstraint| {
    slider.set_motor_state(EMotorState::Position);
    slider.set_target_position(3.0);
});
bodies.activate_constraint(BodyID::INVALID, lift); // If it sleeps, it does not see the new target
step(4.0);
assert!((bodies.get_position(lift)[1] - 4.0).abs() < 0.1);
# Ok(())
# }
```

| [`EMotorState`](../api/rustyjolt_physics/enum.EMotorState.html) | The motor |
|---|---|
| `Off` | Does nothing. Then `max_friction_torque` or `max_friction_force` brakes the joint |
| `Velocity` | Reaches a velocity |
| `Position` | Reaches an angle or a position, as a spring |
| `PositionAndVelocity` | Does both |

[`MotorSettings`](../api/rustyjolt_physics/struct.MotorSettings.html) have the spring for `Position` and the limits for force and torque. Without limits a motor is as strong as it needs to be. For a motor that can stop, use [`MotorSettings::set_torque_limit`](../api/rustyjolt_physics/struct.MotorSettings.html#method.set_torque_limit) for a rotation and [`MotorSettings::set_force_limit`](../api/rustyjolt_physics/struct.MotorSettings.html#method.set_force_limit) for a movement.

## Changing a constraint

- [`PhysicsSystem::with_constraint_as`](../api/rustyjolt_physics/struct.PhysicsSystem.html#method.with_constraint_as) gives you the constraint as its class. In the closure, functions that lock panic.
- [`PhysicsSystem::with_constraint_and_bodies`](../api/rustyjolt_physics/struct.PhysicsSystem.html#method.with_constraint_and_bodies) also gives the bodies, for functions such as `get_current_angle`.
- A change does not wake the bodies. Call [`BodyInterface::activate_constraint`](../api/rustyjolt_physics/struct.BodyInterface.html#method.activate_constraint) after the closure.
- To switch a constraint off for some time, set `enabled` in [`ConstraintBase`](../api/rustyjolt_physics/struct.ConstraintBase.html).

A constraint that breaks: after each update, read the impulse, for example with [`PointConstraint::get_total_lambda_position`](../api/rustyjolt_physics/struct.PointConstraint.html#method.get_total_lambda_position). Divided by the time step it is the force. If it is too high, remove the constraint.

## Bodies that must not collide

Joined bodies often overlap, and then the contact works against the joint. Two bodies in one collision group ask their filter:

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
// Three links of one chain: each link ignores the next one
let mut table = GroupFilterTable::new(3);
table.disable_collision(0, 1);
table.disable_collision(1, 2);
let filter: Arc<dyn GroupFilter> = Arc::new(table);

let shape = Shape::from(CapsuleShape::new(0.4, 0.1, None)?);
let mut previous = BodyID::INVALID; // The first link hangs on the world
let mut links = Vec::new();
for i in 0..3 {
    let y = 4.0 - i as f32;
    let position = RVec3::zero() + Vec3::new(0.0, y, 0.0);
    let mut link =
        BodyCreationSettings::new(shape.clone(), position, Quat::identity(), EMotionType::Dynamic, MOVING);
    link.collision_group = CollisionGroup { group_filter: Some(filter.clone()), group_id: 0, sub_group_id: i };
    let link = bodies.create_and_add_body(&link, EActivation::Activate)?;

    let point = position + Vec3::new(0.0, 0.5, 0.0);
    let joint = PointConstraintSettings { point1: point, point2: point, ..Default::default() };
    system.add_constraint(bodies.create_constraint(&joint, previous, link).expect("both exist"));
    previous = link;
    links.push(link);
}
step(2.0);
assert!((bodies.get_position(links[2])[1] - 2.0).abs() < 0.05);
# Ok(())
# }
```

- Bodies with different group IDs always collide, if their layers do. So give each chain its own `group_id`; they can share the filter.
- The filter works for bodies. It does not change what a query finds.

## If a joint is soft or shakes

- Raise `num_velocity_steps`, or only for one joint `num_velocity_steps_override`.
- Do not hang a heavy body on a light one.
- Make a rope from fewer and longer parts.
- Look at [Troubleshooting](troubleshooting.md).

## More

- API: [`TwoBodyConstraint`](../api/rustyjolt_physics/trait.TwoBodyConstraint.html), [`HingeConstraint`](../api/rustyjolt_physics/struct.HingeConstraint.html), [`SliderConstraint`](../api/rustyjolt_physics/struct.SliderConstraint.html), [`SwingTwistConstraint`](../api/rustyjolt_physics/struct.SwingTwistConstraint.html), [`SixDOFConstraint`](../api/rustyjolt_physics/struct.SixDOFConstraint.html), [`MotorSettings`](../api/rustyjolt_physics/struct.MotorSettings.html), [`SpringSettings`](../api/rustyjolt_physics/struct.SpringSettings.html).
- Next: [Events](events.md)
