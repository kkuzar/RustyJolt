# Vehicles

After this page you have a car that you can drive, and you know what changes for a motorcycle and a tank.

A vehicle is one body and one constraint. The wheels are not bodies: the engine looks for the ground below each wheel and pushes the body with a spring.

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
use rustyjolt::math::degrees_to_radians;

// The body. A low center of mass keeps the car on its wheels.
let shape = BoxShape::new(Vec3::new(0.9, 0.2, 2.0), DEFAULT_CONVEX_RADIUS, None)?;
let shape = OffsetCenterOfMassShape::new(shape.into(), Vec3::new(0.0, -0.2, 0.0))?;
let start = RVec3::new(0.0, 1.0, 0.0);
let mut body = BodyCreationSettings::new(shape, start, Quat::identity(), EMotionType::Dynamic, MOVING);
body.override_mass_properties = EOverrideMassProperties::CalculateInertia;
body.mass_properties_override.mass = 1500.0;
let car = bodies.create_and_add_body(&body, EActivation::Activate)?;

// Left front, right front, left rear, right rear. Forward is +Z, and left is +X.
let wheels = [(0.9, 1.4), (-0.9, 1.4), (0.9, -1.4), (-0.9, -1.4)].map(|(x, z)| {
    let mut wheel = WheelSettingsWV::default();
    wheel.base.position = Vec3::new(x, -0.18, z);
    wheel.max_steer_angle = if z > 0.0 { degrees_to_radians(30.0) } else { 0.0 };
    Some(Arc::new(wheel) as Arc<dyn WheelSettings>)
});
// The engine drives the wheels 0 and 1
let front = VehicleDifferentialSettings { left_wheel: 0, right_wheel: 1, ..Default::default() };
let controller = WheeledVehicleControllerSettings { differentials: vec![front], ..Default::default() };
let settings =
    VehicleConstraintSettings { wheels: wheels.into(), controller: Some(Arc::new(controller)), ..Default::default() };

let mut vehicle = {
    let lock = system.get_body_lock_interface().read(car).expect("the car exists");
    VehicleConstraint::new(lock.body(), &settings)?
};
// Finds the ground. The layer says with what the wheels collide, and up to 80 degrees it is ground.
let tester = VehicleCollisionTesterRay::new(MOVING, Vec3::axis_y(), degrees_to_radians(80.0));
vehicle.set_vehicle_collision_tester(Arc::new(tester));
let vehicle = system.add_constraint(Box::new(vehicle));
system.add_step_listener(Arc::new(VehicleStepListener(vehicle)));

let drive = |forward, right, brake| {
    bodies.activate_body(car); // A car that sleeps does not react
    system.with_constraint_as(vehicle, |vehicle: &mut VehicleConstraint| {
        let controller = vehicle.get_controller_as_mut::<WheeledVehicleController>();
        controller.expect("it is a car").set_driver_input(forward, right, brake, 0.0);
    });
};
drive(1.0, 0.0, 0.0);
step(3.0);
assert!(bodies.get_position(car)[2] > 5.0);

drive(0.0, 0.0, 1.0);
step(3.0);
assert!(bodies.get_linear_velocity(car).length() < 0.1);

// To draw the wheels
let lock = system.get_body_lock_interface().read(car).expect("the car exists");
let wheels = system.with_constraint_as(vehicle, |vehicle: &mut VehicleConstraint| {
    [0, 1, 2, 3].map(|i| vehicle.get_wheel_world_transform(i, Vec3::axis_x(), Vec3::axis_y(), lock.body()))
});
for wheel in wheels.expect("it is a vehicle") {
    assert!((wheel.get_translation()[1] - 0.3).abs() < 0.05); // The center is one radius above the ground
}
# Ok(())
# }
```

Do not forget these three parts. Without them the car falls on its body or does not move:

- The collision tester.
- The step listener.
- `activate_body` when the driver does something.

## Input

[`WheeledVehicleController::set_driver_input`](../api/rustyjolt_physics/struct.WheeledVehicleController.html#method.set_driver_input) takes four numbers:

| Parameter | Range | Meaning |
|---|---|---|
| `forward` | -1 to 1 | Throttle. A negative value drives backward. With a manual gear box from 0 to 1: the gear decides the direction |
| `right` | -1 to 1 | Steering, 1 is right |
| `brake` | 0 to 1 | All wheels |
| `hand_brake` | 0 to 1 | Each wheel brakes with its `max_hand_brake_torque`. Set that to 0 for the front wheels |

The values stay until you set new ones. The engine does not make them smooth: turn the wheel over some frames.

## The collision tester

| Tester | How it looks for the ground | Use it for |
|---|---|---|
| [`VehicleCollisionTesterRay`](../api/rustyjolt_physics/struct.VehicleCollisionTesterRay.html) | A ray in the middle of the wheel. The fastest | Flat ground, many cars |
| [`VehicleCollisionTesterCastSphere`](../api/rustyjolt_physics/struct.VehicleCollisionTesterCastSphere.html) | A sphere | Curbs |
| [`VehicleCollisionTesterCastCylinder`](../api/rustyjolt_physics/struct.VehicleCollisionTesterCastCylinder.html) | The shape of the wheel. The slowest | Rough ground, motorcycles |

## Settings

| Where | Field | Default | Meaning |
|---|---|---|---|
| Wheel, `base` | `position` | 0 | Where the suspension is attached |
| | `suspension_min_length`, `suspension_max_length` | 0.3 m, 0.5 m | How far the wheel moves |
| | `suspension_spring` | 1.5 Hz, damping 0.5 | More is harder |
| | `radius`, `width` | 0.3 m, 0.1 m | |
| Wheel | `max_steer_angle` | 70° | In radians, 0 for wheels that do not steer |
| | `max_brake_torque`, `max_hand_brake_torque` | 1500 Nm, 4000 Nm | |
| | `longitudinal_friction`, `lateral_friction` | curves | Grip forward and to the side |
| Controller | `engine` | 500 Nm, 1000 to 6000 rpm | [`VehicleEngineSettings`](../api/rustyjolt_physics/struct.VehicleEngineSettings.html) |
| | `transmission` | 5 gears, automatic | [`VehicleTransmissionSettings`](../api/rustyjolt_physics/struct.VehicleTransmissionSettings.html) |
| | `differentials` | none | One for each driven axle. Without one the car does not drive |
| Vehicle | `anti_roll_bars` | none | Connect the left and right wheel, so that the car leans less in a curve |
| | `max_pitch_roll_angle` | off | The car cannot turn over farther than this |

For a car with four driven wheels, give two differentials. The sum of their `engine_torque_ratio` must be 1.

## Drawing the wheels

The last lines of the example use [`VehicleConstraint::get_wheel_world_transform`](../api/rustyjolt_physics/struct.VehicleConstraint.html#method.get_wheel_world_transform). It gives the place of a wheel, with steering, rotation and suspension. The two axes say how your model of the wheel lies: the first is its axle and the second is its up direction.

[`Wheel::has_contact`](../api/rustyjolt_physics/struct.Wheel.html#method.has_contact), [`Wheel::get_suspension_length`](../api/rustyjolt_physics/struct.Wheel.html#method.get_suspension_length) and [`Wheel::get_angular_velocity`](../api/rustyjolt_physics/struct.Wheel.html#method.get_angular_velocity) give more for sounds and effects. [`WheeledVehicleController::get_engine`](../api/rustyjolt_physics/struct.WheeledVehicleController.html#method.get_engine) has the revolutions, and [`WheeledVehicleController::get_transmission`](../api/rustyjolt_physics/struct.WheeledVehicleController.html#method.get_transmission) the gear.

## Motorcycles

Use [`MotorcycleControllerSettings`](../api/rustyjolt_physics/struct.MotorcycleControllerSettings.html). Its `base` has the settings of a car. The controller leans the motorcycle into the curve with a spring, so it does not fall over.

- Two wheels: 0 is the front and 1 the rear one.
- One differential with `left_wheel: -1` and `right_wheel: 1`.
- Set `max_pitch_roll_angle`, for example to 60 degrees.
- Use [`VehicleCollisionTesterCastCylinder`](../api/rustyjolt_physics/struct.VehicleCollisionTesterCastCylinder.html).
- For the input, ask for a [`MotorcycleController`](../api/rustyjolt_physics/struct.MotorcycleController.html). It has all functions of the [`WheeledVehicleController`](../api/rustyjolt_physics/struct.WheeledVehicleController.html), but it is another class: a request for a `WheeledVehicleController` gives `None`.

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
use rustyjolt::math::{degrees_to_radians, tan};

let shape = BoxShape::new(Vec3::new(0.2, 0.3, 0.4), DEFAULT_CONVEX_RADIUS, None)?;
let shape = OffsetCenterOfMassShape::new(shape.into(), Vec3::new(0.0, -0.3, 0.0))?;
let start = RVec3::new(0.0, 1.0, 0.0);
let mut body = BodyCreationSettings::new(shape, start, Quat::identity(), EMotionType::Dynamic, MOVING);
body.override_mass_properties = EOverrideMassProperties::CalculateInertia;
body.mass_properties_override.mass = 240.0;
let motorcycle = bodies.create_and_add_body(&body, EActivation::Activate)?;

let wheel = |z: f32, max_steer_angle: f32, slope: f32| {
    let mut wheel = WheelSettingsWV::default();
    wheel.base.position = Vec3::new(0.0, -0.27, z);
    wheel.base.radius = 0.31;
    wheel.base.width = 0.05;
    wheel.base.suspension_direction = Vec3::new(0.0, -1.0, slope).normalized();
    wheel.max_steer_angle = max_steer_angle;
    Some(Arc::new(wheel) as Arc<dyn WheelSettings>)
};
let angle = degrees_to_radians(30.0); // The front fork leans forward
let mut controller = MotorcycleControllerSettings::default();
controller.base.engine.max_torque = 150.0;
controller.base.differentials =
    vec![VehicleDifferentialSettings { left_wheel: -1, right_wheel: 1, ..Default::default() }];
let settings = VehicleConstraintSettings {
    wheels: vec![wheel(0.75, angle, tan(angle)), wheel(-0.75, 0.0, 0.0)],
    max_pitch_roll_angle: degrees_to_radians(60.0),
    controller: Some(Arc::new(controller)),
    ..Default::default()
};
let mut vehicle = {
    let lock = system.get_body_lock_interface().read(motorcycle).expect("it exists");
    VehicleConstraint::new(lock.body(), &settings)?
};
vehicle.set_vehicle_collision_tester(Arc::new(VehicleCollisionTesterCastCylinder::new(MOVING, 1.0)?));
let vehicle = system.add_constraint(Box::new(vehicle));
system.add_step_listener(Arc::new(VehicleStepListener(vehicle)));

system.with_constraint_as(vehicle, |vehicle: &mut VehicleConstraint| {
    assert!(vehicle.get_controller_as_mut::<WheeledVehicleController>().is_none());
    let controller = vehicle.get_controller_as_mut::<MotorcycleController>();
    controller.expect("it is a motorcycle").set_driver_input(1.0, 0.0, 0.0, 0.0);
});
step(3.0);
assert!(bodies.get_position(motorcycle)[2] > 5.0);
let up = bodies.get_rotation(motorcycle) * Vec3::axis_y();
assert!(up[1] > 0.9); // It did not fall over
# Ok(())
# }
```

The sample [`motorcycle.rs`](https://github.com/kkuzar/RustyJolt/blob/v0.1.0/crates/rustyjolt-samples/src/vehicle/motorcycle.rs) has values that work.

## Tanks

Use [`TrackedVehicleControllerSettings`](../api/rustyjolt_physics/struct.TrackedVehicleControllerSettings.html). Its `tracks` are two [`VehicleTrackSettings`](../api/rustyjolt_physics/struct.VehicleTrackSettings.html): 0 is left and 1 is right.

- The wheels are [`WheelSettingsTV`](../api/rustyjolt_physics/struct.WheelSettingsTV.html). Each track lists its `wheels` and one `driven_wheel`.
- [`TrackedVehicleController::set_driver_input`](../api/rustyjolt_physics/struct.TrackedVehicleController.html#method.set_driver_input) takes `forward`, a ratio for the left and the right track, and the brake. (1, 1) goes straight, (0.6, 1) turns left, and (-1, 1) turns on the spot. A ratio must not be 0.

The sample [`tank.rs`](https://github.com/kkuzar/RustyJolt/blob/v0.1.0/crates/rustyjolt-samples/src/vehicle/tank.rs) also has a turret with a motor.

## Removing a vehicle

First the listener, then the constraint, then the body: [`PhysicsSystem::remove_step_listener`](../api/rustyjolt_physics/struct.PhysicsSystem.html#method.remove_step_listener), [`PhysicsSystem::remove_constraint`](../api/rustyjolt_physics/struct.PhysicsSystem.html#method.remove_constraint), [`BodyInterface::remove_body`](../api/rustyjolt_physics/struct.BodyInterface.html#method.remove_body) and [`BodyInterface::destroy_body`](../api/rustyjolt_physics/struct.BodyInterface.html#method.destroy_body).

## More

- API: [`VehicleConstraint`](../api/rustyjolt_physics/struct.VehicleConstraint.html), [`VehicleConstraintSettings`](../api/rustyjolt_physics/struct.VehicleConstraintSettings.html), [`WheelSettingsWV`](../api/rustyjolt_physics/struct.WheelSettingsWV.html), [`WheeledVehicleController`](../api/rustyjolt_physics/struct.WheeledVehicleController.html).
- Next: [Ragdolls](ragdolls.md)
