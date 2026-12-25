# rustyjolt-ffi

The interface of RustyJolt for other languages, made with [UniFFI](https://mozilla.github.io/uniffi-rs/). Only Swift is tested now.

It has `World` with bodies, `Shape` with a sphere, a box and a capsule, the 12 constraints, vehicles, ragdolls, arrays of bodies, events, a contact listener and `state_hash`. Queries and characters are not there yet.

    swift/test.sh
    swift/test.sh --features double-precision

This writes the Swift files to `target/swift`, builds a test program with them and compares the hashes of its scenes with Rust. The files are not in git. The library with double precision is another library with the same interface.

## Rules

- Every function returns a `Result`. Wrong input gives an error and changes nothing. `cargo xtask ffi` checks the first part, `tests/world.rs` the second.
- All threads can use a `World` at the same time. While a step runs, all calls wait, except `gravity`, `set_gravity`, `take_events` and `set_contact_listener`.
- An ID of a destroyed body or of another world gives the error `NoSuchBody`. After 256 bodies had the same place, an old ID can name a new body.
- Do not save IDs and do not compare them between runs: they contain the number of the world, so the same body has another ID in the next world or run. `state_hash` does not depend on it.
- Numbers have limits, so that no product of them becomes infinite:

| Value | Limit |
|---|---|
| Position | 1e12 m |
| Velocity, gravity, the forces of a step or an impulse divided by the mass | 1e5 m/s, rad/s or m/s² |
| Friction, restitution, gravity factor | 10 |
| Radius, half extent | 1e-4 to 1e5 m |
| Mass of a dynamic body | 1e9 kg |
| Length of a dynamic rod | about 1000 times its thickness |
| `delta_time` | 1 s, and at least 1e-6 s for each collision step |
| Constraint: limits, targets, points of a path | 1e4 m, a path 1e3 m |
| Constraint: `stiffness`, `damping` of a spring | 0, or 0.01 to 1e3 (frequency) or 1e12 (the other modes) |
| Constraint: ratio of a gear or a rack, of a pulley | 1e-3 to 1e3, 0.01 to 100 |
| Contact listener: mass scales, which are also for the inertia | 0.1 to 10 |
| Contact listener: surface velocity | 1e5 m/s and 50 rad/s |

A body itself moves with at most 500 m/s and about 47 rad/s: the engine lowers a higher velocity.

## Errors

| Error | When |
|---|---|
| `NoSuchBody` | The ID is of a destroyed body or of another world |
| `NoSuchConstraint` | The constraint was removed, or the ID is of another world or of a body |
| `InvalidArgument` | A number is over its limit, an array has a wrong length, or the body is not in the right state |
| `TooManyBodies` | `max_bodies` is reached, or the broad phase is full |
| `StepIncomplete` | The step is done, but `max_body_pairs` or `max_contact_constraints` was too low |
| `Busy` | A contact listener used a `World` |
| `Callback` | The step is done, but the contact listener gave an error or a wrong answer. It also has the flags of `StepIncomplete`, or 0 |
| `System` | The system gave no thread |

## Arrays

For many bodies use one call with an array, not one call for each body. An array is bytes: little endian, no gaps. An ID is a `u64`, the 3 numbers of a position are `f32`, or `f64` with double precision (`position_size` gives 4 or 8), and all others are `f32`.

| Function | One entry | Bytes |
|---|---|---|
| `active_bodies`, `bodies` (result) | ID, flags (`u32`: 1 is active, 2 is in the world), position, rotation, linear velocity, angular velocity | 64 or 76 |
| `bodies` (argument) | ID | 8 |
| `set_transforms`, `move_kinematic` | ID, position, rotation | 36 or 48 |
| `set_velocities` | ID, linear velocity, angular velocity | 32 |
| `add_forces` | ID, force | 20 |

`create_and_add_bodies` takes a list of settings. If one entry is wrong, no body changes. But an array is not one change for a step that runs in another thread at the same time: the step can see the first bodies changed and the others not.

In Swift, copy [swift/arrays.swift](swift/arrays.swift) into your project: it reads and writes these arrays.

## Events

`take_events` gives what happened since the last call: contacts added and removed, bodies that woke up or went to sleep, and with `persisted_events` also contacts that stay. The list has the contacts first and then the bodies, sorted by IDs and sub shapes. The events of one contact or one body are in the order in which they happened. So the list is equal with each number of threads.

- Call it after each step: the next step drops the events of the last one.
- It does not wait for a step in another thread, and then gives only a part of its events.
- An event can name a body that does not exist any more.

## Constraints

`add_constraint` joins two bodies, or a body and the world, and returns an ID. The world never uses the ID again. A `ConstraintFrame` is where a constraint holds a body: a point, an axis and a normal, all in the world, or relative to the center of mass with `is_local`. In Swift, the axis that turns or slides is `axis`.

- As in Jolt, a change of a constraint does not wake the bodies up. Call `activate_body` after you add or remove one, or start a motor.
- While a constraint uses a body, `destroy_body` gives an error, and while it is also enabled, `remove_body`. Remove or disable the constraint first. The bodies of the hinges of a gear also count.
- Two connected bodies still collide with each other. Give both the same `CollisionGroup` in their `BodySettings`: one `GroupFilter` object, one number for the group and one sub group. For a chain, give each link its own sub group, and the filter the pairs that ignore each other. Two groups collide.
- To break a constraint, read `constraint_state` after a step: the impulse divided by the time of the step is the force.
- When the two points of a constraint are extremely far apart, for example because you moved one body, the engine would calculate NaN. The constraint then pauses: it does nothing until they are closer, and `is_paused` of its state is true. A body with a size of 10 cm can be about 40 km away, and all others at most 100 km, also along an axis on which the constraint is free. For a pulley, the length of the rope counts, divided by a ratio below 1. A slider or a path also pauses when body 2 is farther from the axis or the path than about 80 times the size of body 1.
- Constraints that contradict each other, for example two hinges at two places, make their impulses larger in each step. When an impulse would give a body more than 1e8 m/s, the next collision step starts from 0 again.
- These two checks run before each collision step for each enabled constraint with a body that is awake. With an enabled constraint, a step in which all bodies sleep is a full step, as with a step listener in Jolt. So when you change the time of the step while they sleep, the first step after that can be a little different from Jolt without a listener.
- To lock a door, use `set_limits` with 0 and 0.
- With debug assertions, the engine can panic when a cone or swing-twist constraint is turned by exactly 180°, except for an error of about 1e-21, as in Jolt. A release build has no problem with it.

What `add_constraint` refuses, and why:

| What | Why |
|---|---|
| A point that is too far from a small body, for example more than about 6 m from a box of 10 cm | The solver inverts a matrix, and with `f32` its result would have a wrong sign: the bodies explode. Use a distance constraint, which has no limit |
| A very thin rod, longer than about 70 times its thickness, in a fixed, slider or path constraint, or a six-DOF constraint without a free rotation: for example an arrow of 0.8 m and 6 mm | The same. Give it a thicker shape |
| A dynamic box smaller than about 1 cm as body 1 of a slider or a path | The precision of `f32` is not sufficient when the points move apart. Exchange the bodies |
| A dynamic body with an extremely small inertia, less than about 3e-12 kg m²: for example a needle of 3 mm and 1 mm | A product becomes infinite |
| A ratio of a pulley that is not from 0.01 to 100 | Several pulleys make the error of a position larger by this ratio, until it is NaN |
| `is_local` without the second frame or point | The first one is relative to body 1, so it is wrong for body 2 |
| A force of a motor that cannot be 0 | It would push also when it is at its target |
| Two perpendicular axes of a hinge | The direction in which they come together is not defined |
| Limits of a hinge or slider without 0, and at the creation both 0 without a spring | The position at the start is 0. Use a fixed constraint for the second, or `set_limits` later |
| A path that turns by 180° or more between two points, or has its normal along its direction | Its direction would be 0 at some place. Add more points |
| A kinematic body in a pulley, and a body that is not dynamic in a gear | The engine does not support them. A static body is allowed in a pulley |
| A hinge of a gear whose body 1 is dynamic | The result would depend on the number of threads. Leave `constraint1` and `constraint2` out: then the teeth can drift |

## Vehicles

`add_vehicle` makes a vehicle of a dynamic body: a car or a motorcycle with `VehicleDrive::Wheels`, or a tank with `VehicleDrive::Tracks`. It returns the ID of a constraint, so `remove_constraint`, `set_constraint_enabled` and the rules for the bodies are as above.

- In the space of the body, forward is +Z, up is +Y, **left is +X and right is -X**: this is for `left_wheel`, `left_right_split`, the tracks and `DriverInput.right`. The wheels are not bodies: `vehicle_state` tells where to draw them.
- `WheelTest::Ray` and `Sphere` need gravity along -Y. No wheel test looks at collision groups.
- `set_driver_input` stays until the next call, and a change of it wakes the body up. `set_gear` is for a manual gear box.
- The chassis must be a real one: `add_vehicle` refuses it when a wheel is farther away than about 20 times its size, or its mass is less than 1 g, because `f32` is not sufficient. For example, a motorcycle whose only shape is a frame of 6 x 10 cm.
- A motorcycle is a vehicle with two wheels and `lean`. The damping of the lean, multiplied by the time of a collision step, must be less than about 0.8 times the inertia of the body around Z, else the motorcycle spins. The default of Jolt, 1000, needs 21 kg m² with 1/60 s: for a box of 300 kg, 50 cm wide and 60 cm high, use 700 or less.
- A wheel can be in one differential only.
- Not there yet: camber, toe, an own steering axis or force point of a wheel, the preload of a suspension, the integral part of the lean and a motorcycle that does not lean for a time, an own gravity of a vehicle, and the callback that changes the impulses of a tire. Use the friction curves instead of the last one.

## Ragdolls

`create_ragdoll` creates bodies and the joints to their parents in one call, or nothing after an error. The parts are ordinary bodies and constraints, and there is no object for the ragdoll: keep the IDs.

- A body does not collide with its parent, when no part has a `collision_group`. Give each ragdoll another `group`: two ragdolls with the same one do not collide, and `CollisionGroup` uses the same numbers.
- `is_stabilized` moves mass and inertia between neighbors, as Jolt does, so that thin arms do not stretch.
- `drive_to_pose` turns the motors of swing-twist constraints and hinges on. To follow an animation without physics, create kinematic bodies with `create_and_add_bodies`, without joints, and use `move_kinematic`: two kinematic bodies cannot have a joint.

## Contact listener

Only for decisions inside the step: refuse a contact, or change its friction, bounce, masses or surface velocity. `set_contact_listener` takes the object layers that need it, and all other contacts do not call it.

- Several threads call it at the same time, and the step waits. A call in Swift costs about 5 µs, so 1000 contacts cost some ms.
- It must not use a `World`: that gives `Busy`.
- **It must not wait for another thread that uses the same `World`. Then the step never ends, and nothing can find it.**
- For equal runs it must give the same answer for the same contact.
- After an error or a wrong answer the contact gets the normal settings. The step goes on, and at its end `step` gives `Callback` with one of the errors. With several threads this can be another one in each run.
- A mass scale of 0, an infinite mass, is an error. Jolt allows it, and advises to give a pair always the same scales. But when a listener changes its answer, a small body between two large ones can get an infinite velocity, and we cannot check that. Use 0.1 for the heavy body and 10 for the other one: then the ratio of their masses is 100 times greater in this contact. With equal masses the heavy body gets about 1 % of the change of velocity.
- It can make a contact a sensor, but it cannot make a sensor collide.
- `set_contact_listener` does not wait for a step in another thread, which can still call the old listener.
- A listener that keeps the `World` is never freed. Remove it at the end with an empty `set_contact_listener`.

## `unsafe`

RustyJolt has no `unsafe` code of its own, and `forbid(unsafe_code)` is on in this crate too. But the macros of UniFFI write `unsafe` code into this crate, because no other language can call Rust without it. The compiler does not report code of such macros. So for this crate, and only for this one, you also trust UniFFI. The physics crates do not use it.

## Licence

This crate is MIT. UniFFI has the [Mozilla Public License 2.0](https://www.mozilla.org/MPL/2.0/) (MPL-2.0), and its code is in the library that you build. In short, and not as legal advice:

- Your own code can keep its licence, also when it is closed.
- When you give the library or an app with it to others, tell them that it has UniFFI under MPL-2.0, and where its source is: <https://github.com/mozilla/uniffi-rs>, version 0.32.2. The notice file of your app is the place for this, next to the MIT texts of RustyJolt and the licences of the other crates.
- When you change the files of UniFFI itself, publish the changed files under MPL-2.0. RustyJolt does not change them.
