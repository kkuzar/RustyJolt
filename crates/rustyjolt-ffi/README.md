# rustyjolt-ffi

The interface of RustyJolt for other languages, made with [UniFFI](https://mozilla.github.io/uniffi-rs/). Swift, and Kotlin on the JVM, are tested. Kotlin is experimental. On Android it is tested in an emulator with x86-64, not on an arm64 device.

It has `World` with bodies, all shapes except compounds that can change, the 12 constraints, vehicles, ragdolls, arrays of bodies, events, a contact listener, queries, characters, soft bodies and `state_hash`. Hair is not there yet.

    swift/test.sh
    kotlin/test.sh --features double-precision

This writes the Swift or Kotlin files to `target/swift` or `target/kotlin`, builds a test program with them and compares the hashes of its scenes with Rust. The files are not in git. The library with double precision is another library with the same interface.

    swift/package.sh
    swift/test_package.sh

The first makes two zip files in `target/swift-package`: the Swift packages `RustyJolt` and `RustyJoltDouble` for macOS, iOS and the iOS simulator, with a readme and an example. The second uses them in a new project. Start the workflow `Bindings` by hand to do both on GitHub. Nothing is published.

## Libraries of a release

A release on GitHub has, for Linux (x86-64, arm64), macOS (arm64, x86-64) and Windows (x86-64) and for each precision, an archive with the dynamic and the static library and the Swift and Kotlin files that belong to them. It also has the Swift packages, the AARs and `SHA256SUMS.txt`.

**These libraries are this crate: the interface of UniFFI for Swift and Kotlin. They are not a hand-made C API.** Their C symbols are those that UniFFI generates, and they can change with each version. Rust programs do not need them.

The `README.txt` of each archive names the system libraries that the static library needs (`rustc --print native-static-libs`), and the oldest glibc (Linux) or macOS. The files for macOS x86-64 are cross-compiled and never run.

[release.sh](release.sh) writes and tests these files. The workflow `release.yml` calls it for a tag `v*`, or by hand with the name of a tag.

## Rules

- Every function returns a `Result`. Wrong input gives an error and changes nothing. `cargo xtask ffi` checks the first part, the tests of the crate the second.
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
| Mass of a dynamic body | 4e-9 to 1e9 kg |
| Damping | 1000 |
| Length of a dynamic rod | about 1000 times its thickness, about 250 times for a hull or a compound, or about 75 times if it is not along X, Y or Z of its shape |
| Corner of a mesh or hull, height, position of a part, offset | 1e5 m on each axis |
| Bounds of a shape | 2e5 m from its center of mass |
| Scale | 1e-3 to 1e3, also negative |
| Shapes in shapes | 100 levels, and 65536 parts in total |
| Direction of a ray or cast | 1e6 m on each axis |
| `delta_time` | 1 s, and at least 1e-6 s for each collision step |
| Character: `delta_time` | 0, or 1e-4 to 1 s |
| `CharacterVirtual`: mass, strength | 1e4 kg, 1e5 N |
| `CharacterVirtual`: mass × gravity × `delta_time` | 1e4 kg m/s |
| `CharacterVirtual`: padding, contact distance | 1e-3 to 10 m |
| Character: height of a step and other distances | 1000 m |
| Constraint: limits, targets, points of a path | 1e4 m, a path 1e3 m |
| Constraint: `stiffness`, `damping` of a spring | 0, or 0.01 to 1e3 (frequency) or 1e12 (the other modes) |
| Constraint: ratio of a gear or a rack, of a pulley | 1e-3 to 1e3, 0.01 to 100 |
| Soft body: vertices | 100000, at most 1000 m from the origin on each axis at the start |
| Soft body: mass of a vertex | 1e-6 to 1e6 kg, or 0 to pin it |
| Soft body: entries of `faces`, `edges` or `volumes` | 1.6 million each |
| Soft body: vertices that constraints connect to one vertex | 256. Long range attachments do not count |
| Soft body: vertices × (connections of a vertex)², vertices × separate pieces | 1e8 each, or `SoftBodySharedSettings` takes minutes. A vertex without a constraint is a piece |
| Soft body: distance of connected vertices | at least 1e-4 m |
| Soft body: compliance, pressure × volume | 1e6 m/N, 1e6 J |
| Soft body: acceleration of a vertex by the forces of a step or by the pressure at the start | 1e5 m/s². Each vertex gets an equal part of a force |
| Soft body: `vertex_radius`, `num_iterations` | 0 to 10 m, 1 to 100 |
| Contact listener: mass scales, which are also for the inertia | 0.1 to 10 |
| Contact listener: surface velocity | 1e5 m/s and 50 rad/s |

In a debug build the engine also asserts that the moments of inertia of a new body are exact. For a very small, large or thin hull, or such a shape in another shape, this can fail, about once in 100000 extreme random bodies. Then `create_body` panics. A step can panic too, as in Jolt: for a cone or swing-twist constraint that is almost exactly 180° from its start, and for a velocity whose square is infinite. A panic is an error in Swift and an `InternalException` in Kotlin. A release build has no such checks, and goes on without NaN. The exception is a soft body: see its section.

A body itself moves with at most 500 m/s and about 47 rad/s: the engine lowers a higher velocity.

## Errors

| Error | When |
|---|---|
| `NoSuchBody` | The ID is of a destroyed body or of another world |
| `NoSuchConstraint` | The constraint was removed, or the ID is of another world or of a body |
| `InvalidArgument` | A number is over its limit, an array has a wrong length, or the body is not in the right state |
| `TooManyBodies` | `max_bodies` is reached, or the broad phase is full |
| `StepIncomplete` | The step is done, but `max_body_pairs` or `max_contact_constraints` was too low |
| `Busy` | A contact listener used a `World` or a character, or another thread uses the character now |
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
| `soft_body_vertices`, `set_soft_body_vertices` | Position, velocity: relative to the body, and always `f32` | 24 |
| `set_soft_body_masses` | Mass | 4 |

`create_and_add_bodies` takes a list of settings. If one entry is wrong, no body changes. Only after a panic in the engine, which would be a bug, the first bodies of the list can stay. But an array is not one change for a step that runs in another thread at the same time: the step can see the first bodies changed and the others not.

Copy [swift/arrays.swift](swift/arrays.swift) or [kotlin/arrays.kt](kotlin/arrays.kt) into your project: it reads and writes these arrays, and those of shapes and rays. The Swift packages and the AAR already have it.

## Settings of a body

- `mass` changes the mass, and the shape gives the moments of inertia for it.
- `freedom` locks axes of the world, for example for a game in 2D. At least one of the three axes to move must be free. It is also for kinematic bodies.
- `linear_cast` is for small and fast bodies, such as bullets: they do not go through thin walls. It needs a shape without a tip (a cone) and without a negative scale. The hit of such a body can call the contact listener a second time in one step, and the surface velocity does nothing for it. A contact event can name a hit that did not happen, because the other body was stopped before. Such a body does not find sensors on its way, and `linear_cast` does nothing for a sensor.
- `enhanced_internal_edge_removal` lets a body slide over a mesh without bumps.

## Shapes

A `Shape` does not change, and many bodies can use one. Lengths are in m, and a dynamic body has 1000 kg/m³, or the `mass` of its settings.

| Function | Shape |
|---|---|
| `sphere`, `box`, `capsule`, `cylinder`, `tapered_capsule`, `tapered_cylinder` | Capsules and cylinders are along Y |
| `convex_hull` | Around points. Fast, also for dynamic bodies |
| `mesh`, `height_field`, `plane` | For the ground: static and kinematic bodies, no sensors |
| `triangle` | Not for dynamic bodies |
| `compound` | Several shapes in one |
| `scaled`, `moved`, `offset_center_of_mass` | Another shape with a change |

| Array | One entry | Bytes |
|---|---|---|
| `convex_hull`: `points`, `mesh`: `vertices` | X, Y, Z | 12 |
| `mesh`: `indices` | 3 `u32`, counter clockwise when you look at the front | 12 |
| `height_field`: `samples` | Height, or the largest finite `f32` for a hole. Row by row: X goes first | 4 |

- Meshes, height fields and planes cannot collide with each other, so they cannot be dynamic or sensors. For a dynamic body use a compound of convex shapes, and for a sensor a box or such a compound.
- A mesh or a height field in a compound makes the whole compound only for the ground.
- `save` gives the bytes of a shape, and `load` makes the shape again. This is faster than to build a large mesh or hull. Damaged bytes give an error, but `load` is no protection against bytes that somebody made on purpose. Do not load shapes from people that you do not trust.
- There are no materials, no density and no shapes of your own yet, and a compound cannot change.

## Queries

| Function | Result |
|---|---|
| `cast_ray`, `cast_ray_all` | The first hit or all hits of a ray |
| `cast_rays` | The first hits of many rays, as an array |
| `cast_shape`, `cast_shape_all` | The first hit or all hits of a shape that moves along a line |
| `collide_shape` | What touches a shape, or is near it |
| `collide_point` | What contains a point |

| Array | One entry | Bytes |
|---|---|---|
| `cast_rays` (argument) | Origin (as a position), direction | 24 or 36 |
| `cast_rays` (result) | ID, sub shape (`u32`), fraction, normal. All 0 without a hit | 28 |

- A direction has the length of the ray: there are no hits after its end. The fraction is 0 at the origin and 1 at the end.
- The hits are sorted: the closest or deepest first, and equal ones by the ID and the sub shape. So they are equal with each number of threads.
- As in Jolt, `cast_ray` and `cast_shape` can miss the closest hit and give one a bit farther away, about once in 20000 random scenes. The functions with `_all` find it.
- Queries find sensors too. Give sensors their own object layer, and leave it out with a `QueryFilter`.
- `QueryFilter` selects object layers, and bodies to ignore. An ignored body can already be destroyed.
- A ray hits both sides of a triangle, and the normal is always that of the front. `cast_shape` and `collide_shape` hit only its front.
- A cast that starts in a contact and moves out of it does not hit that body.
- The shape of a query cannot have a mesh, a height field or a plane.
- The numbers have single precision, so a ray of 1e6 m is exact to about 0.1 m.
- When a step starts in another thread during a query, the query can find some bodies at their old place and others at the new one. This is also true for the rays of one `cast_rays`.
- Bodies are found after `add_body`, also before the first step. After you add many bodies, call `optimize_broad_phase` once: then queries are faster.

## Characters

| | `Character` | `CharacterVirtual` |
|---|---|---|
| What it is | A dynamic body that does not turn | No body, only `update` and `extended_update` move it |
| Good for | Many simple characters | The player |
| Stairs, stays on the floor | No | With `extended_update` |
| Moving bodies push it | Yes | Only in its own `update` |

```swift
let base = CharacterBaseSettings(shape: capsule, objectLayer: 1, supportHeight: 0.3)
let player = try CharacterVirtual(world: world, settings: CharacterVirtualSettings(base: base))

// For each frame. `x` and `z` are the velocity that the player wants
try player.updateGroundVelocity()
let state = try player.state()
var velocity = Vec3(x: x, y: state.linearVelocity.y, z: z)
if state.ground.state == .onGround {
    velocity = Vec3(x: x + state.ground.velocity.x, y: state.ground.velocity.y, z: z + state.ground.velocity.z)
}
velocity.y += try world.gravity().y * deltaTime
try player.setLinearVelocity(velocity: velocity)
try player.extendedUpdate(deltaTime: deltaTime)
try world.step(deltaTime: deltaTime)
```

- Put the origin of the shape at the feet: `Shape.moved` with the capsule moved up. Otherwise `support_height` and the steps are hard to understand.
- `update` does not change the velocity, also when the character hits a wall or the floor. So set it before each update, with the gravity.
- `extended_update` takes away the part of the velocity that goes into a slope that is too steep.
- To turn a `CharacterVirtual` in each frame use `set_rotation`: `set_position_and_rotation` also searches all contacts.
- `inner_body_layer` gives a `CharacterVirtual` a body. With it rays and sensors find the character, and other bodies collide with it.
- The body of a character is removed with the last reference to the character. `remove_body` and `destroy_body` refuse it. That waits for a step in another thread. When the last reference goes in a contact listener, `step` removes the body at its end.
- A character keeps its `World`. For equal runs, make and update the characters in the same order. `state_hash` of the world does not have a `CharacterVirtual`, which has its own. That one can differ between processors while the character stands on something so thin that `ground.normal` is 0.
- There is no listener for the contacts of a character: `contacts` gives those at the end of the update. After `set_shape` and `set_position_and_rotation` it has no sensors until the next update.
- After a step up or down in a sensor, `ground.body` can be the sensor until the next update.
- As in Jolt, a `CharacterVirtual` that touches a soft body with a pinned vertex (mass 0) can make NaN, if its velocity against the soft body is exactly 0. This is extremely rare.
- `set_ignored_bodies` is for a body that the character carries. It is not possible yet to change `up` or `max_strength`.

## Soft bodies

A soft body has vertices with a mass, and constraints between them. Its faces collide.

```swift
let settings = try SoftBodySharedSettings(
    vertices: vertices, faces: faces,
    constraints: FaceConstraints(compliance: 1e-5, bendType: .distance, bendCompliance: 1e-3, longRangeAttachment: .none))
let cloth = try world.createSoftBody(settings: SoftBodySettings(shared: settings, objectLayer: 1, position: position))
try world.addBody(id: cloth)

// For each frame
let state = try world.bodyState(id: cloth)
let vertices = try world.softBodyVertices(id: cloth) // or `softBodyVertexEntries`, relative to `state`
```

- `FaceConstraints` makes the edges from the faces. Without it a body has only the `edges` and `volumes` that you give, for example a rope. `SoftBodySharedSettings.cube` is jelly.
- Many bodies can share the settings: to make them is slow, because it sorts the constraints for several threads.
- A vertex with a mass of 0 is pinned. It moves only with its velocity, and goes through other bodies. For a long cloth with pinned vertices use a long range attachment, or it stretches. It needs faces: `edges` do not count for it, so a rope cannot have it.
- Only a closed body can have a pressure, as a balloon. The front of its faces must be outside. "Closed" is checked only by the sum of the normals of all faces. When the pressure is too high for the mass, make a very light balloon heavier.
- `vertex_radius` keeps the vertices away from other bodies, so that a cloth is not in them when you draw it.
- `add_body`, `remove_body`, `destroy_body`, `body_state`, `set_position_and_rotation`, `add_force` and queries work as for other bodies. `active_soft_bodies` has the ones that move, and `active_bodies` does not.
- The vertices give the velocity of the body. So `set_velocity` and `add_impulse` only wake it up: use `set_soft_body_vertices`.
- Soft bodies do not collide with each other, and there are no contact events for them and no calls of the contact listener.
- `state_hash` has the positions and velocities of the vertices, but not their masses and not the pressure.
- As in Jolt, a soft body can break: a vertex goes very far away, or its numbers become NaN. The release build does not stop this. In random scenes with normal values and rigid bodies that hit the cloth, a vertex was more than 1 km away in about 1 of 240 scenes. NaN came in about 1 of 10000, mostly with `BendType.dihedral`. It is 70 to 90 times more often with a `delta_time` up to 1 s, so use steps of 1/60 s, and more often with velocities of 1e5 m/s or a new mass or pressure while it moves.
- NaN does not stay in the soft body. In about 1 of 4 scenes with NaN, a rigid body that touched it had NaN too, and sometimes a character. Such a body can also disturb collisions and queries of others. When it matters, look at the position and velocity in `body_state` after each step. Destroy the soft body when it is NaN or far away, and each body and character that has NaN. Before you destroy such a body, remove its constraints.
- Skinned vertices, rods and own bend constraints are not possible yet.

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
- A joint between two bodies with different locked moves can be soft. More `num_velocity_steps` make it stiffer.
- `PathRotation.followsPath` does not turn body 2 around an axis that both bodies lock.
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
| A soft body | Jolt cannot do it. Pin a vertex with a mass of 0 and move it with its velocity |
| `is_local` without the second frame or point | The first one is relative to body 1, so it is wrong for body 2 |
| A force of a motor that cannot be 0 | It would push also when it is at its target |
| A path that turns around one axis (`AroundTangent`, `AroundNormal`, `AroundBinormal`), when one or two turns are locked for both bodies | It would not hold its axis. Use another `rotation_type` |
| A hinge of bodies with one or two locked turns, except exactly along the only free one, as in a 2D game | Not supported yet: it would not hold its axis |
| Two perpendicular axes of a hinge | The direction in which they come together is not defined |
| Limits of a hinge or slider without 0, and at the creation both 0 without a spring | The position at the start is 0. Use a fixed constraint for the second, or `set_limits` later |
| A path that turns by 180° or more between two points, or has its normal along its direction | Its direction would be 0 at some place. Add more points |
| A kinematic body in a pulley, and a body that is not dynamic in a gear | The engine does not support them. A static body is allowed in a pulley |
| A hinge of a gear whose body 1 is dynamic | The result would depend on the number of threads. Leave `constraint1` and `constraint2` out: then the teeth can drift |

## Vehicles

`add_vehicle` makes a vehicle of a dynamic body: a car or a motorcycle with `VehicleDrive::Wheels`, or a tank with `VehicleDrive::Tracks`. It returns the ID of a constraint, so `remove_constraint`, `set_constraint_enabled` and the rules for the bodies are as above.

- In the space of the body, forward is +Z, up is +Y, **left is +X and right is -X**: this is for `left_wheel`, `left_right_split`, the tracks and `DriverInput.right`. The wheels are not bodies: `vehicle_state` tells where to draw them.
- `WheelTest::Ray` and `Sphere` need gravity along -Y. No wheel test looks at collision groups.
- Different from Jolt: wheels ignore soft bodies. They stand on the ground below a cloth, and only the chassis touches it.
- `set_driver_input` stays until the next call, and a change of it wakes the body up. `set_gear` is for a manual gear box.
- The chassis must be a real one: `add_vehicle` refuses it when a wheel is farther away than about 20 times its size, or its mass is less than 1 g, because `f32` is not sufficient. For example, a motorcycle whose only shape is a frame of 6 x 10 cm. It also refuses a body that cannot turn on any axis, such as that of a character. One or two locked turns are allowed: they are axes of the world, and steering or leaning around a locked axis has no effect. Give the chassis its `mass`, and lower its center with `Shape.offsetCenterOfMass`, so that it does not roll over.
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

- Several threads call it at the same time, and the step waits. A call costs about 5 µs in Swift and 12 µs in Kotlin, so 1000 contacts cost some ms.
- It must not use a `World`: that gives `Busy`.
- **It must not wait for another thread that uses the same `World`. Then the step never ends, and nothing can find it.**
- For equal runs it must give the same answer for the same contact.
- After an error or a wrong answer the contact gets the normal settings. The step goes on, and at its end `step` gives `Callback` with one of the errors. With several threads this can be another one in each run.
- A mass scale of 0, an infinite mass, is an error. Jolt allows it, and advises to give a pair always the same scales. But when a listener changes its answer, a small body between two large ones can get an infinite velocity, and we cannot check that. Use 0.1 for the heavy body and 10 for the other one: then the ratio of their masses is 100 times greater in this contact. With equal masses the heavy body gets about 1 % of the change of velocity.
- It can make a contact a sensor, but it cannot make a sensor collide.
- `set_contact_listener` does not wait for a step in another thread, which can still call the old listener.
- A listener that keeps the `World` is never freed. Remove it at the end with an empty `set_contact_listener`.

## Kotlin

**This is experimental**, because one mistake can crash the program or damage its data: never give a closed object to a function or a record. UniFFI 0.33 does not check it ([issue 3034](https://github.com/mozilla/uniffi-rs/issues/3034)). `destroy` of a record closes the objects in it, also when other records use them.

The program needs three things: the library, which is `librustyjolt_ffi.so` on Linux, the generated `rustyjolt.kt` with `arrays.kt`, and the jar of [JNA](https://github.com/java-native-access/jna) 5.12 or newer. [kotlin/test.sh](kotlin/test.sh) shows the commands.

```kotlin
World(settings).use { world ->
    val ball = Shape.sphere(0.5f).use { shape ->
        world.createBody(BodySettings(shape, MotionType.DYNAMIC, objectLayer = 1u, position = RVec3(y = 2.0)))
    }
    world.addBody(ball)
    world.step(1f / 60f)
    for (body in world.activeBodyEntries()) println(body.position)
}
```

- `close` frees an object, and `use` calls it. Without it the garbage collector does this, but it does not know how large a `World` is. A function of a closed object gives an `IllegalStateException`. A `Shape` can be closed when the bodies have it.
- The errors are the classes of `JoltException`.
- On the JVM a call costs 0.4 µs with only numbers, and 3 to 30 µs with records: 1000 `bodyState` take 3 ms, and `activeBodyEntries` for 1000 bodies 0.2 ms. So use the arrays.
- Without `arrays.kt`: an array that you give is a direct `ByteBuffer`, little endian, from its position to its limit. Call `Reference.reachabilityFence(buffer)` after the function, or the garbage collector can free the buffer too early. An array that you get is a `ByteArray`.
- What a contact listener throws gives `JoltException.Callback`.

### Android

[android/build.sh](android/build.sh) writes an AAR for `arm64-v8a` and `x86_64` into `target/android/maven`, with the library, `rustyjolt.kt`, `arrays.kt` and the rules for R8. The texts of the licences are in `target/android`. Nothing is published. It needs Linux with JDK 17 and the Android SDK and NDK. In the project of your app:

```kotlin
// settings.gradle.kts, in dependencyResolutionManagement
repositories { google(); mavenCentral(); maven("<RustyJolt>/target/android/maven") }
// build.gradle.kts of the app
dependencies { implementation("rustyjolt:rustyjolt:0.1.0") }
```

- The lowest version is Android 9 (API 28), because older ones do not have `Reference.reachabilityFence`.
- [android/test.sh](android/test.sh) runs the scenes of `kotlin/main.kt` in an app with this AAR and compares their hashes with Rust. It needs a running emulator or device.
- With `--features double-precision` both scripts use double precision.
- In the emulator, 1000 `bodyState` take 3 to 5 ms in a release build. A debug build is slower.

## `unsafe`

RustyJolt has no `unsafe` code of its own, and `forbid(unsafe_code)` is on in this crate too. But the macros of UniFFI write `unsafe` code into this crate, because no other language can call Rust without it. The compiler does not report code of such macros. The Kotlin code of UniFFI can also break the safety of memory: see [Kotlin](#kotlin). So for this crate, and only for this one, you also trust UniFFI. The physics crates do not use it.

## Licence

This crate is MIT. UniFFI has the [Mozilla Public License 2.0](https://www.mozilla.org/MPL/2.0/) (MPL-2.0), and its code is in the library that you build. In short, and not as legal advice:

- Your own code can keep its licence, also when it is closed.
- When you give the library or an app with it to others, tell them that it has UniFFI under MPL-2.0, and where its source is: <https://github.com/mozilla/uniffi-rs>, version 0.33.0. The notice file of your app is the place for this, next to the MIT texts of RustyJolt and the licences of the other crates.
- When you change the files of UniFFI itself, publish the changed files under MPL-2.0. RustyJolt does not change them.
- With Kotlin your program also has JNA, which has the licences LGPL-2.1-or-later and Apache-2.0: you can select one.
