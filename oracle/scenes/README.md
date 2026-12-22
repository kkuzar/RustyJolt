# Scenes

Small simulations that C++ and Rust both run. Each has one feature, so that a difference points to its cause.

- `oracle/golden.sh` writes `golden/<f|d>/<scene>.jgt`, or `.jgh` (a hash per step) for a scene with `hashes`.
- `target/oracle-f/jolt-oracle trace oracle/scenes/Stack.scene 0 4 a.jgt` records one scene with 4 threads. `0` steps means the number in the file.
- `cargo xtask diff a.jgt b.jgt` names the first step and field that differ. Record a `.jgt` to find the field of a `.jgh`.
- `rustyjolt_testkit::scene` reads a scene and `rustyjolt_testkit::Trace` its golden file. The format of a step is in `oracle/src/Trace.cpp`.

## Format

One command per line, words separated by spaces, `#` starts a comment. Lengths in m, time step 1/60 s with 1 collision step unless the scene changes it. Two object layers and two broad phase layers as in `legacy/PerformanceTest/Layers.h`: static bodies in 0, others in 1. After the commands at the start the broad phase is optimized.

| Line | Meaning |
|---|---|
| `steps n` | number of steps |
| `threads n` | at most n threads, because the result depends on their order |
| `hashes` | the golden file has only hashes |
| `expect f d` | hash of all positions and rotations at the end, single and double precision |
| `limits b p c` | maximum number of bodies, body pairs and contact constraints (default 1024 each) |
| `position_steps n` | `PhysicsSettings::mNumPositionSteps` |
| `in_flight_body_pairs n` | `PhysicsSettings::mMaxInFlightBodyPairs`: places in the queues of all jobs together |
| `change_contacts` | the listener asks for `OnContactSolved` and sets the inverse mass and inertia scales of row `(user data 1 + 2 * user data 2) % 4` in `CallbackLog::Change` |
| `step n` | the lines below run before step n (from 0); lines above the first `step` run at the start |
| `add motion shape x y z options` | creates and adds a body. `motion`: `static`, `kinematic`, `dynamic`. `shape`: `sphere radius` or `box hx hy hz convex_radius` |
| `remove i`, `insert i`, `destroy i` | `RemoveBody`, `AddBody` (activates), `DestroyBody` |
| `activate i`, `deactivate i` | |
| `time_step t n` | from now on each update has `t` seconds and `n` collision steps |
| `listener i` | adds a step listener. Of its calls n = 0, 1, 2...: `n % 40 == 10` activates the body, `20` adds torque (100, 200, 300), `21` adds force (1000, 2000, 0) |
| `velocity i x y z`, `force i x y z` | `SetLinearVelocity`, `AddForce` |
| `position i x y z` | `SetPosition` (activates) |
| `move_kinematic i x y z qx qy qz qw` | `MoveKinematic` in one step |
| `constraint class i j attributes` | creates and adds a constraint between two bodies, or `world`; see below |
| `chain class i n attributes` | the same for `n` pairs of bodies, `i` and `i + 1` to `i + n - 1` and `i + n`, each in the middle of its bodies |
| `gear_references c a b` | `SetConstraints` of `Gear` (two hinges) or `RackAndPinion` (hinge and slider) |
| `motor c axis state velocity position` | the state (number of `EMotorState`) and both targets. A position of `SwingTwist` or of a rotation of `SixDOF` is an angle around the axis and replaces the target orientation |
| `orientation c x y z w` | `SetTargetOrientationCS` of `SwingTwist`, `SixDOF` |
| `constraint_limits c axis min max` | `SetLimits`, `SetDistance`, `SetLength`, `SetHalfConeAngle(max)`; the axes of `SwingTwist` are twist, normal and plane |
| `friction c axis f`, `spring c axis mode f d` | the maximum friction; `SetLimitsSpringSettings` |
| `enable c 0/1`, `remove_constraint c` | `SetEnabled`, `RemoveConstraint` |
| `save`, `restore` | keeps the state of the system in memory and goes back to it. The step listeners do not go back |

`i` is the number of the body in the order of `add`, from 0. It is also the user data. A body that did not fit has a number too.

Options of `add`; the rest has the defaults of `BodyCreationSettings`:

- `rotation x y z w`, `velocity x y z`, `angular_velocity x y z`, `friction f`, `restitution f`, `damping linear angular`, `gravity_factor f`, `dofs bits`
- `sensor`, `linear_cast` (motion quality), `no_sleep`, `asleep` (added without activation; static bodies always are)
- `grid nx ny nz dx dy dz`: one body at `position + (dx, dy, dz) * (ix, iy, iz)`, calculated in `Real`, for each ix, iy, iz; iz changes first

Constraints have numbers `c` in the order of creation. `class` is a value of `EConstraintSubType`, such as `SixDOF`. `axis` is 0 to 5 for `SixDOF`, 0 (twist, X) to 2 for `SwingTwist`, and 0 for the others.

The attributes are names and values as in an ObjectStream file, with the defaults of the settings: `constraint Hinge 0 1 mPoint1 0 1 0 mPoint2 0 1 0 mLimitsMin -1`. Enums are numbers: `mSpace 0` is `LocalToBodyCOM`. An array starts with its length, and springs and motors are all their values: `mMaxFriction 6 0 0 0 1 1 1`, `mMotorSettings 0 2 1 -10 10 -10 10`. For a `Path` the words of the path come first, see `oracle/src/PathScene.h`.
