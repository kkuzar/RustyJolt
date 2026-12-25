# Scenes

Small simulations that C++ and Rust both run. Each has one feature, so that a difference points to its cause.

- `oracle/golden.sh` writes `golden/<f|d>/<scene>.jgt`, or `.jgh` (a hash per step) for a scene with `hashes`.
- `target/oracle-f/jolt-oracle trace oracle/scenes/Stack.scene 0 4 a.jgt` records one scene with 4 threads. `0` steps means the number in the file.
- `cargo xtask diff a.jgt b.jgt` names the first step and field that differ. Record a `.jgt` to find the field of a `.jgh`.
- `rustyjolt_testkit::scene` reads a scene and `rustyjolt_testkit::Trace` its golden file. The format of a step is in `oracle/src/Trace.cpp`.

## Format

One command per line, words separated by spaces, `#` starts a comment. Lengths in m, time step 1/60 s with 1 collision step unless the scene changes it. Two object layers and two broad phase layers as in `third_party/JoltPhysics/PerformanceTest/Layers.h`: static bodies in 0, others in 1. After the commands at the start the broad phase is optimized.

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
| `character shape x y z options` | creates a `Character` and adds its body, which takes the next body number. Its layer is 1. Options: `rotation x y z w`, `slope radians`, `supporting nx ny nz c`, `enhanced`, `mass m`, `friction f`, `gravity_factor f`, `separation d` (of `PostSimulation` after each step, default 0.05) |
| `character_velocity i x y z` | sets the velocity of character i, counted from 0 |
| `character_walk i x z` | from now on, before each step in which character i is supported: its velocity becomes x and z plus that of the ground, y does not change |
| `character_shape i max_penetration shape` | `SetShape` |
| `step n` | the lines below run before step n (from 0); lines above the first `step` run at the start |
| `add motion shape x y z options` | creates and adds a body. `motion`: `static`, `kinematic`, `dynamic`. `shape`: see below |
| `remove i`, `insert i`, `destroy i` | `RemoveBody`, `AddBody` (activates), `DestroyBody` |
| `activate i`, `deactivate i` | |
| `time_step t n` | from now on each update has `t` seconds and `n` collision steps |
| `listener i` | adds a step listener. Of its calls n = 0, 1, 2...: `n % 40 == 10` activates the body, `20` adds torque (100, 200, 300), `21` adds force (1000, 2000, 0) |
| `velocity i x y z`, `force i x y z` | `SetLinearVelocity`, `AddForce` |
| `position i x y z` | `SetPosition` (activates) |
| `motion i motion` | `SetMotionType` (activates) |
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

Soft bodies (`oracle/src/SceneSoftBody.h`):

| Line | Meaning |
|---|---|
| `soft_attributes compliance shear bend lra multiplier bend_type` | `VertexAttributes` and `EBendType` for the `soft_body` lines below. `lra`: `none`, `euclidean`, `geodesic`; `bend_type`: `none`, `distance`, `dihedral` |
| `soft_body cloth nx nz spacing fixed x y z options` | cloth in the XZ plane, centered. `fixed` (kinematic vertices): `none`, `corners`, `first_row`, `ends` (first and last row) |
| `soft_body cube n spacing x y z options` | `sCreateCube` |
| `soft_body sphere radius theta phi x y z options` | as `SoftBodyCreator::CreateSphere` |
| `soft_body rods n length x y z options` | chain of n vertices that goes down, then to +X, first vertex fixed, last rod reversed. `compliance` is for stretch and shear, `bend` for bend and twist (the largest float is 0) |
| `skin i x y z qx qy qz qw hard` | `SkinVertices` with one joint; `hard`: 0 or 1 |
| `vertex_velocity i v x y z`, `vertex_inv_mass i v m` | changes vertex v; the mass of the body stays |
| `soft_listener i j mode` | only at the start. What `validate` answers for soft body i and body j: 0 and 7 accept, 1 scale of mass and inertia 2 is 0.1, 2 mass scale 1 is 0.1, 3 scales 2 are 0, 4 and 8 mass scale 1 is 0, 5 and 9 sensor, else reject. Other pairs: accept |
| `custom_update i` | from now on `CustomUpdate` of body i before each step. For a body that is removed |

A soft body is added active, in layer 1. Options of `soft_body`; the rest has the defaults of `SoftBodyCreationSettings`: `rotation x y z w`, `keep_rotation` (`mMakeRotationIdentity` false), `iterations n`, `pressure p`, `friction f`, `restitution f`, `damping f`, `gravity_factor f`, `vertex_radius r`, `fixed_position` (`mUpdatePosition` false), `no_sleep`, `double_sided`, `skinned max back_distance back_radius` (all vertices on one joint), `skin_free k` (after `skinned`: the vertices with index % k = 0 get no skin constraint), `volume_compliance c`.

`i` is the number of the body in the order of `add` and `soft_body`, from 0. It is also the user data. A body that did not fit has a number too.

| Shape | Meaning |
|---|---|
| `sphere radius`, `box hx hy hz convex_radius` | |
| `capsule half_height radius`, `tapered_capsule half_height top_radius bottom_radius` | the height is without the half spheres |
| `cylinder half_height radius convex_radius`, `tapered_cylinder half_height top_radius bottom_radius convex_radius` | |
| `hull convex_radius n x y z ...` | convex hull of n points; `convex_radius` is the largest one it can get |
| `mesh_grid n size height` | mesh of n * n squares around the origin, each with 2 triangles and `size` wide. Vertex (x, z) has the height `height * ((3 * x + z * z) % 5) / 4`. Only for static bodies |
| `height_field n size height block_size bits_per_sample` | n * n samples with the same heights. Only for static bodies |
| `plane nx ny nz c half_extent` | half space below the plane with this normal and constant. Only for static bodies |
| `compound static n children`, `compound mutable n children` | each child is `x y z qx qy qz qw shape`; its user data is its number from 0 |
| `scaled sx sy sz shape`, `rotated_translated x y z qx qy qz qw shape`, `offset_center_of_mass x y z shape` | |

Options of `add`; the rest has the defaults of `BodyCreationSettings`:

- `rotation x y z w`, `velocity x y z`, `angular_velocity x y z`, `friction f`, `restitution f`, `damping linear angular`, `gravity_factor f`, `dofs bits`
- `sensor`, `linear_cast` (motion quality), `no_sleep`, `asleep` (added without activation; static bodies always are)
- `grid nx ny nz dx dy dz`: one body at `position + (dx, dy, dz) * (ix, iy, iz)`, calculated in `Real`, for each ix, iy, iz; iz changes first

Constraints have numbers `c` in the order of creation. `class` is a value of `EConstraintSubType`, such as `SixDOF`. `axis` is 0 to 5 for `SixDOF`, 0 (twist, X) to 2 for `SwingTwist`, and 0 for the others.

The attributes are names and values as in an ObjectStream file, with the defaults of the settings: `constraint Hinge 0 1 mPoint1 0 1 0 mPoint2 0 1 0 mLimitsMin -1`. Enums are numbers: `mSpace 0` is `LocalToBodyCOM`. An array starts with its length, and springs and motors are all their values: `mMaxFriction 6 0 0 0 1 1 1`, `mMotorSettings 0 2 1 -10 10 -10 10`. For a `Path` the words of the path come first, `looping n` and `n` points with position, tangent and normal, see `oracle/src/PathScene.h`.
