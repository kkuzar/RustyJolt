# Ragdolls

After this page you can turn a skeleton into bodies and joints, let it fall, and make it follow an animation.

A ragdoll has one body for each joint of a [`Skeleton`](../api/rustyjolt_physics/struct.Skeleton.html). [`RagdollSettings`](../api/rustyjolt_physics/struct.RagdollSettings.html) describe it once, and you can make many ragdolls from them.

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

// A chain of joints. A real ragdoll has a tree: legs, arms and a head.
let names = ["pelvis", "spine", "head"];
let mut skeleton = Skeleton::default();
let mut settings = RagdollSettings::default();
for (i, name) in names.into_iter().enumerate() {
    skeleton.add_joint_with_parent(name, i as i32 - 1); // -1: no parent

    // The body of the joint, in the neutral pose
    let position = |y: f32| RVec3::zero() + Vec3::new(0.0, y, 0.0);
    let height = 1.0 + 0.5 * i as f32;
    let shape = CapsuleShape::new(0.15, 0.1, None)?;
    let body = BodyCreationSettings::new(shape, position(height), Quat::identity(), EMotionType::Dynamic, MOVING);

    // The joint to the parent is between the two bodies
    let joint = SwingTwistConstraintSettings {
        position1: position(height - 0.25),
        position2: position(height - 0.25),
        twist_axis1: Vec3::axis_y(),
        twist_axis2: Vec3::axis_y(),
        plane_axis1: Vec3::axis_x(),
        plane_axis2: Vec3::axis_x(),
        normal_half_cone_angle: 0.25 * JPH_PI,
        plane_half_cone_angle: 0.25 * JPH_PI,
        swing_motor_settings: MotorSettings::new(ESpringMode::FrequencyAndDamping, 5.0, 1.0),
        twist_motor_settings: MotorSettings::new(ESpringMode::FrequencyAndDamping, 5.0, 1.0),
        ..Default::default()
    };
    settings.parts.push(Part { body, to_parent: (i > 0).then(|| Arc::new(joint) as _) });
}
let skeleton = Arc::new(skeleton);
settings.skeleton = Some(skeleton.clone());
settings.stabilize(); // Changes masses so that the joints are stiffer
settings.disable_parent_child_collisions(None, 0.0);
settings.calculate_body_index_to_constraint_index();
settings.calculate_constraint_index_to_body_idx_pair();
let settings = Arc::new(settings);

// The first number is the group ID: give each ragdoll another one
let mut ragdoll = settings.create_ragdoll(0, 0, &system)?;
ragdoll.add_to_physics_system(&system, EActivation::Activate)?;
ragdoll.add_linear_velocity(&system, Vec3::new(1.0, 0.0, 0.0));
step(5.0);

// It lies on the floor
let positions: Vec<_> = ragdoll.get_body_ids().iter().map(|&id| bodies.get_position(id)).collect();
assert!(positions.iter().all(|position| position[1] > 0.05 && position[1] < 0.5));

// Read the pose, to draw your model
let mut pose = SkeletonPose::default();
pose.set_skeleton(skeleton);
ragdoll.get_pose(&system, &mut pose);
assert_eq!(pose.root_offset, positions[0]);
assert_eq!(pose.joint_matrices.len(), 3);

ragdoll.remove_from_physics_system(&system);
ragdoll.destroy(&system);
# Ok(())
# }
```

## The order of the calls

1. Fill the skeleton. A parent comes before its children.
2. Fill `parts`: one for each joint, in the same order. Only the root has no `to_parent`.
3. `stabilize`: optional. It changes the masses and the inertia, so that light parts do not carry heavy ones. It gives `false` if it cannot.
4. `disable_parent_child_collisions`: a part does not collide with its parent.
5. The two `calculate` functions. The motors need them.
6. [`RagdollSettings::create_ragdoll`](../api/rustyjolt_physics/struct.RagdollSettings.html#method.create_ragdoll), and then [`Ragdoll::add_to_physics_system`](../api/rustyjolt_physics/struct.Ragdoll.html#method.add_to_physics_system).

Other joints, for example between two hands, go into `additional_constraints`.

A dropped [`Ragdoll`](../api/rustyjolt_physics/struct.Ragdoll.html) leaves its bodies in the world. Call [`Ragdoll::remove_from_physics_system`](../api/rustyjolt_physics/struct.Ragdoll.html#method.remove_from_physics_system) and [`Ragdoll::destroy`](../api/rustyjolt_physics/struct.Ragdoll.html#method.destroy).

## Following an animation

| Function | What it does | Use it for |
|---|---|---|
| [`Ragdoll::set_pose`](../api/rustyjolt_physics/struct.Ragdoll.html#method.set_pose) | Moves all bodies at once | The start, for example when an animated figure dies |
| [`Ragdoll::drive_to_pose_using_kinematics`](../api/rustyjolt_physics/struct.Ragdoll.html#method.drive_to_pose_using_kinematics) | Gives each body the velocity to reach the pose after one step | A figure that follows the animation and pushes others. Only kinematic bodies follow it exactly: gravity, contacts and joints also act on dynamic ones |
| [`Ragdoll::drive_to_pose_using_motors`](../api/rustyjolt_physics/struct.Ragdoll.html#method.drive_to_pose_using_motors) | The joints pull towards the pose | A figure that follows, but reacts to hits |

Here the root is held in the air, and motors bend the spine:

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

# let mut skeleton = Skeleton::default();
# let mut settings = RagdollSettings::default();
# for (i, name) in ["pelvis", "spine", "head"].into_iter().enumerate() {
#     skeleton.add_joint_with_parent(name, i as i32 - 1);
#     let position = |y: f32| RVec3::zero() + Vec3::new(0.0, y, 0.0);
#     let height = 1.0 + 0.5 * i as f32;
#     let shape = CapsuleShape::new(0.15, 0.1, None)?;
#     let body = BodyCreationSettings::new(shape, position(height), Quat::identity(), EMotionType::Dynamic, MOVING);
#     let joint = SwingTwistConstraintSettings {
#         position1: position(height - 0.25),
#         position2: position(height - 0.25),
#         twist_axis1: Vec3::axis_y(),
#         twist_axis2: Vec3::axis_y(),
#         plane_axis1: Vec3::axis_x(),
#         plane_axis2: Vec3::axis_x(),
#         normal_half_cone_angle: 0.25 * JPH_PI,
#         plane_half_cone_angle: 0.25 * JPH_PI,
#         swing_motor_settings: MotorSettings::new(ESpringMode::FrequencyAndDamping, 5.0, 1.0),
#         twist_motor_settings: MotorSettings::new(ESpringMode::FrequencyAndDamping, 5.0, 1.0),
#         ..Default::default()
#     };
#     settings.parts.push(Part { body, to_parent: (i > 0).then(|| Arc::new(joint) as _) });
# }
# let skeleton = Arc::new(skeleton);
# settings.skeleton = Some(skeleton.clone());
# settings.disable_parent_child_collisions(None, 0.0);
# settings.calculate_body_index_to_constraint_index();
# settings.calculate_constraint_index_to_body_idx_pair();
# let mut ragdoll = Arc::new(settings).create_ragdoll(0, 0, &system)?;
# ragdoll.add_to_physics_system(&system, EActivation::Activate)?;
// `ragdoll` and `skeleton` are those of the first example
bodies.set_motion_type(ragdoll.get_body_id(0), EMotionType::Kinematic, EActivation::Activate);

// The rotations of the joints, each relative to its parent
let bend = Quat::rotation(Vec3::axis_x(), JPH_PI / 6.0);
let mut target = SkeletonPose::default();
target.set_skeleton(skeleton.clone());
target.joints[1].rotation = bend;
target.calculate_joint_matrices();

ragdoll.activate(&system); // A ragdoll that sleeps does not react to a new pose
ragdoll.drive_to_pose_using_motors(&system, &target);
step(2.0);

let mut pose = SkeletonPose::default();
pose.set_skeleton(skeleton);
ragdoll.get_pose(&system, &mut pose);
pose.calculate_joint_states(); // From the matrices to the rotations
let difference = pose.joints[1].rotation.dot(bend).abs();
assert!(difference > 0.98); // 1 is the same rotation. The weight bends the spine a little more
# ragdoll.remove_from_physics_system(&system);
# ragdoll.destroy(&system);
# Ok(())
# }
```

- For an animation, call the function before each step with the pose of that time. The motors do not wake the bodies: call [`Ragdoll::activate`](../api/rustyjolt_physics/struct.Ragdoll.html#method.activate) first. [`SkeletalAnimation::sample`](../api/rustyjolt_physics/struct.SkeletalAnimation.html#method.sample) makes a pose from keyframes.
- A motor is a spring, so the weight of the parts pulls the figure away from the pose. A higher frequency makes it stiffer.
- The motors work only for swing-twist and hinge joints. How strong they are is in the motor settings of the joint: see [Constraints](constraints.md#motors).
- To let the figure fall, turn the motors off. [`Ragdoll::with_constraint_as`](../api/rustyjolt_physics/struct.Ragdoll.html#method.with_constraint_as) gives you each joint.

## A skeleton with more joints than bodies

An animation often has more joints than the ragdoll, for example fingers. [`SkeletonMapper`](../api/rustyjolt_physics/struct.SkeletonMapper.html) converts the poses in both directions.

## More

- API: [`RagdollSettings`](../api/rustyjolt_physics/struct.RagdollSettings.html), [`Part`](../api/rustyjolt_physics/struct.Part.html), [`Ragdoll`](../api/rustyjolt_physics/struct.Ragdoll.html), [`Skeleton`](../api/rustyjolt_physics/struct.Skeleton.html), [`SkeletonPose`](../api/rustyjolt_physics/struct.SkeletonPose.html), [`SkeletalAnimation`](../api/rustyjolt_physics/struct.SkeletalAnimation.html).
- Next: [Soft bodies](soft-bodies.md)
