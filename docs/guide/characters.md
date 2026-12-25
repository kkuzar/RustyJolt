# Characters

After this page you have a character that walks, jumps, climbs stairs, pushes bodies and rides on platforms.

There are two types:

| Type | What it is | Use it for |
|---|---|---|
| [`CharacterVirtual`](../api/rustyjolt_physics/struct.CharacterVirtual.html) | Not a body. It moves through the world with shape casts, when you call its update | Players. You have full control |
| [`Character`](../api/rustyjolt_physics/struct.Character.html) | A dynamic body that cannot turn over, with a test for the ground | Many simple characters that other bodies must see and push |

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
const STEP: f32 = 1.0 / 60.0;

// A stair of 0.3 m in front of the character
let shape = BoxShape::new(Vec3::new(5.0, 0.15, 5.0), DEFAULT_CONVEX_RADIUS, None)?;
let position = RVec3::new(0.0, 0.15, 8.0);
let stair = BodyCreationSettings::new(shape, position, Quat::identity(), EMotionType::Static, NON_MOVING);
bodies.create_and_add_body(&stair, EActivation::DontActivate)?;

// A capsule of 1.95 m. Move it up, so that the position of the character is at its feet.
let capsule = CapsuleShape::new(0.675, 0.3, None)?;
let standing = RotatedTranslatedShape::new(Vec3::new(0.0, 0.975, 0.0), Quat::identity(), capsule.into())?;
let settings = CharacterVirtualSettings {
    base: CharacterBaseSettings { shape: Some(standing.into()), ..Default::default() },
    ..Default::default()
};
let mut character = CharacterVirtual::new(&settings, RVec3::zero(), Quat::identity(), 0, &system)?;

let gravity = system.get_gravity();
let mut highest = 0.0_f32;
for i in 0..240 {
    let wish = Vec3::new(0.0, 0.0, 2.0); // From the input: 2 m/s forward
    let jump = i == 180;

    // The engine moves the character, but you decide its velocity
    character.update_ground_velocity(&system);
    let falling = character.get_linear_velocity()[1];
    let ground = character.get_ground_velocity();
    // Not faster up than the ground: right after a jump it still touches the ground
    let is_on_ground = character.get_ground_state() == EGroundState::OnGround && falling - ground[1] < 0.1;
    let mut velocity = if is_on_ground {
        // The velocity of the ground makes it ride on platforms
        let up = if jump { 4.0 } else { 0.0 };
        ground + Vec3::new(0.0, up, 0.0)
    } else {
        Vec3::new(0.0, falling, 0.0)
    };
    velocity += gravity * STEP + wish;
    character.set_linear_velocity(velocity);

    // Moves it, walks up stairs, and holds it on the floor when it goes down
    let (update, filters) = (ExtendedUpdateSettings::default(), CharacterFilters::default());
    character.extended_update(&system, STEP, gravity, &update, &filters);
    system.update(STEP, 1, &jobs);
    highest = highest.max(character.get_position()[1] as f32);
}
assert!(character.get_position()[2] > 7.0); // It walked forward and up the stair
assert!(highest > 0.9 && highest < 1.2); // 0.3 m of the stair and 0.8 m of the jump
character.destroy(&system);
# Ok(())
# }
```

The virtual character is not part of the world: `update` does not move it, and [`PhysicsSystem::save_state`](../api/rustyjolt_physics/struct.PhysicsSystem.html#method.save_state) does not save it. When you do not need it any more, call [`CharacterVirtual::destroy`](../api/rustyjolt_physics/struct.CharacterVirtual.html#method.destroy).

## Ground

[`CharacterVirtual::get_ground_state`](../api/rustyjolt_physics/struct.CharacterVirtual.html#method.get_ground_state) says on what it stands:

| [`EGroundState`](../api/rustyjolt_physics/enum.EGroundState.html) | Meaning | What to do |
|---|---|---|
| `OnGround` | It can walk and jump | Take the velocity of the ground |
| `OnSteepGround` | The slope is steeper than `max_slope_angle` | Let it fall, and do not let it walk up |
| `NotSupported` | It touches something that does not hold it | Let it fall |
| `InAir` | It touches nothing | Let it fall |

Always compare the velocity with that of the ground. On a lift that goes up, the character moves up too, but it stands and can jump:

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
const STEP: f32 = 1.0 / 60.0;

// A lift that goes up with 2 m/s. Its top is at 1.1 m.
let shape = BoxShape::new(Vec3::new(2.0, 0.1, 2.0), DEFAULT_CONVEX_RADIUS, None)?;
let position = RVec3::new(0.0, 1.0, 0.0);
let lift = BodyCreationSettings::new(shape, position, Quat::identity(), EMotionType::Kinematic, MOVING);
let lift = bodies.create_and_add_body(&lift, EActivation::Activate)?;
bodies.set_linear_velocity(lift, Vec3::new(0.0, 2.0, 0.0));

# let capsule = CapsuleShape::new(0.675, 0.3, None)?;
# let shape = RotatedTranslatedShape::new(Vec3::new(0.0, 0.975, 0.0), Quat::identity(), capsule.into())?;
# let settings = CharacterVirtualSettings {
#     base: CharacterBaseSettings { shape: Some(shape.into()), ..Default::default() },
#     ..Default::default()
# };
let start = RVec3::new(0.0, 1.12, 0.0);
let mut character = CharacterVirtual::new(&settings, start, Quat::identity(), 0, &system)?;
let gravity = system.get_gravity();
let height_above_lift =
    |character: &CharacterVirtual| (character.get_position()[1] - bodies.get_position(lift)[1]) as f32 - 0.1;

let mut highest = 0.0_f32;
for i in 0..120 {
    character.update_ground_velocity(&system);
    let falling = character.get_linear_velocity()[1];
    let ground = character.get_ground_velocity();
    let is_on_ground = character.get_ground_state() == EGroundState::OnGround && falling - ground[1] < 0.1;
    let mut velocity = if is_on_ground {
        let up = if i == 60 { 4.0 } else { 0.0 }; // One jump
        ground + Vec3::new(0.0, up, 0.0)
    } else {
        Vec3::new(0.0, falling, 0.0)
    };
    velocity += gravity * STEP;
    character.set_linear_velocity(velocity);
    let (update, filters) = (ExtendedUpdateSettings::default(), CharacterFilters::default());
    character.extended_update(&system, STEP, gravity, &update, &filters);
    system.update(STEP, 1, &jobs);
    highest = highest.max(height_above_lift(&character));
}
assert!(highest > 0.6 && highest < 1.0); // It jumped from the lift
assert!(height_above_lift(&character).abs() < 0.1); // And stands on it again
character.destroy(&system);
# Ok(())
# }
```

## Settings

The fields of [`CharacterVirtualSettings`](../api/rustyjolt_physics/struct.CharacterVirtualSettings.html). The first three are in `base`.

| Field | Default | Meaning |
|---|---|---|
| `shape` | none, you must set it | A capsule is best |
| `max_slope_angle` | 50° | In radians |
| `supporting_volume` | everything | A plane. Only contacts behind it hold the character, for example only those at its feet |
| `mass` | 70 kg | How hard it presses on bodies below it |
| `max_strength` | 100 N | How hard it pushes other bodies |
| `character_padding` | 0.02 m | The distance that it keeps from walls |
| `penetration_recovery_speed` | 1 | 1 leaves a wall in one update |
| `inner_body_shape`, `inner_body_layer` | none | See below |

[`ExtendedUpdateSettings`](../api/rustyjolt_physics/struct.ExtendedUpdateSettings.html) have the height of a step up (0.4 m) and of the step down that holds it on the floor (0.5 m). A zero vector turns each off. [`CharacterVirtual::update`](../api/rustyjolt_physics/struct.CharacterVirtual.html#method.update) is the version without both.

## Crouching

Change the shape. The function tells you if there is no room:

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
let stand = |half_height: f32| -> Result<Shape, ShapeError> {
    let capsule = CapsuleShape::new(half_height, 0.3, None)?;
    let up = Vec3::new(0.0, half_height + 0.3, 0.0);
    Ok(RotatedTranslatedShape::new(up, Quat::identity(), capsule.into())?.into())
};
let (standing, crouching) = (stand(0.6)?, stand(0.2)?);

// A ceiling at 1.5 m
let shape = BoxShape::new(Vec3::new(2.0, 0.1, 2.0), DEFAULT_CONVEX_RADIUS, None)?;
let position = RVec3::new(0.0, 1.6, 0.0);
let ceiling = BodyCreationSettings::new(shape, position, Quat::identity(), EMotionType::Static, NON_MOVING);
bodies.create_and_add_body(&ceiling, EActivation::DontActivate)?;

let settings = CharacterVirtualSettings {
    base: CharacterBaseSettings { shape: Some(crouching.clone()), ..Default::default() },
    inner_body_shape: Some(crouching), // The body that rays see
    inner_body_layer: MOVING,
    ..Default::default()
};
let mut character = CharacterVirtual::new(&settings, RVec3::zero(), Quat::identity(), 0, &system)?;

// It must not be deeper in the ceiling than 5 cm
let has_room = character.set_shape(&system, &standing, 0.05, &CharacterFilters::default());
assert!(!has_room); // The shape did not change

// Beside the ceiling there is room. The inner body has its own shape: change it too.
character.set_position(&system, RVec3::new(4.0, 0.0, 0.0));
if character.set_shape(&system, &standing, 0.05, &CharacterFilters::default()) {
    character.set_inner_body_shape(&system, &standing);
}
let ray = RRayCast { origin: RVec3::new(4.0, 1.5, -2.0), direction: Vec3::new(0.0, 0.0, 4.0) };
let hit = system.get_narrow_phase_query().cast_ray(&ray, 1.0, &(), &(), &());
assert_eq!(hit.expect("it hits the head").body_id, character.get_inner_body_id());
character.destroy(&system);
# Ok(())
# }
```

## Who sees the character

A virtual character is not a body, so rays, sensors and other bodies do not see it.

- Set `inner_body_shape` and `inner_body_layer`. Then a kinematic body follows the character. Rays and sensors find it, and dynamic bodies cannot go through it. [`CharacterVirtual::get_inner_body_id`](../api/rustyjolt_physics/struct.CharacterVirtual.html#method.get_inner_body_id) gives its ID. [`CharacterVirtual::set_shape`](../api/rustyjolt_physics/struct.CharacterVirtual.html#method.set_shape) does not change this body: call [`CharacterVirtual::set_inner_body_shape`](../api/rustyjolt_physics/struct.CharacterVirtual.html#method.set_inner_body_shape) after it.
- Virtual characters do not see each other. Give all of them one [`CharacterVsCharacterCollisionSimple`](../api/rustyjolt_physics/struct.CharacterVsCharacterCollisionSimple.html): `collision.add(character.get_handle().clone())`, then [`CharacterVirtual::set_character_vs_character_collision`](../api/rustyjolt_physics/struct.CharacterVirtual.html#method.set_character_vs_character_collision).
- With [`CharacterFilters`](../api/rustyjolt_physics/struct.CharacterFilters.html) you choose what the character collides with. The default is everything, also bodies in layers that do not collide with players. For the rules of a layer, use [`PhysicsSystem::get_default_broad_phase_layer_filter`](../api/rustyjolt_physics/struct.PhysicsSystem.html#method.get_default_broad_phase_layer_filter) and [`PhysicsSystem::get_default_layer_filter`](../api/rustyjolt_physics/struct.PhysicsSystem.html#method.get_default_layer_filter).
- A [`CharacterContactListener`](../api/rustyjolt_physics/trait.CharacterContactListener.html) gets calls for its contacts and can change them, for example so that the character cannot be pushed.

## The character that is a body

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
let capsule = CapsuleShape::new(0.6, 0.3, None)?;
let shape = RotatedTranslatedShape::new(Vec3::new(0.0, 0.9, 0.0), Quat::identity(), capsule.into())?;
let settings = CharacterSettings {
    base: CharacterBaseSettings { shape: Some(shape.into()), ..Default::default() },
    layer: MOVING,
    ..Default::default()
};
let mut character = Character::new(&settings, RVec3::zero(), Quat::identity(), 0, &system)?;
character.add_to_physics_system(&system, EActivation::Activate)?;

for _ in 0..120 {
    let falling = character.get_linear_velocity(&system)[1];
    character.set_linear_velocity(&system, Vec3::new(1.5, falling, 0.0));
    system.update(1.0 / 60.0, 1, &jobs);
    character.post_simulation(&system, 0.05); // Finds the ground
}
assert_eq!(character.get_ground_state(), EGroundState::OnGround);
let position = character.get_position(&system);
assert!((position[0] - 3.0).abs() < 0.2 && position[1].abs() < 0.05);
character.destroy(&system);
# Ok(())
# }
```

It moves with all other bodies in `update`. It has no code for stairs. Call [`Character::post_simulation`](../api/rustyjolt_physics/struct.Character.html#method.post_simulation) after each update, or the ground state is old.

## More

- API: [`CharacterVirtual`](../api/rustyjolt_physics/struct.CharacterVirtual.html), [`CharacterVirtualSettings`](../api/rustyjolt_physics/struct.CharacterVirtualSettings.html), [`ExtendedUpdateSettings`](../api/rustyjolt_physics/struct.ExtendedUpdateSettings.html), [`Character`](../api/rustyjolt_physics/struct.Character.html), [`CharacterSettings`](../api/rustyjolt_physics/struct.CharacterSettings.html).
- Next: [Vehicles](vehicles.md)
