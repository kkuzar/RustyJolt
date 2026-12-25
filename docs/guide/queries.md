# Queries

After this page you can ask the world questions: what a ray hits, what a moving shape hits, what is in a region, and which layers and bodies count.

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
let shape = SphereShape::new(0.5, None)?;
let position = RVec3::new(0.0, 2.0, 0.0);
let ball = BodyCreationSettings::new(shape, position, Quat::identity(), EMotionType::Static, NON_MOVING);
let ball = bodies.create_and_add_body(&ball, EActivation::DontActivate)?;

// From 10 m above the floor, 20 m down. The direction has the length of the ray.
let ray = RRayCast { origin: RVec3::new(0.0, 10.0, 0.0), direction: Vec3::new(0.0, -20.0, 0.0) };
let hit = system.get_narrow_phase_query().cast_ray(&ray, 1.0, &(), &(), &()).expect("the ball is there");
assert_eq!(hit.body_id, ball);

let point = ray.get_point_on_ray(hit.fraction);
assert!((point[1] - 2.5).abs() < 0.001);

// The normal needs the body
let lock = system.get_body_lock_interface().read(hit.body_id).expect("nobody removed it");
let normal = lock.body().get_world_space_surface_normal(hit.sub_shape_id2, point);
assert!(normal[1] > 0.999);
# Ok(())
# }
```

The three `&()` are filters that select everything.

## Which query

[`PhysicsSystem::get_narrow_phase_query`](../api/rustyjolt_physics/struct.PhysicsSystem.html#method.get_narrow_phase_query) gives a [`NarrowPhaseQuery`](../api/rustyjolt_physics/struct.NarrowPhaseQuery.html). It tests the exact shapes:

| Function | Answers | Example |
|---|---|---|
| [`NarrowPhaseQuery::cast_ray`](../api/rustyjolt_physics/struct.NarrowPhaseQuery.html#method.cast_ray) | The first hit of a ray | A shot, a mouse click |
| [`NarrowPhaseQuery::cast_ray_all`](../api/rustyjolt_physics/struct.NarrowPhaseQuery.html#method.cast_ray_all) | All hits of a ray | A shot through several walls |
| [`NarrowPhaseQuery::cast_shape`](../api/rustyjolt_physics/struct.NarrowPhaseQuery.html#method.cast_shape) | What a shape hits when it moves along a line | A camera that must not go into a wall |
| [`NarrowPhaseQuery::collide_shape`](../api/rustyjolt_physics/struct.NarrowPhaseQuery.html#method.collide_shape) | What a shape touches at one place | Is there room to spawn a car? |
| [`NarrowPhaseQuery::collide_point`](../api/rustyjolt_physics/struct.NarrowPhaseQuery.html#method.collide_point) | What contains a point | Is this point in the water? |

[`PhysicsSystem::get_broad_phase_query`](../api/rustyjolt_physics/struct.PhysicsSystem.html#method.get_broad_phase_query) gives a [`BroadPhaseQuery`](../api/rustyjolt_physics/trait.BroadPhaseQuery.html). It tests only the bounding boxes. It is faster and less exact: use it to find the bodies near an explosion.

A query sees a body as soon as it is added. It needs no `update`.

## Collectors

All functions but `cast_ray` give their hits to a collector:

| Collector | Keeps |
|---|---|
| [`AllHitCollisionCollector`](../api/rustyjolt_physics/struct.AllHitCollisionCollector.html) | All hits. Call `sort` to put the best one first |
| [`ClosestHitCollisionCollector`](../api/rustyjolt_physics/struct.ClosestHitCollisionCollector.html) | The best hit |
| [`ClosestHitPerBodyCollisionCollector`](../api/rustyjolt_physics/struct.ClosestHitPerBodyCollisionCollector.html) | The best hit of each body |
| [`AnyHitCollisionCollector`](../api/rustyjolt_physics/struct.AnyHitCollisionCollector.html) | One hit, and then it stops the query. The fastest way to ask "is there anything?" |

The best hit is the nearest one for a cast, and the deepest one for an overlap.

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
let shape = Shape::from(BoxShape::new(Vec3::replicate(0.5), DEFAULT_CONVEX_RADIUS, None)?);
for x in [2.0, 4.0, 6.0] {
    let position = RVec3::new(x, 1.0, 0.0);
    let wall =
        BodyCreationSettings::new(shape.clone(), position, Quat::identity(), EMotionType::Static, NON_MOVING);
    bodies.create_and_add_body(&wall, EActivation::DontActivate)?;
}

let query = system.get_narrow_phase_query();
let ray = RRayCast { origin: RVec3::new(0.0, 1.0, 0.0), direction: Vec3::new(10.0, 0.0, 0.0) };
let mut hits = AllHitCollisionCollector::default();
query.cast_ray_all(&ray, &RayCastSettings::default(), &mut hits, &(), &(), &(), ShapeFilterArg::default());
hits.sort();
let distances: Vec<f32> = hits.hits.iter().map(|hit| 10.0 * hit.fraction).collect();
assert_eq!(distances.len(), 3);
assert!((distances[0] - 1.5).abs() < 0.001 && (distances[2] - 5.5).abs() < 0.001);
# Ok(())
# }
```

You can also write your own: implement [`CollisionCollector`](../api/rustyjolt_physics/trait.CollisionCollector.html). Its function `add_hit` gets each hit, and `force_early_out` stops the query.

## Moving a shape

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
use rustyjolt::math::RMat44;

// A sphere of 0.3 m around the camera goes 10 m down
let shape = Shape::from(SphereShape::new(0.3, None)?);
let start = RMat44::translation(RVec3::new(0.0, 5.0, 0.0));
let direction = Vec3::new(0.0, -10.0, 0.0);
let cast = RShapeCast::from_world_transform(&shape, Vec3::one(), start, direction);

let mut closest = ClosestHitCollisionCollector::default();
let base_offset = RVec3::zero();
system.get_narrow_phase_query().cast_shape(
    &cast,
    &ShapeCastSettings::default(),
    base_offset,
    &mut closest,
    &(),
    &(),
    &(),
    ShapeFilterArg::default(),
);
let hit = closest.hit.expect("the floor is there");
assert_eq!(hit.base.body_id2, floor);
let distance = 10.0 * hit.fraction;
assert!((distance - 4.7).abs() < 0.01); // The sphere stops 0.3 m above the floor
# Ok(())
# }
```

- The contact points of the result are relative to `base_offset`. Near the origin, use zero. Far away, use the start of the cast: then the numbers are small and exact.
- The direction has the length of the way. `fraction` is 0 at the start and 1 at the end.
- The shape that moves cannot be a mesh.

## Overlap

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
use rustyjolt::math::RMat44;

let is_free = |position: RVec3| -> Result<bool, ShapeError> {
    let shape = Shape::from(BoxShape::new(Vec3::new(1.0, 0.7, 2.0), DEFAULT_CONVEX_RADIUS, None)?);
    let mut any = AnyHitCollisionCollector::default();
    system.get_narrow_phase_query().collide_shape(
        &shape,
        Vec3::one(), // The scale
        RMat44::translation(position), // The transform of the center of mass
        &CollideShapeSettings::default(),
        position, // The base offset
        &mut any,
        &(),
        &(),
        &(),
        ShapeFilterArg::default(),
    );
    Ok(!any.had_hit())
};
assert!(is_free(RVec3::new(0.0, 1.0, 0.0))?);
assert!(!is_free(RVec3::new(0.0, 0.5, 0.0))?); // In the floor
# Ok(())
# }
```

`collide_shape` takes the transform of the center of mass. For a sphere, a box or a capsule this is the same as the position. For other shapes add [`Shape::get_center_of_mass`](../api/rustyjolt_physics/enum.Shape.html#method.get_center_of_mass), turned by the rotation.

With [`CollideShapeSettings::max_separation_distance`](../api/rustyjolt_physics/struct.CollideShapeSettings.html#structfield.max_separation_distance) the query also finds what is near. Then `penetration_depth` is negative: it is minus the distance.

## Filters

From the fastest to the slowest:

| Filter | Selects | Ready to use |
|---|---|---|
| [`BroadPhaseLayerFilter`](../api/rustyjolt_physics/trait.BroadPhaseLayerFilter.html) | Search trees | [`SpecifiedBroadPhaseLayerFilter`](../api/rustyjolt_physics/struct.SpecifiedBroadPhaseLayerFilter.html) |
| [`ObjectLayerFilter`](../api/rustyjolt_physics/trait.ObjectLayerFilter.html) | Object layers | [`SpecifiedObjectLayerFilter`](../api/rustyjolt_physics/struct.SpecifiedObjectLayerFilter.html) |
| [`BodyFilter`](../api/rustyjolt_physics/trait.BodyFilter.html) | Bodies | [`IgnoreSingleBodyFilter`](../api/rustyjolt_physics/struct.IgnoreSingleBodyFilter.html), [`IgnoreMultipleBodiesFilter`](../api/rustyjolt_physics/struct.IgnoreMultipleBodiesFilter.html) |
| [`ShapeFilter`](../api/rustyjolt_physics/trait.ShapeFilter.html) | Parts of shapes | |

To use the rules of the simulation for a layer, take [`PhysicsSystem::get_default_broad_phase_layer_filter`](../api/rustyjolt_physics/struct.PhysicsSystem.html#method.get_default_broad_phase_layer_filter) and [`PhysicsSystem::get_default_layer_filter`](../api/rustyjolt_physics/struct.PhysicsSystem.html#method.get_default_layer_filter).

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
let shape = SphereShape::new(0.5, None)?;
let position = RVec3::new(0.0, 5.0, 0.0);
let player = BodyCreationSettings::new(shape, position, Quat::identity(), EMotionType::Dynamic, MOVING);
let player = bodies.create_and_add_body(&player, EActivation::Activate)?;

/// Only bodies with this user data.
struct Team(u64);

impl BodyFilter for Team {
    fn should_collide_locked(&self, body: BodyRef) -> bool {
        body.get_user_data() == self.0
    }
}

let query = system.get_narrow_phase_query();
let ray = RRayCast { origin: position, direction: Vec3::new(0.0, -20.0, 0.0) };
// The ray starts in the player, so without a filter it hits the player
assert_eq!(query.cast_ray(&ray, 1.0, &(), &(), &()).unwrap().body_id, player);
let not_me = IgnoreSingleBodyFilter(player);
assert_eq!(query.cast_ray(&ray, 1.0, &(), &(), &not_me).unwrap().body_id, floor);
let only_static = SpecifiedObjectLayerFilter(NON_MOVING);
assert_eq!(query.cast_ray(&ray, 1.0, &(), &only_static, &()).unwrap().body_id, floor);
assert!(query.cast_ray(&ray, 1.0, &(), &(), &Team(3)).is_none());
# Ok(())
# }
```

## Good to know

- Queries find sensors. Leave them out with an object layer.
- `cast_ray` treats convex shapes as solid: a ray that starts inside has a hit at fraction 0. It also hits the back of triangles. `cast_ray_all` does not, unless you change its [`RayCastSettings`](../api/rustyjolt_physics/struct.RayCastSettings.html).
- `cast_shape` and `collide_shape` ignore the back of triangles. [`ShapeCastSettings`](../api/rustyjolt_physics/struct.ShapeCastSettings.html) and [`CollideShapeSettings`](../api/rustyjolt_physics/struct.CollideShapeSettings.html) can change this.
- `cast_ray` stops early where it can. In rare cases it gives a hit that is a little farther away than the closest one. `cast_ray_all` with a sort finds the closest one.
- Many threads can query at the same time. During a step in another thread, a query waits until the step ends.
- In a callback of a step, use the query of the context: see [Events](events.md#what-is-allowed).
- A thread that holds a body lock cannot start a query: it panics.

## More

- API: [`NarrowPhaseQuery`](../api/rustyjolt_physics/struct.NarrowPhaseQuery.html), [`BroadPhaseQuery`](../api/rustyjolt_physics/trait.BroadPhaseQuery.html), [`CollisionCollector`](../api/rustyjolt_physics/trait.CollisionCollector.html), [`RayCastResult`](../api/rustyjolt_physics/struct.RayCastResult.html), [`ShapeCastResult`](../api/rustyjolt_physics/struct.ShapeCastResult.html), [`CollideShapeResult`](../api/rustyjolt_physics/struct.CollideShapeResult.html).
- Next: [Constraints](constraints.md)
