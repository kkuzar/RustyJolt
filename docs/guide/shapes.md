# Shapes

After this page you can choose the right shape for a body, combine shapes, load a level as a triangle mesh, make terrain, and set materials and mass.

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
let shape = CapsuleShape::new(0.6, 0.3, None)?; // Half height of the cylinder, radius
let position = RVec3::new(0.0, 2.0, 0.0);
let settings = BodyCreationSettings::new(shape, position, Quat::identity(), EMotionType::Dynamic, MOVING);
let capsule = bodies.create_and_add_body(&settings, EActivation::Activate)?;
step(1.0);
assert!((bodies.get_position(capsule)[1] - 0.9).abs() < 0.05); // It stands
# Ok(())
# }
```

A [`Shape`](../api/rustyjolt_physics/enum.Shape.html) does not change after it is made, except for two types that are described below. Many bodies can share one shape: `clone` gives the same shape again and copies nothing.

## Which shape

| Shape | Use it for | Dynamic body |
|---|---|---|
| [`SphereShape`](../api/rustyjolt_physics/struct.SphereShape.html) | Balls, bullets. The fastest shape | Yes |
| [`BoxShape`](../api/rustyjolt_physics/struct.BoxShape.html) | Crates, walls | Yes |
| [`CapsuleShape`](../api/rustyjolt_physics/struct.CapsuleShape.html) | Characters, limbs | Yes |
| [`TaperedCapsuleShape`](../api/rustyjolt_physics/struct.TaperedCapsuleShape.html) | A capsule with two radii | Yes |
| [`CylinderShape`](../api/rustyjolt_physics/struct.CylinderShape.html) | Barrels, wheels. A capsule is faster and rolls better | Yes |
| [`TaperedCylinderShape`](../api/rustyjolt_physics/struct.TaperedCylinderShape.html) | Cones and cut cones | Yes |
| [`ConvexHullShape`](../api/rustyjolt_physics/struct.ConvexHullShape.html) | Any body without hollows: rocks, props. At most 256 corners | Yes |
| [`StaticCompoundShape`](../api/rustyjolt_physics/struct.StaticCompoundShape.html) | Several shapes in one that never change: tables, tools | If its parts can |
| [`MutableCompoundShape`](../api/rustyjolt_physics/struct.MutableCompoundShape.html) | Several shapes that you add, move and remove later | If its parts can |
| [`MeshShape`](../api/rustyjolt_physics/struct.MeshShape.html) | Triangles: levels, buildings | No, see below |
| [`HeightFieldShape`](../api/rustyjolt_physics/struct.HeightFieldShape.html) | Terrain on a grid. Smaller and faster than a mesh | No |
| [`PlaneShape`](../api/rustyjolt_physics/struct.PlaneShape.html) | A flat floor without an end | No |
| [`TriangleShape`](../api/rustyjolt_physics/struct.TriangleShape.html) | One triangle, for queries | No |
| [`EmptyShape`](../api/rustyjolt_physics/struct.EmptyShape.html) | A body that collides with nothing, for example an anchor for constraints | With a given mass |
| [`ScaledShape`](../api/rustyjolt_physics/struct.ScaledShape.html), [`RotatedTranslatedShape`](../api/rustyjolt_physics/struct.RotatedTranslatedShape.html), [`OffsetCenterOfMassShape`](../api/rustyjolt_physics/struct.OffsetCenterOfMassShape.html) | Another shape with a change | As the inner shape |

- Capsules, cylinders and tapered shapes are along Y.
- Use simple shapes. A sphere, box or capsule is faster and more stable than a hull, and a hull is much better than a mesh.
- Very different sizes in contact, or a very long and thin body, make the simulation less stable.

Most shapes have `new`. All others have settings, for example [`ConvexHullShapeSettings`](../api/rustyjolt_physics/struct.ConvexHullShapeSettings.html), and the function `from_settings` or [`ShapeSettings::create`](../api/rustyjolt_physics/trait.ShapeSettings.html#tymethod.create). A wrong value gives a [`ShapeError`](../api/rustyjolt_physics/struct.ShapeError.html).

### Convex radius

Boxes, cylinders and hulls have a convex radius. The engine makes the shape smaller by this radius and then adds it as a round skin. The size stays the same, only the corners get a little round. This makes collisions faster. [`DEFAULT_CONVEX_RADIUS`](../api/rustyjolt_physics/constant.DEFAULT_CONVEX_RADIUS.html) is 0.05 m, and a half edge must not be smaller than the radius. For a thin box use a smaller radius, or 0.

## Convex hull

```rust
use rustyjolt::math::Vec3;
use rustyjolt::physics::*;

// A pyramid. The points can have any order, and points inside do not matter.
let points = vec![
    Vec3::new(-1.0, 0.0, -1.0),
    Vec3::new(1.0, 0.0, -1.0),
    Vec3::new(1.0, 0.0, 1.0),
    Vec3::new(-1.0, 0.0, 1.0),
    Vec3::new(0.0, 2.0, 0.0),
];
let settings = ConvexHullShapeSettings::new(points, DEFAULT_CONVEX_RADIUS, None);
let hull = ConvexHullShape::from_settings(&settings)?;
assert_eq!((hull.get_num_points(), hull.get_num_faces()), (5, 5));

// A shape moves around its center of mass, here at a quarter of the height
let center = Shape::from(hull).get_center_of_mass();
assert!((center[1] - 0.5).abs() < 0.01);
# Ok::<(), ShapeError>(())
```

## Compound

A dynamic body with a hollow, such as a table, is a compound of convex shapes:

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
let top = Shape::from(BoxShape::new(Vec3::new(1.0, 0.05, 0.6), DEFAULT_CONVEX_RADIUS, None)?);
let leg = Shape::from(BoxShape::new(Vec3::new(0.05, 0.4, 0.05), DEFAULT_CONVEX_RADIUS, None)?);

let mut table = StaticCompoundShapeSettings::default();
table.base.add_shape(Vec3::new(0.0, 0.85, 0.0), Quat::identity(), top, 0);
for (i, (x, z)) in [(0.9, 0.5), (-0.9, 0.5), (0.9, -0.5), (-0.9, -0.5)].into_iter().enumerate() {
    // The last argument is a number for you
    table.base.add_shape(Vec3::new(x, 0.4, z), Quat::identity(), leg.clone(), 1 + i as u32);
}
let table = StaticCompoundShape::from_settings(&table)?;
assert_eq!(table.get_sub_shapes().len(), 5);

let start = RVec3::new(0.0, 0.5, 0.0);
let settings = BodyCreationSettings::new(table, start, Quat::identity(), EMotionType::Dynamic, MOVING);
let table = bodies.create_and_add_body(&settings, EActivation::Activate)?;
step(2.0);
assert!(bodies.get_position(table)[1].abs() < 0.05); // Its origin is at the end of the legs
# Ok(())
# }
```

- `from_settings` of the static compound needs at least 2 children. [`ShapeSettings::create`](../api/rustyjolt_physics/trait.ShapeSettings.html#tymethod.create) also takes one child.
- A query or a contact names the part with a [`SubShapeID`](../api/rustyjolt_physics/struct.SubShapeID.html). [`StaticCompoundShape::get_sub_shape_index_from_id`](../api/rustyjolt_physics/struct.StaticCompoundShape.html#method.get_sub_shape_index_from_id) gives the number of the child.
- To change the parts later, use a [`MutableCompoundShape`](../api/rustyjolt_physics/struct.MutableCompoundShape.html). After a change, call [`BodyInterface::notify_shape_changed`](../api/rustyjolt_physics/struct.BodyInterface.html#method.notify_shape_changed) with the center of mass that the shape had before. Do not change it while a step runs.

## Triangle mesh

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
use rustyjolt::geometry::IndexedTriangle;
use rustyjolt::math::Float3;

// A square of 20 m x 20 m at height 1
let vertices = vec![
    Float3::new(-10.0, 1.0, -10.0),
    Float3::new(-10.0, 1.0, 10.0),
    Float3::new(10.0, 1.0, 10.0),
    Float3::new(10.0, 1.0, -10.0),
];
// Counter clockwise when you look at the front, here from above. The last two: material and user data.
let triangles = vec![IndexedTriangle::new(0, 1, 2, 0, 0), IndexedTriangle::new(0, 2, 3, 0, 0)];
let mesh = MeshShape::from_settings(&MeshShapeSettings::from_indexed(vertices, triangles, vec![]))?;
let level = BodyCreationSettings::new(mesh, RVec3::zero(), Quat::identity(), EMotionType::Static, NON_MOVING);
bodies.create_and_add_body(&level, EActivation::DontActivate)?;

let shape = SphereShape::new(0.5, None)?;
let position = RVec3::new(1.0, 4.0, 0.0);
let ball = BodyCreationSettings::new(shape, position, Quat::identity(), EMotionType::Dynamic, MOVING);
let ball = bodies.create_and_add_body(&ball, EActivation::Activate)?;
step(3.0);
assert!((bodies.get_position(ball)[1] - 1.5).abs() < 0.05);
# Ok(())
# }
```

- A mesh has only a surface. A body that starts below it stays below it.
- Only the front of a triangle collides in a simulation. If bodies fall through a level, look at the order of the vertices first.
- A mesh, a height field and a plane do not collide with each other. So a dynamic body with a mesh falls through a level that is a mesh. Use a hull or a compound of hulls for it.
- A mesh has no mass. A dynamic or kinematic body with a mesh needs `MassAndInertiaProvided`, see [Mass](#mass), or `create_body` returns an error.
- To make a large mesh takes time. Save the finished shape: see [Saving](saving.md#shapes).
- Bodies that slide over a mesh can hit the edges between triangles. For such a body set `enhanced_internal_edge_removal`. It costs time.

## Height field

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
// 64 x 64 heights, 1 m apart: a hill in the middle of a plain
const N: u32 = 64;
let mut heights = vec![2.0; (N * N) as usize];
for z in 28..36 {
    for x in 28..36 {
        heights[(z * N + x) as usize] = 5.0;
    }
}
heights[0] = HeightFieldShape::NO_COLLISION_VALUE; // A hole

let offset = Vec3::new(-32.0, 0.0, -32.0); // The place of the first height
let settings = HeightFieldShapeSettings::new(heights, offset, Vec3::one(), N, vec![], vec![]);
let terrain = HeightFieldShape::from_settings(&settings)?;

let (point, _) = terrain.project_onto_surface(Vec3::new(0.5, 0.0, 0.5)).unwrap();
assert!((point[1] - 5.0).abs() < 0.05);
assert!(terrain.project_onto_surface(Vec3::new(-31.9, 0.0, -31.9)).is_none());

let ground = BodyCreationSettings::new(terrain, RVec3::zero(), Quat::identity(), EMotionType::Static, NON_MOVING);
bodies.create_and_add_body(&ground, EActivation::DontActivate)?;
# Ok(())
# }
```

- The number of samples in a row, divided by `block_size` (2 by default), must be at least 2. A power of 2 is best.
- The heights are stored with few bits. [`HeightFieldShapeSettings::bits_per_sample`](../api/rustyjolt_physics/struct.HeightFieldShapeSettings.html#structfield.bits_per_sample) sets how many, 8 by default. [`HeightFieldShapeSettings::calculate_bits_per_sample_for_error`](../api/rustyjolt_physics/struct.HeightFieldShapeSettings.html#method.calculate_bits_per_sample_for_error) finds the number for an error that you accept.
- [`HeightFieldShape::set_heights`](../api/rustyjolt_physics/struct.HeightFieldShape.html#method.set_heights) changes the terrain later. To make room for new heights, set `min_height_value` and `max_height_value` before you make the shape. After a change, wake the bodies there. Do not change it while a step runs.

## Moving, scaling and the center of mass

```rust
use rustyjolt::math::{Quat, Vec3};
use rustyjolt::physics::*;

let unit_box = Shape::from(BoxShape::new(Vec3::replicate(0.5), DEFAULT_CONVEX_RADIUS, None)?);

// Twice as long
let long = ScaledShape::new(unit_box.clone(), Vec3::new(2.0, 1.0, 1.0))?;
assert!((Shape::from(long).get_volume() - 2.0).abs() < 0.001);

// The origin at the bottom, which is useful for things that stand on the ground
let standing = RotatedTranslatedShape::new(Vec3::new(0.0, 0.5, 0.0), Quat::identity(), unit_box.clone())?;
let standing = Shape::from(standing);
let bottom = standing.get_center_of_mass() + standing.get_local_bounds().min; // Bounds are around the center of mass
assert!(bottom[1].abs() < 0.001);

// A low center of mass: the body does not fall over easily
let stable = OffsetCenterOfMassShape::new(unit_box, Vec3::new(0.0, -0.4, 0.0))?;
assert_eq!(Shape::from(stable).get_center_of_mass()[1], -0.4);

// A sphere cannot be an ellipsoid
let sphere = Shape::from(SphereShape::new(1.0, None)?);
assert!(!sphere.is_valid_scale(Vec3::new(2.0, 1.0, 1.0)));
# Ok::<(), ShapeError>(())
```

[`Shape::is_valid_scale`](../api/rustyjolt_physics/enum.Shape.html#method.is_valid_scale) tells you if a shape can have a scale. [`Shape::make_scale_valid`](../api/rustyjolt_physics/enum.Shape.html#method.make_scale_valid) gives the closest scale that works. Spheres and capsules need the same scale in all directions, and cylinders the same in X and Z. A negative scale makes a mirror image.

## Materials

A material is an object that you give to a shape, or to each triangle of a mesh. The engine only stores it. Use it for sounds, footprints or effects. It does not change the friction: for that, see [`PhysicsSystem::set_combine_friction`](../api/rustyjolt_physics/struct.PhysicsSystem.html#method.set_combine_friction) or [Events](events.md).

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
use rustyjolt::math::Color;

let ice: PhysicsMaterialRef = Arc::new(PhysicsMaterialSimple { debug_name: "Ice".into(), debug_color: Color::BLUE });
let shape = BoxShape::new(Vec3::replicate(1.0), DEFAULT_CONVEX_RADIUS, Some(ice))?;
let position = RVec3::new(0.0, 1.0, 0.0);
let block = BodyCreationSettings::new(shape, position, Quat::identity(), EMotionType::Static, NON_MOVING);
let block = bodies.create_and_add_body(&block, EActivation::DontActivate)?;

// A contact or a query gives the ID of the part. A box has only one part.
let material = bodies.get_material(block, SubShapeID::default());
assert_eq!(material.get_debug_name(), "Ice");
# Ok(())
# }
```

A material of your own can hold your data:

```rust
use rustyjolt::physics::*;
use rustyjolt::stream::{SerializableObject, binary_state, dynamic_cast, rtti};
use std::sync::Arc;

#[derive(Default)]
struct Ground {
    footstep_sound: u32,
}

impl PhysicsMaterial for Ground {}
binary_state!(Ground { footstep_sound });
rtti!(Ground, "Ground": dyn PhysicsMaterial { "footstep_sound": footstep_sound });

let gravel: PhysicsMaterialRef = Arc::new(Ground { footstep_sound: 7 });
let shape = Shape::from(SphereShape::new(1.0, Some(gravel))?);

let material = shape.get_material(SubShapeID::default());
let ground: Arc<Ground> = dynamic_cast(material.as_object()).expect("all our materials have this class");
assert_eq!(ground.footstep_sound, 7);
# Ok::<(), ShapeError>(())
```

The two macros make it possible to save the material with the shape.

## Mass

The mass comes from the volume and the density. The default density is 1000 kg/m³, that of water. There are three ways to change it:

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
// 1. The density of the shape, before it becomes a `Shape`: wood
let mut shape = BoxShape::new(Vec3::replicate(0.5), DEFAULT_CONVEX_RADIUS, None)?;
shape.base.density = 600.0;
let wood = Shape::from(shape);
assert_eq!(wood.get_mass_properties().mass, 600.0);

// 2. The mass of one body. The shape gives the inertia for it.
let position = RVec3::new(0.0, 5.0, 0.0);
let mut settings = BodyCreationSettings::new(wood, position, Quat::identity(), EMotionType::Dynamic, MOVING);
settings.override_mass_properties = EOverrideMassProperties::CalculateInertia;
settings.mass_properties_override.mass = 80.0;
assert_eq!(settings.get_mass_properties()?.mass, 80.0);

// 3. Mass and inertia, for a shape that has none, such as a mesh
settings.override_mass_properties = EOverrideMassProperties::MassAndInertiaProvided;
settings.mass_properties_override = MassProperties::default();
settings.mass_properties_override.set_mass_and_inertia_of_solid_box(Vec3::one(), 500.0);
assert_eq!(settings.get_mass_properties()?.mass, 500.0);
bodies.create_and_add_body(&settings, EActivation::Activate)?;
# Ok(())
# }
```

Do not put a very heavy body on a very light one. The solver then needs more iterations, and the stack is soft.

## More

- API: [`Shape`](../api/rustyjolt_physics/enum.Shape.html), [`ShapeSettings`](../api/rustyjolt_physics/trait.ShapeSettings.html), [`PhysicsMaterial`](../api/rustyjolt_physics/trait.PhysicsMaterial.html), [`MassProperties`](../api/rustyjolt_physics/struct.MassProperties.html), [`EOverrideMassProperties`](../api/rustyjolt_physics/enum.EOverrideMassProperties.html).
- Next: [Queries](queries.md)
