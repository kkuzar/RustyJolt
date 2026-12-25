# Soft bodies

After this page you can make cloth, jelly and balloons, pin them, and read the vertices to draw them.

A soft body is made of points with a mass (the vertices) and of constraints between them. Its types are in the module `physics::soft_body`.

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
use rustyjolt::math::Float3;
use rustyjolt::physics::soft_body::*;

// A cloth of 2 m x 2 m with 11 x 11 vertices
const N: u32 = 11;
let mut cloth = SoftBodySharedSettings::default();
for z in 0..N {
    for x in 0..N {
        let position = Float3::new(0.2 * x as f32 - 1.0, 0.0, 0.2 * z as f32 - 1.0);
        // The inverse of the mass: 0 pins the vertex. Here the two corners at the back.
        let is_pinned = z == 0 && (x == 0 || x == N - 1);
        let inv_mass = if is_pinned { 0.0 } else { 1.0 };
        cloth.vertices.push(SoftBodySharedSettingsVertex::new(position, Float3::new(0.0, 0.0, 0.0), inv_mass));
    }
}
for z in 0..N - 1 {
    for x in 0..N - 1 {
        let v = x + z * N;
        cloth.add_face(Face::new(v, v + N, v + N + 1, 0));
        cloth.add_face(Face::new(v, v + N + 1, v + 1, 0));
    }
}
// Springs along the edges. The first three numbers are the compliance: 0 is stiff.
let attributes = VertexAttributes::new(1.0e-5, 1.0e-5, 1.0e-5, ELRAType::None, 1.0);
cloth.create_constraints(&[attributes], EBendType::Distance, 0.1)?;
cloth.optimize()?; // Always the last step

let position = RVec3::new(0.0, 4.0, 0.0);
let settings = SoftBodyCreationSettings::new(Arc::new(cloth), position, Quat::identity(), MOVING);
let cloth = bodies.create_and_add_soft_body(&settings, EActivation::Activate)?;
step(5.0);

// The vertices are relative to the center of mass
let lock = system.get_body_lock_interface().read(cloth).expect("the cloth exists");
let to_world = lock.body().get_center_of_mass_transform();
let state = lock.body().get_soft_body().expect("it is a soft body");
let height = |vertex: usize| (to_world * state.get_vertices()[vertex].position)[1];
assert!((height(0) - 4.0).abs() < 0.001); // The pinned corner
assert!(height((N * N - 1) as usize) < 2.8); // The other side hangs down
# Ok(())
# }
```

The shared settings can be used for many bodies: keep the `Arc`.

## The steps

1. `vertices` and `faces`. The front of a face is counter clockwise. A closed body has its faces outward.
2. [`SoftBodySharedSettings::create_constraints`](../api/rustyjolt_physics/soft_body/struct.SoftBodySharedSettings.html#method.create_constraints) makes springs from the faces. You can also fill the lists of constraints yourself, or do both.
3. [`SoftBodySharedSettings::optimize`](../api/rustyjolt_physics/soft_body/struct.SoftBodySharedSettings.html#method.optimize) puts the constraints into groups that can run at the same time. Without it, `create_and_add_soft_body` gives an error.
4. [`SoftBodyCreationSettings`](../api/rustyjolt_physics/soft_body/struct.SoftBodyCreationSettings.html) and [`BodyInterface::create_and_add_soft_body`](../api/rustyjolt_physics/struct.BodyInterface.html#method.create_and_add_soft_body).

## Constraints

| List | Keeps | Use it for |
|---|---|---|
| `edge_constraints` | The length of an edge | Everything |
| `dihedral_bend_constraints` | The angle between two faces | Cloth that does not fold easily |
| `volume_constraints` | The volume of a tetrahedron | Jelly, foam |
| `lra_constraints` | The largest distance to a pinned vertex | Cloth that must not stretch: `ELRAType` makes them |
| `skinned_constraints` | The distance to a vertex of an animated model | Clothes. See [`SoftBodyMotionProperties::skin_vertices`](../api/rustyjolt_physics/soft_body/struct.SoftBodyMotionProperties.html#method.skin_vertices) |
| `rod_stretch_shear_constraints`, `rod_bend_twist_constraints` | The direction and twist of rods | Ropes, plants, hair |

Compliance is the inverse of stiffness. 0 is as stiff as the number of iterations allows.

## Jelly and balloons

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
use rustyjolt::physics::soft_body::*;

// 5 x 5 x 5 vertices, 0.25 m apart: a cube of 1 m
let cube = Arc::new(SoftBodySharedSettings::create_cube(5, 0.25)?);
let position = RVec3::new(0.0, 2.0, 0.0);
let mut settings = SoftBodyCreationSettings::new(cube, position, Quat::identity(), MOVING);
settings.restitution = 0.0;
settings.vertex_radius = 0.01; // Keeps the surface off the floor, so that it is drawn above it
let jelly = bodies.create_and_add_soft_body(&settings, EActivation::Activate)?;
step(5.0);
let height = bodies.get_center_of_mass_position(jelly)[1];
assert!(height > 0.3 && height < 0.6);
# Ok(())
# }
```

For a balloon or a ball, set `pressure`. The body must have a closed surface. The pressure is n R T of a gas: divided by the volume it gives the force on the surface. So the right value depends on the size, the mass and the number of vertices. Start small and make it larger.

To change it later:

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
use rustyjolt::physics::soft_body::*;

# let cube = Arc::new(SoftBodySharedSettings::create_cube(5, 0.25)?);
# let settings = SoftBodyCreationSettings::new(cube, RVec3::new(0.0, 2.0, 0.0), Quat::identity(), MOVING);
# let jelly = bodies.create_and_add_soft_body(&settings, EActivation::Activate)?;
if let Some(mut lock) = system.get_body_lock_interface().write(jelly) {
    let mut body = lock.body();
    let mut state = body.get_soft_body_mut().expect("it is a soft body");
    state.set_pressure(100.0);
    state.get_vertices_mut()[0].inv_mass = 0.0; // Pins a vertex
}
bodies.activate_body(jelly);
# Ok(())
# }
```

A pinned vertex moves only with its `velocity`. So to move it with your hand or a flag pole, set the velocity in each step.

## Settings

| Field of [`SoftBodyCreationSettings`](../api/rustyjolt_physics/soft_body/struct.SoftBodyCreationSettings.html) | Default | Meaning |
|---|---|---|
| `num_iterations` | 5 | More is stiffer and slower |
| `linear_damping` | 0.1 | |
| `friction`, `restitution` | 0.2, 0 | |
| `pressure` | 0 | See above |
| `vertex_radius` | 0 | The distance to surfaces |
| `update_position` | true | The body follows its vertices. Set it to false for cloth that is fixed to the world |
| `make_rotation_identity` | true | Puts the rotation into the vertices |
| `faces_double_sided` | false | If rays hit both sides |

## Limits

- Only the vertices collide, not the faces. A thin pole can go through between them. Use more vertices, or bigger bodies.
- A soft body does not collide with itself or with another soft body.
- Constraints, such as a hinge, are for rigid bodies. To hold a soft body, pin vertices and move them.
- Contacts of soft bodies go to [`SoftBodyContactListener`](../api/rustyjolt_physics/soft_body/trait.SoftBodyContactListener.html), which you set with [`PhysicsSystem::set_soft_body_contact_listener`](../api/rustyjolt_physics/struct.PhysicsSystem.html#method.set_soft_body_contact_listener), and not to the `ContactListener`.
- [`PhysicsSystem::custom_update_soft_body`](../api/rustyjolt_physics/struct.PhysicsSystem.html#method.custom_update_soft_body) simulates one soft body outside of a step, for example many steps for a new cloth before the player sees it.

Ropes, skinned cloth and more are in the [samples](https://github.com/kkuzar/RustyJolt/tree/v0.1.0/crates/rustyjolt-samples/src/soft_body).

## More

- API: [`SoftBodySharedSettings`](../api/rustyjolt_physics/soft_body/struct.SoftBodySharedSettings.html), [`VertexAttributes`](../api/rustyjolt_physics/soft_body/struct.VertexAttributes.html), [`SoftBodyCreationSettings`](../api/rustyjolt_physics/soft_body/struct.SoftBodyCreationSettings.html), [`SoftBodyMotionProperties`](../api/rustyjolt_physics/soft_body/struct.SoftBodyMotionProperties.html), [`SoftBodyVertex`](../api/rustyjolt_physics/soft_body/struct.SoftBodyVertex.html).
- Next: [Hair](hair.md)
