# Hair

After this page you can simulate strands of hair on a head, and read them to draw them.

Hair is not a body. Each [`Hair`](../api/rustyjolt_physics/hair/struct.Hair.html) has its own update, which runs as compute shaders. The code of the shaders is also in Rust, so it works without a GPU.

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
use rustyjolt::compute::ComputeSystem;
use rustyjolt::compute::cpu::ComputeSystemCPU;
use rustyjolt::math::{Float3, Mat44};
use rustyjolt::physics::hair::*;

// Once for the program
let mut compute = ComputeSystemCPU::default();
hair_register_shaders(&mut compute);
let shaders = HairShaders::new(&compute)?;
let mut queue = compute.create_compute_queue()?;

// Once for each haircut: 10 strands of 0.3 m with 7 vertices
let mut vertices = Vec::new();
let mut strands = Vec::new();
for s in 0..10 {
    let start = vertices.len() as u32;
    for v in 0..7 {
        let position = Float3::new(0.05 * v as f32, 0.0, 0.02 * s as f32);
        vertices.push(SVertex::new(position, if v == 0 { 0.0 } else { 1.0 })); // 0: the root does not move
    }
    strands.push(SStrand::new(start, start + 7, 0)); // The last number is the material
}
let mut groom = HairSettings { materials: vec![Material::default()], ..Default::default() };
groom.materials[0].simulation_strands_fraction = 1.0; // Simulate all of them
groom.init_render_and_simulation_strands(&vertices, &strands)?;
groom.init()?;
let groom = Arc::new(groom).init_compute(&compute)?;

// Once for each head
let mut hair = Hair::new(groom, RVec3::new(0.0, 1.7, 0.0), Quat::identity(), MOVING);
hair.init(&compute)?;

// For each frame
for i in 1..=60 {
    // The hair follows the head: set its place before each update
    let head = RVec3::zero() + Vec3::new(0.0, 1.7, 0.01 * i as f32);
    hair.set_position(head);
    hair.set_rotation(Quat::identity());

    // Only for hair with a scalp: from the space of the joints to that of the hair, and the joints
    let (joint_to_hair, joints) = (Mat44::identity(), None);
    hair.update(1.0 / 60.0, joint_to_hair, joints, &system, &shaders, &compute, &mut *queue)?;
    queue.execute_and_wait()?;
}

// To draw it. The positions are relative to the position and rotation of the hair.
assert!((hair.get_world_transform().get_translation()[2] - 0.6).abs() < 0.001);
hair.read_back_gpu_state(&mut *queue)?;
let positions = hair.get_positions();
assert_eq!(positions.len(), 70);
assert!(positions[6].y < -0.001); // The end of the first strand hangs down a little: the default material is stiff
# Ok(())
# }
```

## The parts

| Type | How many | What it is |
|---|---|---|
| [`ComputeSystem`](../api/rustyjolt_compute/trait.ComputeSystem.html) | One | Runs the shaders. [`ComputeSystemCPU`](../api/rustyjolt_compute/cpu/struct.ComputeSystemCPU.html) needs no GPU |
| [`HairShaders`](../api/rustyjolt_physics/hair/shaders/struct.HairShaders.html) | One | The shaders |
| [`HairSettings`](../api/rustyjolt_physics/hair/struct.HairSettings.html) | One for each haircut | The strands, the [`Material`](../api/rustyjolt_physics/hair/struct.Material.html) and the scalp. `init` and `init_compute` prepare them |
| [`Hair`](../api/rustyjolt_physics/hair/struct.Hair.html) | One for each head | The state |

## Strands

- A strand has 2 to 255 vertices. The first vertex is the root, with an inverse mass of 0.
- [`HairSettings::init_render_and_simulation_strands`](../api/rustyjolt_physics/hair/struct.HairSettings.html#method.init_render_and_simulation_strands) takes the strands of your model. It simulates only a part of them (`simulation_strands_fraction` of the material) and lets the others follow. This is what makes many strands possible.
- If you want to choose yourself, fill `sim_vertices`, `sim_strands`, `render_vertices` and `render_strands`.
- To move the hair with a head that is rigid, call [`Hair::set_position`](../api/rustyjolt_physics/hair/struct.Hair.html#method.set_position) and [`Hair::set_rotation`](../api/rustyjolt_physics/hair/struct.Hair.html#method.set_rotation) before each update.
- With `scalp_vertices`, `scalp_triangles` and the skin weights, the roots also follow a skin that is animated. Then give `update` the matrices of the joints, and `joint_to_hair`. This matrix goes from the space of the joints (the model) to the space of the hair. Without a scalp the engine ignores both.
- When the head jumps to another place, call [`Hair::on_teleported`](../api/rustyjolt_physics/hair/struct.Hair.html#method.on_teleported). Otherwise the hair flies after it.

## Limits

- Hair collides only with convex hulls, also those in a compound. It does not see spheres, boxes, capsules or meshes. Give the head and the shoulders a body with hulls.
- Hair does not push bodies.
- The solver makes 360 iterations in each second. That is a lot of work for the CPU implementation.
- A time step longer than `max_delta_time` makes the hair slower than the time.

## On a GPU

The crate `rustyjolt-compute-wgpu` in the same repository implements `ComputeSystem` with `wgpu`. Add it to your project with the same tag:

```sh
cargo add rustyjolt-compute-wgpu --git https://github.com/kkuzar/RustyJolt --tag v0.1.0
```

Only the first lines change. This system already has the shaders of the hair, so leave out `hair_register_shaders`, which takes only a `ComputeSystemCPU`:

```rust,ignore
use rustyjolt_compute_wgpu::{ComputeSystemWGPU, wgpu};

let compute = ComputeSystemWGPU::create(wgpu::Backends::PRIMARY)?;
let shaders = HairShaders::new(&compute)?;
let mut queue = compute.create_compute_queue()?;
```

The results of a GPU are not equal bit for bit to those of the CPU.

## More

- API: [`Hair`](../api/rustyjolt_physics/hair/struct.Hair.html), [`HairSettings`](../api/rustyjolt_physics/hair/struct.HairSettings.html), [`Material`](../api/rustyjolt_physics/hair/struct.Material.html), [`ComputeSystem`](../api/rustyjolt_compute/trait.ComputeSystem.html).
- Next: [Saving](saving.md)
