# Introduction

After this page you know what RustyJolt is, and if it fits your project.

RustyJolt is a physics engine for 3D games and simulations. It is a port of the C++ library [Jolt Physics](https://github.com/jrouwe/JoltPhysics) to Rust. You give it bodies with shapes, and you call `update` for each frame. The engine moves the bodies and finds the collisions. You read the positions and draw them with your own renderer.

This guide needs no knowledge of Jolt. If you know Jolt, read [From Jolt C++ to RustyJolt](migration.md) first.

## The smallest piece

```rust
use rustyjolt::math::Vec3;
use rustyjolt::physics::{BoxShape, DEFAULT_CONVEX_RADIUS, Shape};

// A crate of 1 m x 1 m x 1 m. The size is half of each edge.
let shape = BoxShape::new(Vec3::replicate(0.5), DEFAULT_CONVEX_RADIUS, None)?;
let mass = Shape::from(shape).get_mass_properties().mass;
assert_eq!(mass, 1000.0); // kg: the default density is that of water
# Ok::<(), rustyjolt::physics::ShapeError>(())
```

[Getting started](getting-started.md) makes a complete world.

## What it has

| Part | Page |
|---|---|
| The world, its limits, layers and threads | [The world](world.md) |
| Bodies that move by forces, by your program, or not at all | [Bodies](bodies.md) |
| Spheres, boxes, hulls, triangle meshes, terrain and more | [Shapes](shapes.md) |
| Rays, moving shapes and overlap tests | [Queries](queries.md) |
| Hinges, sliders, springs, motors and other joints | [Constraints](constraints.md) |
| Your code when bodies touch, wake up or sleep | [Events](events.md) |
| Characters that walk and climb stairs | [Characters](characters.md) |
| Cars, motorcycles and tanks | [Vehicles](vehicles.md) |
| Bodies for a skeleton | [Ragdolls](ragdolls.md) |
| Cloth, balls with pressure and ropes | [Soft bodies](soft-bodies.md) |
| Strands of hair | [Hair](hair.md) |
| Rollback, scenes and files | [Saving](saving.md) |

## When to use it

- You want a 3D engine in Rust without `unsafe` in its own code. The physics crates depend only on the standard library and the crate `wide`.
- You need the same result, bit for bit, on different computers. See [Determinism](determinism.md).
- You need equal results in Rust and in C++ programs that use Jolt with `CROSS_PLATFORM_DETERMINISTIC=ON`.
- You need a large world. With the feature `double-precision` positions have `f64`.

## When not to use it

- You need the highest speed. RustyJolt is slower than the C++ library. [Performance](performance.md) has the numbers.
- You need a stable API. The version is 0.1.0, and the API can change.
- You need a package from crates.io. RustyJolt is only on GitHub.
- You need rigid bodies on the GPU. Only hair can run there.
- You want the engine to draw, to load models or to play sounds. It only simulates. It can draw lines and triangles for [debugging](debugging.md), through a renderer that you write.

For Swift and Kotlin there is an interface with fewer functions: see [Bindings](bindings.md).

## Units and axes

- Lengths are in meters, masses in kilograms, times in seconds, angles in radians.
- Y is up, because the default gravity is (0, -9.81, 0). You can change the gravity.
- The settings are made for bodies of about 0.1 m to 10 m that move with less than 500 m/s. That is the default maximum velocity of a body.
- A position is an [`RVec3`](../api/rustyjolt_math/type.RVec3.html): `f32`, or `f64` with the feature `double-precision`. Velocities, forces and shapes always have `f32`.
- Read a component with an index: `position[1]` is the height.

## Next

- [Getting started](getting-started.md)
