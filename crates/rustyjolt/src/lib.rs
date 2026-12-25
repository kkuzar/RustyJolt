// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! A pure Rust port of [Jolt Physics](https://github.com/jrouwe/JoltPhysics). Start with [`physics::PhysicsSystem`].
//!
//! This crate only gives the crates of RustyJolt one name. [`physics`] has the world, [`math`] the vectors and [`core`]
//! the job systems. If you know Jolt, read `docs/migration.md` in the repository.
//!
//! # Features
//!
//! - `double-precision`: positions have `f64` (C++: `JPH_DOUBLE_PRECISION`). Use [`RVec3`](math::RVec3)
//!   and your code works with both.
//! - `object-layer-32`: [`ObjectLayer`](physics::ObjectLayer) has 32 bits and not 16.
//! - `debug-renderer`: the `draw` functions, and the module `debug`.
//! - `profile`: measures the parts of a step, see `core::profiler`. It makes a step a little slower.
//!
//! # Example
//!
//! A sphere falls on a floor until it sleeps. `examples/` has more: listeners, a character, a vehicle, a ragdoll, and how
//! to save and restore a state.
//!
//! ```
//! use rustyjolt::core::JobSystemThreadPool;
//! use rustyjolt::math::{Quat, RVec3, Vec3};
//! use rustyjolt::physics::*;
//! use std::sync::Arc;
//!
//! const NON_MOVING: ObjectLayer = ObjectLayer(0);
//! const MOVING: ObjectLayer = ObjectLayer(1);
//!
//! // Which layers collide. Here each object layer has its own broad phase layer.
//! struct Layers;
//!
//! impl BroadPhaseLayerInterface for Layers {
//!     fn get_num_broad_phase_layers(&self) -> u32 {
//!         2
//!     }
//!     fn get_broad_phase_layer(&self, layer: ObjectLayer) -> BroadPhaseLayer {
//!         BroadPhaseLayer(layer.0 as u8)
//!     }
//! }
//!
//! impl ObjectVsBroadPhaseLayerFilter for Layers {
//!     fn should_collide(&self, layer1: ObjectLayer, layer2: BroadPhaseLayer) -> bool {
//!         layer1 == MOVING || layer2 == BroadPhaseLayer(1)
//!     }
//! }
//!
//! impl ObjectLayerPairFilter for Layers {
//!     fn should_collide(&self, layer1: ObjectLayer, layer2: ObjectLayer) -> bool {
//!         layer1 == MOVING || layer2 == MOVING
//!     }
//! }
//!
//! let pool = JobSystemThreadPool::new(None)?;
//! let jobs = pool.job_system();
//! let system = PhysicsSystem::new(PhysicsSystemSettings {
//!     max_bodies: 1024,
//!     num_body_mutexes: 0, // The default
//!     max_body_pairs: 1024,
//!     max_contact_constraints: 1024,
//!     broad_phase_layer_interface: Arc::new(Layers),
//!     object_vs_broad_phase_layer_filter: Arc::new(Layers),
//!     object_layer_pair_filter: Arc::new(Layers),
//! })?;
//! let bodies = system.get_body_interface();
//!
//! let shape = BoxShape::new(Vec3::new(100.0, 1.0, 100.0), DEFAULT_CONVEX_RADIUS, None)?;
//! let position = RVec3::new(0.0, -1.0, 0.0);
//! let floor = BodyCreationSettings::new(shape, position, Quat::identity(), EMotionType::Static, NON_MOVING);
//! bodies.create_and_add_body(&floor, EActivation::DontActivate)?;
//!
//! let shape = SphereShape::new(0.5, None)?;
//! let position = RVec3::new(0.0, 2.0, 0.0);
//! let sphere = BodyCreationSettings::new(shape, position, Quat::identity(), EMotionType::Dynamic, MOVING);
//! let sphere = bodies.create_and_add_body(&sphere, EActivation::Activate)?;
//! system.optimize_broad_phase()?;
//!
//! for _ in 0..600 {
//!     assert_eq!(system.update(1.0 / 60.0, 1, &jobs), EPhysicsUpdateError::NONE);
//! }
//! assert!(!bodies.is_active(sphere));
//! let height = bodies.get_center_of_mass_position(sphere)[1];
//! assert!((height - 0.5).abs() < 0.05);
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```

#![forbid(unsafe_code)]

pub use rustyjolt_compute as compute;
pub use rustyjolt_core as core;
#[cfg(feature = "debug-renderer")]
pub use rustyjolt_debug as debug;
pub use rustyjolt_geometry as geometry;
pub use rustyjolt_math as math;
pub use rustyjolt_physics as physics;
pub use rustyjolt_stream as stream;

// Compiles the examples of the guide. Each page is an item, so that a failure names it.
#[cfg(doctest)]
macro_rules! pages {
    ($($name:ident $path:literal)*) => {
        $(
            #[doc = include_str!(concat!("../../../docs/", $path))]
            struct $name;
        )*
    };
}
#[cfg(doctest)]
pages! {
    Migration "migration.md"
    Introduction "guide/introduction.md"
    GettingStarted "guide/getting-started.md"
    World "guide/world.md"
    Bodies "guide/bodies.md"
    Shapes "guide/shapes.md"
    Queries "guide/queries.md"
    Constraints "guide/constraints.md"
    Events "guide/events.md"
    Characters "guide/characters.md"
    Vehicles "guide/vehicles.md"
    Ragdolls "guide/ragdolls.md"
    SoftBodies "guide/soft-bodies.md"
    Hair "guide/hair.md"
    Saving "guide/saving.md"
    Debugging "guide/debugging.md"
    Determinism "guide/determinism.md"
    Performance "guide/performance.md"
    Troubleshooting "guide/troubleshooting.md"
}
