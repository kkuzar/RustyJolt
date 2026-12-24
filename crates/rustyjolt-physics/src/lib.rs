// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Shapes, collision detection, rigid bodies and constraints: a port of Jolt Physics. Start with [`PhysicsSystem`].
//!
//! You also need `rustyjolt-math` for vectors and `rustyjolt-core` for a job system.
//!
//! # Features
//!
//! - `double-precision`: positions have `f64` (C++: `JPH_DOUBLE_PRECISION`). Use [`RVec3`](rustyjolt_math::RVec3)
//!   and your code works with both.
//! - `object-layer-32`: [`ObjectLayer`] has 32 bits and not 16.
//! - `debug-renderer`: the `draw` functions, with the crate `rustyjolt-debug`.
//!
//! # Example
//!
//! A sphere falls on a floor until it sleeps. `examples/hello_world.rs` also has listeners.
//!
//! ```
//! use rustyjolt_core::JobSystemThreadPool;
//! use rustyjolt_math::{Quat, RVec3, Vec3};
//! use rustyjolt_physics::*;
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

// Compiles the examples of the guide
#[cfg(doctest)]
#[doc = include_str!("../../../docs/migration.md")]
struct MigrationGuide;

mod active_bodies;
pub mod active_edges;
mod bits;
mod bodies;
mod body;
mod body_access;
mod body_arrays;
mod body_creation_settings;
mod body_filter;
mod body_id;
mod body_interface;
mod body_lock;
mod body_manager;
mod broad_phase;
mod broad_phase_layer;
mod calculate_solver_steps;
mod cast_convex_vs_triangles;
mod cast_sphere_vs_triangles;
mod character;
mod cold_body;
mod collide_convex_vs_triangles;
mod collide_shape;
mod collide_shape_vs_shape_per_leaf;
mod collide_soft_body_vertex;
mod collide_soft_body_vertices_vs_triangles;
mod collide_sphere_vs_triangles;
mod collision_collector;
mod collision_dispatch;
mod collision_group;
mod constraint;
mod constraint_manager;
mod constraints;
mod contact_constraint;
mod contact_constraint_manager;
mod contact_listener;
mod contact_setup;
mod contact_solver;
#[cfg(feature = "debug-renderer")]
mod draw;
mod estimate_collision_response;
pub mod hair;
mod internal_edge_removing_collector;
mod island_builder;
mod lanes;
mod large_island_splitter;
mod manifold_between_two_faces;
mod mass_properties;
mod motion;
mod narrow_phase_query;
mod object_layer;
pub mod physics_lock;
mod physics_material;
mod physics_scene;
mod physics_settings;
mod physics_step_listener;
mod physics_system;
mod physics_update_error;
mod ragdoll;
mod ray_cast;
mod shape;
mod shape_cast;
mod shape_filter;
mod sim_shape_filter;
mod skeleton;
pub mod soft_body;
mod sort_reverse_and_store;
mod state_recorder;
mod sub_shape_id;
mod transformed_shape;
mod two_body_constraint;
mod vehicle;

pub use active_bodies::{ActiveBodies, BodyActivationListener};
pub use bodies::{Bodies, ColdShards, Shard};
pub use body::{Body, BodyMut, BodyRef, BodyStep, CreateBodyError};
pub use body_access::{Access, BodySystem, InStep, Locked};
pub use body_arrays::{BodyArrays, body_flags};
pub use body_creation_settings::*;
pub use body_filter::*;
pub use body_id::{BodyID, BodyPair};
pub use body_interface::BodyInterface;
pub use body_lock::*;
pub use body_manager::{BodiesLock, BodyManager, BodyStats};
pub use broad_phase::*;
pub use broad_phase_layer::*;
pub use calculate_solver_steps::CalculateSolverSteps;
pub use character::*;
pub use cold_body::{ColdBody, Inertia};
pub use collide_shape::*;
pub use collide_soft_body_vertex::CollideSoftBodyVertex;
pub use collision_collector::*;
pub use collision_dispatch::{CastShape, CollideShape, CollisionDispatch};
pub use collision_group::{CollisionGroup, GroupFilter, GroupFilterTable};
pub use constraint::*;
pub use constraint_manager::{BatchConstraints, ConstraintGuard, ConstraintId, ConstraintList, ConstraintManager};
pub use constraints::*;
pub use contact_constraint::*;
pub use contact_constraint_manager::*;
pub use contact_listener::*;
pub use contact_setup::ContactSetup;
pub use contact_solver::ContactSolver;
pub use internal_edge_removing_collector::InternalEdgeRemovingCollector;
pub use island_builder::{IslandBuilder, Islands};
pub(crate) use lanes::{Columns, Lanes};
pub use large_island_splitter::{Fetch, LargeIslandSplitter, SplitBatch, SplitMasks};
pub use manifold_between_two_faces::*;
pub use mass_properties::MassProperties;
pub use motion::{EActivation, EAllowedDOFs, EBodyType, ECanSleep, EMotionQuality, EMotionType};
pub use object_layer::*;
pub use physics_material::*;
pub use physics_settings::*;
pub use physics_step_listener::{PhysicsStepListener, StepListenerContext};
pub use physics_system::{InitError, PhysicsSystem, PhysicsSystemSettings, SimCollideBodyVsBody};
pub use physics_update_error::EPhysicsUpdateError;
pub use ray_cast::*;
pub use shape::*;
pub use shape_cast::*;
pub use shape_filter::{ShapeFilter, ShapeFilterArg};
pub use sim_shape_filter::{SimShapeFilter, SimShapeFilterWrapper};
pub use state_recorder::{EStateRecorderState, StateRecorder, StateRecorderFilter};
pub use sub_shape_id::{SubShapeID, SubShapeIDCreator, SubShapeIDPair};
pub use transformed_shape::TransformedShape;
pub use two_body_constraint::*;

pub use {ragdoll::*, skeleton::*, vehicle::*};

pub use {
    cast_convex_vs_triangles::*, cast_sphere_vs_triangles::*, collide_convex_vs_triangles::*,
    collide_shape_vs_shape_per_leaf::*, collide_soft_body_vertices_vs_triangles::*, collide_sphere_vs_triangles::*,
    estimate_collision_response::*, narrow_phase_query::*,
};

#[cfg(feature = "debug-renderer")]
pub use draw::{BodyDrawFilter, BodyDrawSettings, EShapeColor, draw_submerged_volumes};
pub use physics_scene::*;
