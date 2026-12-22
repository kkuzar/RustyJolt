// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Shapes, collision detection, rigid bodies and constraints.

mod bits;
mod body_id;
mod broad_phase_layer;
mod collide_shape;
mod collision_collector;
mod collision_group;
mod constraints;
mod island_builder;
mod large_island_splitter;
mod mass_properties;
mod motion;
mod object_layer;
mod physics_material;
mod physics_settings;
mod physics_update_error;
mod ray_cast;
mod shape;
mod shape_cast;
mod state_recorder;
mod sub_shape_id;

pub use body_id::{BodyID, BodyPair};
pub use broad_phase_layer::*;
pub use collide_shape::*;
pub use collision_collector::*;
pub use collision_group::{CollisionGroup, GroupFilter, GroupFilterTable};
pub use constraints::contact::*;
pub use island_builder::{IslandBuilder, Islands};
pub use large_island_splitter::{Fetch, LargeIslandSplitter, SplitBatch, SplitMasks};
pub use mass_properties::MassProperties;
pub use motion::{EActivation, EAllowedDOFs, EMotionQuality, EMotionType};
pub use object_layer::*;
pub use physics_material::*;
pub use physics_settings::*;
pub use physics_update_error::EPhysicsUpdateError;
pub use ray_cast::*;
pub use shape::*;
pub use shape_cast::{ShapeCastResult, ShapeCastSettings};
pub use state_recorder::{EStateRecorderState, StateRecorder, StateRecorderFilter};
pub use sub_shape_id::{SubShapeID, SubShapeIDCreator, SubShapeIDPair};
