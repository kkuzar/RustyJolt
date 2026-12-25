// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The interface of RustyJolt for other languages. UniFFI makes the bindings from it.
//!
//! Every function returns a `Result`: a panic in a function that does not throw ends a Swift program. `cargo xtask ffi`
//! checks this. Wrong input is an error and changes nothing.

mod arrays;
mod characters;
mod constraints;
mod events;
mod queries;
mod ragdolls;
mod shapes;
mod soft_bodies;
mod types;
mod vehicles;
mod world;

pub use arrays::position_size;
pub use characters::*;
pub use constraints::*;
pub use events::{Contact, ContactListener, ContactSettings, Event};
pub use queries::{PointHit, QueryFilter, RayHit, ShapeHit};
pub use ragdolls::*;
pub use shapes::ChildShape;
pub use soft_bodies::*;
pub use types::*;
pub use vehicles::*;
pub use world::World;

uniffi::setup_scaffolding!("rustyjolt");
