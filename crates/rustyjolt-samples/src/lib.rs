// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The samples of Jolt Physics (`legacy/Samples`), without a window.
//!
//! A sample implements [`Sample`] and has a line in the list of its category. [`Runner`] makes the world and runs the
//! frames, for the test, for the command `samples` and for a window. [`check`] compares a sample with the golden file that
//! C++ made, see `oracle/samples/README.md`.
//!
//! The crate can grow without a change of the samples: they only read [`SampleContext`], [`InputParams`] and
//! [`PreUpdateParams`], which can get new fields, and each method of [`Sample`] but `initialize` has a default.
//!
//! To port a sample, touch only its own file, and the `mod` line and the [`Entry`] in the `mod.rs` of its category. Samples
//! of rigs that draw a pose need its draw settings, which [`PreUpdateParams`] gets later. `BigWorldTest` must use a
//! [`Value::Choice`] with fixed names for "Goto pile": a restart sets the values before `initialize`, which makes the piles.

#![cfg_attr(not(feature = "double-precision"), allow(clippy::useless_conversion))] // `RVec3` to `Vec3`

pub mod assets;
mod broad_phase;
mod camera;
mod character;
pub mod check;
mod constraints;
mod context;
mod convex_collision;
pub mod format;
mod general;
mod hair;
mod input;
mod large_triangle_floor;
pub mod layers;
mod perlin;
pub mod random;
mod registry;
mod rig;
mod runner;
mod sample;
mod scaled_shapes;
mod setting;
pub mod shape_creator;
mod shapes;
mod soft_body;
mod tools;
mod vehicle;
mod water;

pub use camera::CameraState;
pub use context::SampleContext;
pub use input::{Key, KeyScript, Keyboard};
pub use perlin::perlin_noise3;
pub use registry::{CATEGORIES, Category, Create, Entry, Port, find};
pub use runner::{DELTA_TIME, Runner, WorldSettings};
pub use sample::{InputParams, PreUpdateParams, Sample};
pub use setting::{Setting, Value};

/// Why a sample cannot start: a file, a shape or a body. The operator `?` makes it from any error with `Debug`, so it has no
/// `Debug` itself.
pub struct Error(String);

impl<T: std::fmt::Debug> From<T> for Error {
    fn from(error: T) -> Self {
        Self(format!("{error:?}"))
    }
}

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter) -> std::fmt::Result {
        f.write_str(&self.0)
    }
}
