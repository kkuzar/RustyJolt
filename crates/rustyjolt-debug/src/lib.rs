// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The debug renderer of RustyJolt: `Jolt/Renderer/DebugRenderer` of C++.
//!
//! Implement [`DebugRenderer`]. All other drawing functions are methods of `dyn DebugRenderer` and end in calls of
//! the trait, which are bit-equal to C++ and come in the same order. There is no global renderer as in C++.
//!
//! Every method takes `&self`, so that several threads can draw: an implementation locks its own data. The caches
//! here are locked too, and no lock of this crate is held during a call of the trait. With several threads the order
//! of the calls is not fixed, and the predefined shapes can be made twice when the first use comes from two threads:
//! call `initialize` first to prevent this.
//!
//! Feature `double-precision`: positions have `f64`.

mod batch;
mod hash;
mod playback;
mod recorder;
mod renderer;
mod settings;
mod shapes;
mod simple;

pub use batch::{Batch, Geometry, GeometryRef, Lod};
pub use playback::DebugRendererPlayback;
pub use recorder::{
    Command, DebugRendererRecorder, Frame, RecordedGeometry, RecordedLine, RecordedText, RecordedTriangle,
};
pub use renderer::{CastShadow, CullMode, DebugRenderer, DrawMode, GeometryInstance, Triangle, Vertex};
pub use settings::DrawSwitches;
pub use shapes::{DebugRendererBase, RendererId};
pub use simple::{DebugRendererSimple, SimpleOutput};
