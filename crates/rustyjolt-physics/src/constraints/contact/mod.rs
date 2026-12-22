// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The contacts between bodies. In C++ all of this is `ContactConstraintManager`.

mod cached_types;
mod manifold_cache;

pub use cached_types::*;
pub use manifold_cache::*;
