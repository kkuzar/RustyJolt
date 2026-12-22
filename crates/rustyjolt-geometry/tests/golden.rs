// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Compares the results with those of C++, bit by bit. The modules are in `oracle/src/Geom*.cpp`.

#[path = "golden/closest_point.rs"]
mod closest_point;
#[path = "golden/convex.rs"]
mod convex;
#[path = "golden/primitives.rs"]
mod primitives;
