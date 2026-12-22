// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The words of a scene for a path, as `oracle/src/PathScene.h`.
#![expect(unused_variables)]

use super::Line;
use rustyjolt_physics::PathConstraintPath;
use std::sync::Arc;

/// Reads the path of a `constraint Path i j`, before the attributes.
pub fn path(line: &mut Line) -> Arc<dyn PathConstraintPath> {
    todo!()
}
