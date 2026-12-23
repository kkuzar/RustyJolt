// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The words of a scene for a path, as `oracle/src/PathScene.h`.
use super::Line;
use rustyjolt_physics::{PathConstraintPath, PathConstraintPathHermite};
use std::sync::Arc;

/// Reads the path of a `constraint Path i j`, before the attributes: `looping n`, then `n` times the position, tangent and
/// normal of a point.
pub fn path(line: &mut Line) -> Arc<dyn PathConstraintPath> {
    let mut path = PathConstraintPathHermite { is_looping: line.get::<u32>() != 0, ..Default::default() };
    for _ in 0..line.get::<u32>() {
        path.add_point(line.vec3(), line.vec3(), line.vec3());
    }
    Arc::new(path)
}
