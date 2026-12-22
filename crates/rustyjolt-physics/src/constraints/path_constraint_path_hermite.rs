// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![expect(unused_variables)]

use crate::*;
use rustyjolt_math::Vec3;
use rustyjolt_stream::{BinaryState, StreamIn, rtti};
use std::io::{Result, Write};

/// A path of Hermite splines.
#[derive(Clone, Debug, Default)]
pub struct PathConstraintPathHermite {
    /// See [`PathConstraintPath::is_looping`]. As in C++, the ObjectStream does not save it.
    pub is_looping: bool,
    /// The points. A path needs at least 2, or 1 when it is a loop.
    pub points: Vec<PathConstraintPathHermitePoint>,
}

/// A point of a [`PathConstraintPathHermite`]. C++ calls it `PathConstraintPathHermite::Point`.
#[derive(Clone, Copy, Debug, Default)]
pub struct PathConstraintPathHermitePoint {
    /// The position.
    pub position: Vec3,
    /// The tangent, with any length.
    pub tangent: Vec3,
    /// The normal.
    pub normal: Vec3,
}

rtti!(PathConstraintPathHermitePoint, "PathConstraintPathHermite::Point" {
    "mPosition": position, "mTangent": tangent, "mNormal": normal
});
rtti!(PathConstraintPathHermite, "PathConstraintPathHermite": dyn PathConstraintPath { "mPoints": points });

impl PathConstraintPathHermite {
    /// Adds a point at the end.
    pub fn add_point(&mut self, position: Vec3, tangent: Vec3, normal: Vec3) {
        self.points.push(PathConstraintPathHermitePoint { position, tangent, normal });
    }
}

impl PathConstraintPath for PathConstraintPathHermite {
    fn get_path_max_fraction(&self) -> f32 {
        todo!()
    }

    fn get_closest_point(&self, position: Vec3, fraction_hint: f32) -> f32 {
        todo!()
    }

    fn get_point_on_path(&self, fraction: f32) -> PathPoint {
        todo!()
    }

    fn is_looping(&self) -> bool {
        self.is_looping
    }
}

impl BinaryState for PathConstraintPathHermite {
    fn save_binary_state(&self, stream: &mut dyn Write) -> Result<()> {
        todo!()
    }

    fn restore_binary_state(&mut self, stream: &mut StreamIn) -> Result<()> {
        todo!()
    }
}
