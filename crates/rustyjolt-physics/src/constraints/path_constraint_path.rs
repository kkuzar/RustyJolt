// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use rustyjolt_math::Vec3;
use rustyjolt_stream::{BinaryState, SerializableObject, rtti};

/// A point on a path. The tangent, normal and binormal have the length 1, and `normal x tangent = binormal`.
#[derive(Clone, Copy, Debug)]
pub struct PathPoint {
    /// The position.
    pub position: Vec3,
    /// The direction of the path.
    pub tangent: Vec3,
    /// Perpendicular to the tangent.
    pub normal: Vec3,
    /// Perpendicular to both.
    pub binormal: Vec3,
}

/// The path of a [`PathConstraint`](crate::PathConstraint), relative to body 1. The user can implement it. It must have no
/// sharp corners.
///
/// `rustyjolt_stream::save_object` and `restore_object::<dyn PathConstraintPath>` are `SaveBinaryState` and
/// `sRestoreFromBinaryState` of C++. To match the streams of C++, the [`BinaryState`] of a path of the user must save
/// [`is_looping`](Self::is_looping) first.
pub trait PathConstraintPath: SerializableObject + BinaryState {
    /// The fraction at the end of the path.
    fn get_path_max_fraction(&self) -> f32;

    /// The fraction of the point on the path that is nearest to `position`. `fraction_hint` is the last known fraction.
    fn get_closest_point(&self, position: Vec3, fraction_hint: f32) -> f32;

    /// The point at `fraction`.
    fn get_point_on_path(&self, fraction: f32) -> PathPoint;

    /// If the end of the path is connected to its start. The two are not the same point.
    fn is_looping(&self) -> bool;
}

rtti!(dyn PathConstraintPath, "PathConstraintPath");
