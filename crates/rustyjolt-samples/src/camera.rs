// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use rustyjolt_math::{RMat44, RVec3, Vec3, atan2, degrees_to_radians};

/// The position and orientation of the camera.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CameraState {
    /// The position.
    pub pos: RVec3,
    /// The direction of view, with length 1.
    pub forward: Vec3,
    /// The direction to the upper side of the picture, with length 1.
    pub up: Vec3,
    /// The vertical field of view in radians.
    pub fov_y: f32,
}

impl Default for CameraState {
    fn default() -> Self {
        let (forward, up) = (Vec3::new(0.0, 0.0, -1.0), Vec3::new(0.0, 1.0, 0.0));
        Self { pos: RVec3::zero(), forward, up, fov_y: degrees_to_radians(70.0) }
    }
}

impl CameraState {
    /// The angles for [`Sample::get_camera_pivot`](crate::Sample::get_camera_pivot).
    pub fn heading_and_pitch(&self) -> (f32, f32) {
        let f = self.forward;
        (atan2(f.get_z(), f.get_x()), atan2(f.get_y(), Vec3::new(f.get_x(), 0.0, f.get_z()).length()))
    }

    /// The camera in the world, when this one is relative to a pivot.
    pub fn transformed(&self, pivot: RMat44) -> Self {
        Self {
            pos: pivot * self.pos,
            forward: pivot.multiply_3x3(self.forward),
            up: pivot.multiply_3x3(self.up),
            fov_y: self.fov_y,
        }
    }
}
