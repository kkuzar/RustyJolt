// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{ray_infinite_cylinder, ray_sphere};
use rustyjolt_math::{Vec3, std_min};

/// The fraction where the ray hits a capsule along the Y axis with its center in the origin, `f32::MAX` without a hit
/// and 0 when the ray starts in the capsule. The direction can have any length. The centers of the half spheres are at
/// a distance of `capsule_half_height` from the origin.
#[inline]
pub fn ray_capsule(ray_origin: Vec3, ray_direction: Vec3, capsule_half_height: f32, capsule_radius: f32) -> f32 {
    let cylinder = ray_infinite_cylinder(ray_origin, ray_direction, capsule_radius);
    if cylinder == f32::MAX {
        return f32::MAX;
    }
    if (ray_origin.get_y() + cylinder * ray_direction.get_y()).abs() <= capsule_half_height {
        return cylinder;
    }

    let sphere_center = Vec3::new(0.0, capsule_half_height, 0.0);
    let upper = ray_sphere(ray_origin, ray_direction, sphere_center, capsule_radius);
    let lower = ray_sphere(ray_origin, ray_direction, -sphere_center, capsule_radius);
    std_min(upper, lower)
}
