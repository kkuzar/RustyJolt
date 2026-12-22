// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use rustyjolt_math::{Vec3, find_root, square, std_min};

/// The fraction where the ray hits an infinite cylinder around the Y axis, `f32::MAX` without a hit and 0 when the ray
/// starts in the cylinder. The direction can have any length. C++: `RayCylinder` without `inCylinderHalfHeight`.
#[inline]
pub fn ray_infinite_cylinder(ray_origin: Vec3, ray_direction: Vec3, cylinder_radius: f32) -> f32 {
    let origin_xz = Vec3::new(ray_origin.get_x(), 0.0, ray_origin.get_z());
    let origin_xz_len_sq = origin_xz.length_sq();
    let r_sq = square(cylinder_radius);
    let outside = origin_xz_len_sq > r_sq;
    if !outside {
        return 0.0;
    }

    // Solve |origin_xz + fraction * direction_xz|^2 = r^2
    let direction_xz = Vec3::new(ray_direction.get_x(), 0.0, ray_direction.get_z());
    let a = direction_xz.length_sq();
    let b = 2.0 * origin_xz.dot(direction_xz);
    let c = origin_xz_len_sq - r_sq;
    let (n, x1, x2) = find_root(a, b, c);
    let fraction = std_min(x1, x2);
    if n != 0 && fraction >= 0.0 { fraction } else { f32::MAX }
}

/// The fraction where the ray hits a cylinder around the Y axis, `f32::MAX` without a hit and 0 when the ray starts in
/// the cylinder. The direction can have any length.
#[inline]
pub fn ray_cylinder(ray_origin: Vec3, ray_direction: Vec3, cylinder_half_height: f32, cylinder_radius: f32) -> f32 {
    let fraction = ray_infinite_cylinder(ray_origin, ray_direction, cylinder_radius);
    if fraction == f32::MAX {
        return f32::MAX;
    }

    let (origin_y, direction_y) = (ray_origin.get_y(), ray_direction.get_y());
    if (origin_y + fraction * direction_y).abs() <= cylinder_half_height {
        return fraction;
    }

    // The ray can still hit the top or the bottom
    if direction_y != 0.0 {
        let plane_fraction = if direction_y < 0.0 {
            (cylinder_half_height - origin_y) / direction_y
        } else {
            -(cylinder_half_height + origin_y) / direction_y
        };
        if plane_fraction >= 0.0 {
            let point = ray_origin + plane_fraction * ray_direction;
            if square(point.get_x()) + square(point.get_z()) <= square(cylinder_radius) {
                return plane_fraction;
            }
        }
    }
    f32::MAX
}
