// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use rustyjolt_math::{Vec3, find_root};

/// The number of hits and the fractions where the ray enters and leaves the sphere. They are negative when the hit is
/// behind the origin, equal for 1 hit and 0 for no hit. The direction can have any length.
/// C++: `RaySphere` with `outMinFraction` and `outMaxFraction`.
#[inline]
pub fn ray_sphere_min_max(
    ray_origin: Vec3,
    ray_direction: Vec3,
    sphere_center: Vec3,
    sphere_radius: f32,
) -> (usize, f32, f32) {
    // Solve |ray_origin + fraction * ray_direction - sphere_center|^2 = sphere_radius^2
    let center_origin = ray_origin - sphere_center;
    let a = ray_direction.length_sq();
    let b = 2.0 * ray_direction.dot(center_origin);
    let c = center_origin.length_sq() - sphere_radius * sphere_radius;
    match find_root(a, b, c) {
        // The ray starts in the sphere
        (0, ..) if c <= 0.0 => (1, 0.0, 0.0),
        (n, x1, x2) if x1 > x2 => (n, x2, x1),
        roots => roots,
    }
}

/// The fraction where the ray hits the sphere, `f32::MAX` without a hit and 0 when the ray starts in the sphere. The
/// direction can have any length.
#[inline]
pub fn ray_sphere(ray_origin: Vec3, ray_direction: Vec3, sphere_center: Vec3, sphere_radius: f32) -> f32 {
    match ray_sphere_min_max(ray_origin, ray_direction, sphere_center, sphere_radius) {
        (0, ..) => f32::MAX,
        (_, enter, _) if enter >= 0.0 => enter,
        (_, _, leave) if leave >= 0.0 => 0.0,
        _ => f32::MAX,
    }
}
