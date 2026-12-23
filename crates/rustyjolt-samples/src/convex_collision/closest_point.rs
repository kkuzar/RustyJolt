// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{Error, PreUpdateParams, Sample, SampleContext};
use rustyjolt_debug::CastShadow;
use rustyjolt_geometry::closest_point::*;
use rustyjolt_math::{Color, RVec3, Vec3};

/// Test that interactively shows the algorithms from the `ClosestPoints` namespace.
#[derive(Default)]
pub struct ClosestPointTest;

impl Sample for ClosestPointTest {
    fn initialize(&mut self, _context: &mut SampleContext) -> Result<(), Error> {
        Ok(())
    }

    fn pre_physics_update(&mut self, context: &mut SampleContext, params: &PreUpdateParams) {
        #[allow(clippy::useless_conversion)]
        let pos = Vec3::from(params.camera.pos);
        let v = |x: i32, y: i32, z: i32| Vec3::new(x as f32, y as f32, z as f32);

        // Normal tetrahedron
        test_tetra(context, pos, v(2, 0, 0), v(1, 0, 1), v(2, 0, 1), v(1, 1, 0));
        // Inside out tetrahedron
        test_tetra(context, pos, v(2, -2, 0), v(1, -2, 1), v(2, -2, 1), v(1, -3, 0));
        // Degenerate tetrahedra
        test_tetra(context, pos, v(2, 3, 0), v(2, 3, 0), v(2, 3, 1), v(1, 4, 0));
        test_tetra(context, pos, v(2, 6, 0), v(1, 6, 1), v(2, 6, 0), v(1, 7, 0));
        test_tetra(context, pos, v(2, 9, 0), v(1, 9, 1), v(2, 9, 1), v(2, 9, 0));
        test_tetra(context, pos, v(2, 12, 0), v(1, 12, 1), v(1, 12, 1), v(1, 13, 0));
        test_tetra(context, pos, v(2, 15, 0), v(1, 15, 1), v(2, 15, 1), v(1, 15, 1));
        test_tetra(context, pos, v(2, 18, 0), v(1, 18, 1), v(2, 18, 1), v(2, 18, 1));

        // Normal tri
        test_tri(context, pos, v(5, 0, 0), v(4, 0, 1), v(5, 0, 1));
        // Degenerate tris
        test_tri(context, pos, v(5, 3, 0), v(5, 3, 0), v(5, 3, 1));
        test_tri(context, pos, v(5, 6, 0), v(4, 6, 1), v(5, 6, 0));
        test_tri(context, pos, v(5, 9, 0), v(4, 9, 1), v(4, 9, 1));

        // Normal line
        test_line(context, pos, v(10, 0, 0), v(9, 0, 1));
        // Degenerate line
        test_line(context, pos, v(10, 3, 0), v(10, 3, 0));
    }
}

#[allow(clippy::useless_conversion)]
fn line(context: &SampleContext, a: Vec3, b: Vec3) {
    context.renderer.draw_line(RVec3::from(a), RVec3::from(b), Color::WHITE);
}

#[allow(clippy::useless_conversion)]
fn triangle(context: &SampleContext, a: Vec3, b: Vec3, c: Vec3) {
    context.renderer.draw_triangle([a, b, c].map(RVec3::from), Color::GREY, CastShadow::Off);
}

/// The closest point and the corners of its feature.
#[allow(clippy::useless_conversion)]
fn markers(context: &SampleContext, closest: Vec3, set: u32, corners: &[Vec3]) {
    context.renderer.draw_marker(RVec3::from(closest), Color::RED, 0.1);
    for (i, &corner) in corners.iter().enumerate() {
        if set & (1 << i) != 0 {
            context.renderer.draw_marker(RVec3::from(corner), Color::YELLOW, 0.5);
        }
    }
}

#[allow(clippy::useless_conversion)]
fn barycentric(context: &SampleContext, point: Vec3) {
    context.renderer.draw_wire_sphere(RVec3::from(point), 0.05, Color::GREEN, 3);
}

#[allow(clippy::useless_conversion)]
fn names(context: &SampleContext, corners: &[Vec3]) {
    for (&corner, name) in corners.iter().zip(["a", "b", "c", "d"]) {
        context.renderer.draw_text_3d(RVec3::from(corner), name, Color::WHITE, 0.5);
    }
}

fn test_line(context: &SampleContext, position: Vec3, in_a: Vec3, in_b: Vec3) {
    let (closest, set) = get_closest_point_on_line(in_a - position, in_b - position);
    let closest = closest + position;

    line(context, in_a, in_b);

    markers(context, closest, set, &[in_a, in_b]);

    let (_, u, v) = get_bary_centric_coordinates_line(in_a - closest, in_b - closest);
    barycentric(context, u * in_a + v * in_b);

    names(context, &[in_a, in_b]);
}

fn test_tri(context: &SampleContext, position: Vec3, in_a: Vec3, in_b: Vec3, in_c: Vec3) {
    let (a, b, c) = (in_a - position, in_b - position, in_c - position);
    let (closest, set) = get_closest_point_on_triangle::<false>(a, b, c);
    let closest = closest + position;

    line(context, in_a, in_b);
    line(context, in_a, in_c);
    line(context, in_b, in_c);

    triangle(context, in_a, in_b, in_c);

    markers(context, closest, set, &[in_a, in_b, in_c]);

    let (_, u, v, w) = get_bary_centric_coordinates_triangle(in_a - closest, in_b - closest, in_c - closest);
    barycentric(context, u * in_a + v * in_b + w * in_c);

    names(context, &[in_a, in_b, in_c]);
}

fn test_tetra(context: &SampleContext, position: Vec3, in_a: Vec3, in_b: Vec3, in_c: Vec3, in_d: Vec3) {
    let (a, b, c, d) = (in_a - position, in_b - position, in_c - position, in_d - position);
    let (closest, set) = get_closest_point_on_tetrahedron::<false>(a, b, c, d);
    let closest = closest + position;

    line(context, in_a, in_b);
    line(context, in_a, in_c);
    line(context, in_a, in_d);
    line(context, in_b, in_c);
    line(context, in_b, in_d);
    line(context, in_c, in_d);

    triangle(context, in_a, in_c, in_b);
    triangle(context, in_a, in_d, in_c);
    triangle(context, in_a, in_b, in_d);
    triangle(context, in_b, in_c, in_d);

    markers(context, closest, set, &[in_a, in_b, in_c, in_d]);

    names(context, &[in_a, in_b, in_c, in_d]);
}
