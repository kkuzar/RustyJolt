// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{Error, InputParams, Key, PreUpdateParams, Sample, SampleContext};
use rustyjolt_debug::{CastShadow, DrawMode};
use rustyjolt_geometry::{
    AABox, AddConvexRadius, EPAPenetrationDepth, PointConvexSupport, Sphere, TransformedConvexObject,
};
use rustyjolt_math::*;

/// Renders pairs of objects and their collisions. Use Z, X, C keys to control distance.
pub struct InteractivePairsTest {
    keyboard_mode: bool,
    distance: f32,
}

impl Default for InteractivePairsTest {
    fn default() -> Self {
        Self { keyboard_mode: false, distance: 3.0 }
    }
}

impl Sample for InteractivePairsTest {
    fn initialize(&mut self, _context: &mut SampleContext) -> Result<(), Error> {
        Ok(())
    }

    fn process_input(&mut self, _context: &mut SampleContext, params: &InputParams) {
        // Keyboard controls
        if params.keyboard.is_key_pressed(Key::Z) {
            self.keyboard_mode = true;
            self.distance -= params.delta_time;
        } else if params.keyboard.is_key_pressed(Key::C) {
            self.keyboard_mode = true;
            self.distance += params.delta_time;
        } else if params.keyboard.is_key_pressed(Key::X) {
            self.keyboard_mode = false;
        }

        // Auto update
        if !self.keyboard_mode {
            self.distance -= params.delta_time;
        }

        // Clamp distance
        if self.distance < -4.0 {
            self.distance = 4.0;
        }
        if self.distance > 4.0 {
            self.distance = -4.0;
        }
    }

    fn pre_physics_update(&mut self, context: &mut SampleContext, _params: &PreUpdateParams) {
        let mut z = 0.0;

        let r1 = 0.25 * JPH_PI;
        // When rotating cube by 45 degrees the one axis becomes sqrt(2) long while the other stays at length 1
        let r2 = atan(1.0 / 2.0_f32.sqrt());

        for i in 0..2 {
            let cvx_radius = if i == 0 { 0.0 } else { 0.1 }; // First round without convex radius, second with
            let edge_len = 1.0 - cvx_radius;
            let b = AABox::new(Vec3::new(-edge_len, -edge_len, -edge_len), Vec3::new(edge_len, edge_len, edge_len));
            let zero = Vec3::new(0.0, 0.0, 0.0);

            for (rotation_a, rotation_b) in [
                // Face vs face
                (zero, zero),
                (zero, Vec3::new(r1, 0.0, 0.0)),
                // Face vs edge
                (zero, Vec3::new(0.0, r1, 0.0)),
                (zero, Vec3::new(0.0, 0.0, r1)),
                // Face vs vertex
                (zero, Vec3::new(0.0, r2, r1)),
                // Edge vs edge
                (Vec3::new(0.0, r1, 0.0), Vec3::new(0.0, r1, 0.0)),
                (Vec3::new(0.0, 0.0, r1), Vec3::new(0.0, r1, 0.0)),
                // Edge vs vertex
                (Vec3::new(0.0, r2, r1), Vec3::new(0.0, r2, r1)),
            ] {
                let a = (Vec3::new(0.0, 0.0, z), rotation_a);
                let second = (Vec3::new(self.distance, 0.0, z), rotation_b);
                test_box_vs_box(context, a, second, cvx_radius, &b);
                z += 4.0;
            }

            // Sphere vs face, edge and vertex
            for rotation_b in [
                zero,
                Vec3::new(r1, 0.0, 0.0),
                Vec3::new(0.0, r1, 0.0),
                Vec3::new(0.0, 0.0, r1),
                Vec3::new(0.0, r2, r1),
            ] {
                let second = (Vec3::new(self.distance, 0.0, z), rotation_b);
                test_sphere_vs_box(context, Vec3::new(0.0, 0.0, z), 1.0, second, cvx_radius, &b);
                z += 4.0;
            }

            // Sphere vs sphere
            let (a, b) = (Vec3::new(0.0, 0.0, z), Vec3::new(self.distance, 0.0, z));
            test_sphere_vs_sphere(context, a, 1.0, b, 1.0, i == 1);
            z += 4.0;
        }
    }
}

fn transform(translation: Vec3, rotation: Vec3) -> Mat44 {
    Mat44::translation(translation)
        * Mat44::rotation_x(rotation.get_x())
        * Mat44::rotation_y(rotation.get_y())
        * Mat44::rotation_z(rotation.get_z())
}

#[allow(clippy::useless_conversion)]
fn draw_box(context: &SampleContext, matrix: Mat44, b: &AABox, color: Color) {
    context.renderer.draw_box_transformed(RMat44::from(matrix), b, color, CastShadow::On, DrawMode::Solid);
}

/// The widened box of a convex radius.
#[allow(clippy::useless_conversion)]
fn draw_widened(context: &SampleContext, matrix: Mat44, b: &AABox, radius: f32, color: Color) {
    let mut widened = *b;
    widened.expand_by(Vec3::replicate(radius));
    if radius > 0.0 {
        context.renderer.draw_wire_box_transformed(RMat44::from(matrix), &widened, color);
    }
}

#[allow(clippy::useless_conversion)]
fn draw_sphere(context: &SampleContext, center: Vec3, radius: f32, color: Color, wire: bool) {
    let center = RVec3::from(center);
    if wire {
        context.renderer.draw_wire_sphere(center, radius, color, 3);
    } else {
        context.renderer.draw_sphere(center, radius, color, CastShadow::On, DrawMode::Solid);
    }
}

/// The points of the hit and the axis.
#[allow(clippy::useless_conversion)]
fn draw_result(context: &SampleContext, hit: Option<(Vec3, Vec3)>, translation_b: Vec3, v: Vec3) {
    if let Some((pa, pb)) = hit {
        context.renderer.draw_marker(RVec3::from(pa), Color::YELLOW, 2.0);
        context.renderer.draw_marker(RVec3::from(pb), Color::CYAN, 2.0);
    }
    let up = Vec3::new(0.0, 2.0, 0.0);
    let (from, to) = (RVec3::from(translation_b + up), RVec3::from(translation_b + v + up));
    context.renderer.draw_arrow(from, to, Color::ORANGE, 0.05);
}

fn test_box_vs_box(context: &SampleContext, a: (Vec3, Vec3), b: (Vec3, Vec3), radius: f32, shape: &AABox) {
    let mat_a = transform(a.0, a.1);
    let object_a = TransformedConvexObject { transform: mat_a, object: *shape };
    let mat_b = transform(b.0, b.1);
    let object_b = TransformedConvexObject { transform: mat_b, object: *shape };

    let mut v = Vec3::axis_x();

    draw_box(context, mat_a, shape, Color::WHITE);
    draw_box(context, mat_a, shape, Color::WHITE);
    draw_widened(context, mat_a, shape, radius, Color::WHITE);

    let a_inc = AddConvexRadius { object: &object_a, radius };
    let b_inc = AddConvexRadius { object: &object_b, radius };

    let hit = EPAPenetrationDepth::default().get_penetration_depth(
        &object_a,
        &a_inc,
        radius,
        &object_b,
        &b_inc,
        radius,
        1.0e-4,
        f32::EPSILON,
        &mut v,
    );
    let color = if hit.is_some() { Color::RED } else { Color::GREEN };
    draw_box(context, mat_b, shape, color);
    draw_widened(context, mat_b, shape, radius, color);
    draw_result(context, hit, b.0, v);
}

fn test_sphere_vs_box(
    context: &SampleContext,
    translation_a: Vec3,
    radius_a: f32,
    b: (Vec3, Vec3),
    radius_b: f32,
    shape: &AABox,
) {
    let s = Sphere::new(translation_a, radius_a);
    let mat_b = transform(b.0, b.1);
    let object_b = TransformedConvexObject { transform: mat_b, object: *shape };

    let mut v = Vec3::axis_x();

    draw_sphere(context, translation_a, radius_a, Color::WHITE, false);

    let b_inc = AddConvexRadius { object: &object_b, radius: radius_b };

    let hit = EPAPenetrationDepth::default().get_penetration_depth(
        &s,
        &s,
        0.0,
        &object_b,
        &b_inc,
        radius_b,
        1.0e-4,
        f32::EPSILON,
        &mut v,
    );
    let color = if hit.is_some() { Color::RED } else { Color::GREEN };
    draw_box(context, mat_b, shape, color);
    draw_widened(context, mat_b, shape, radius_b, color);
    draw_result(context, hit, b.0, v);
}

fn test_sphere_vs_sphere(
    context: &SampleContext,
    translation_a: Vec3,
    radius_a: f32,
    translation_b: Vec3,
    radius_b: f32,
    treat_sphere_as_point_with_convex_radius: bool,
) {
    let s1 = Sphere::new(translation_a, radius_a);
    let s2 = Sphere::new(translation_b, radius_b);
    let wire = treat_sphere_as_point_with_convex_radius;

    draw_sphere(context, s1.get_center(), s1.get_radius(), Color::WHITE, wire);

    let mut pen_depth = EPAPenetrationDepth::default();
    let mut v = Vec3::axis_x();
    let hit = if wire {
        let (a, b) = (PointConvexSupport(translation_a), PointConvexSupport(translation_b));
        pen_depth.get_penetration_depth(&a, &s1, radius_a, &b, &s2, radius_b, 1.0e-4, f32::EPSILON, &mut v)
    } else {
        pen_depth.get_penetration_depth(&s1, &s1, 0.0, &s2, &s2, 0.0, 1.0e-4, f32::EPSILON, &mut v)
    };

    let color = if hit.is_some() { Color::RED } else { Color::GREEN };
    draw_sphere(context, s2.get_center(), s2.get_radius(), color, wire);
    draw_result(context, hit, translation_b, v);
}
