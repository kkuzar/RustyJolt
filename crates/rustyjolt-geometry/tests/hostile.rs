// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Input that is not finite, very large or very small: GJK and EPA must end, without a panic.

use rustyjolt_geometry::*;
use rustyjolt_math::{Mat44, Quat, Vec3};
use rustyjolt_testkit::Random;
use std::cell::Cell;

/// More than the limit of a cast, which asks for 2 points per step.
const MAX_CALLS: u32 = 2_001_000;

/// Counts the calls, and fails if there are so many that the algorithm does not end.
struct Counted<'a> {
    points: Vec<Vec3>,
    calls: &'a Cell<u32>,
}

impl Support for Counted<'_> {
    fn get_support(&self, direction: Vec3) -> Vec3 {
        self.calls.set(self.calls.get() + 1);
        assert!(self.calls.get() < MAX_CALLS, "endless loop");
        PolygonConvexSupport(&self.points).get_support(direction)
    }
}

fn float(random: &mut Random, hostile: u32) -> f32 {
    const SPECIAL: [f32; 14] = [
        f32::NAN,
        f32::INFINITY,
        f32::NEG_INFINITY,
        f32::MAX,
        f32::MIN,
        1.0e30,
        -1.0e19,
        1.0e10,
        f32::MIN_POSITIVE,
        1.0e-45,
        -1.0e-20,
        -0.0,
        0.0,
        1.0,
    ];
    if random.bits() % 16 < hostile { SPECIAL[random.bits() as usize % SPECIAL.len()] } else { random.range(-1.0, 1.0) }
}

fn vec3(random: &mut Random, hostile: u32) -> Vec3 {
    Vec3::new(float(random, hostile), float(random, hostile), float(random, hostile))
}

#[test]
fn hostile_input_ends_without_panic() {
    let mut random = Random::default();
    for i in 0..200_000 {
        let hostile = [0, 1, 4, 16][i % 4];
        let r = &mut random;
        let calls = Cell::new(0);
        let mut shape = || {
            let n = 1 + r.bits() % 8;
            Counted { points: (0..n).map(|_| vec3(r, hostile)).collect(), calls: &calls }
        };
        let (a, b) = (shape(), shape());
        let (radius_a, radius_b) = (float(r, hostile).abs(), 0.0);
        let mut start = Mat44::rotation_translation(Quat::random(|| r.bits()), vec3(r, hostile));
        if hostile == 16 {
            start.set_axis_x(vec3(r, hostile));
        }
        let (origin, direction) = (vec3(r, hostile), vec3(r, hostile));
        let max_lambda = if r.bits() % 4 == 0 { float(r, hostile) } else { 1.0 };

        let mut gjk = GJKClosestPoint::default();
        gjk.intersects(&a, &b, 1.0e-4, &mut vec3(r, hostile));
        calls.set(0);
        gjk.get_closest_points(&a, &b, 1.0e-4, f32::MAX, &mut vec3(r, hostile));
        calls.set(0);
        gjk.cast_ray(origin, direction, 1.0e-4, &a, max_lambda);
        calls.set(0);
        gjk.cast_shape(start, direction, 1.0e-4, &a, &b, max_lambda);
        calls.set(0);

        let mut epa = EPAPenetrationDepth::default();
        epa.set_continue_cast(i % 8 < 4);
        let mut v = vec3(r, hostile);
        if v.is_near_zero(1.0e-12) {
            v = Vec3::axis_x();
        }
        let add_a = AddConvexRadius { object: &a, radius: radius_a };
        epa.get_penetration_depth(&a, &add_a, radius_a, &b, &b, radius_b, 1.0e-4, 1.0e-4, &mut v);
        calls.set(0);
        epa.cast_shape(start, direction, 1.0e-4, 1.0e-4, &a, &b, radius_a, radius_b, true, max_lambda);
        calls.set(0);
    }
}

/// Long boxes that fly onto a slope of 45 degrees: with `continue_cast` each one stops where its edge meets the slope, but
/// without, as in C++, some stop up to 44 cm early.
#[test]
fn continue_cast_reaches_the_slope() {
    let edge = |x, y| [Vec3::new(x, y, -4.0), Vec3::new(x, y, 4.0)];
    let third = 1.0 / 3.0;
    let slope = [edge(-third, -2.0 * third), edge(2.0 * third, third), edge(-third, third)].concat();
    let mut early = [0, 0];
    for r in [0.05, 0.1875, 0.3125, 0.45] {
        let cube = AABox::from_two_points(Vec3::new(-r, -r, -4.0), Vec3::new(r, r, 4.0));
        for (i, dx) in (0..40).flat_map(|i| (-12..=12).map(move |dx| (i as f32, dx as f32 / 4.0))) {
            let at = i * 0.02 - 0.4;
            let direction = Vec3::new(dx, 9.0, 0.0);
            // the edge is at the slope after 7/9 of the way
            let start = Vec3::new(at + r + 0.5 - third, at - r - 0.5 + third, 0.0);
            let start = Mat44::translation(start - 7.0 / 9.0 * direction);
            for (continue_cast, early) in [false, true].into_iter().zip(&mut early) {
                let mut gjk = GJKClosestPoint::default();
                gjk.set_continue_cast(continue_cast);
                let slope = PolygonConvexSupport(&slope);
                let hit = gjk.cast_shape_with_radius(start, direction, 1.0e-5, &cube, &slope, 0.0, 0.0, 1.0);
                let lambda = hit.expect("the box flies onto the slope").lambda;
                *early += u32::from((lambda - 7.0 / 9.0).abs() * direction.length() > 0.002);
            }
        }
    }
    assert!(early[0] > 0 && early[1] == 0, "{early:?} of 4000 are early");
}
