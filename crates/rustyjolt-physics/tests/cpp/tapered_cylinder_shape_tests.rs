// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::common::{Approx, assert_approx};
use rustyjolt_math::{JPH_PI, Vec3, square};
use rustyjolt_physics::*;

/// Creates the shape with this density and user data.
fn create(mut settings: TaperedCylinderShapeSettings) -> Shape {
    settings.base.density = 1234.0;
    settings.base_mut().user_data = 5678;
    let shape = settings.create().unwrap();
    assert_eq!(shape.get_user_data(), 5678);
    shape
}

// CPP: TaperedCylinderShapeTests::TestConstruction
#[test]
fn construction() {
    // Regular tapered cylinder
    let shape = create(TaperedCylinderShapeSettings::new(2.0, 1.0, 3.0, 0.01, None));
    let tapered = shape.as_tapered_cylinder().unwrap();
    assert_eq!(tapered.get_top_radius(), 1.0);
    assert_eq!(tapered.get_bottom_radius(), 3.0);
    assert_eq!(tapered.get_half_height(), 2.0);
    assert_eq!(tapered.get_convex_radius(), 0.01);
    assert_eq!(tapered.base.density, 1234.0);

    // Equal radii turns into a cylinder
    let shape = create(TaperedCylinderShapeSettings::new(2.0, 1.0, 1.0, 0.01, None));
    let cylinder = shape.as_cylinder().unwrap();
    assert_eq!(cylinder.get_radius(), 1.0);
    assert_eq!(cylinder.get_half_height(), 2.0);
    assert_eq!(cylinder.get_convex_radius(), 0.01);
    assert_eq!(cylinder.base.density, 1234.0);
}

// CPP: TaperedCylinderShapeTests::TestMassAndInertia
#[test]
fn mass_and_inertia() {
    const DENSITY: f32 = 3.0;
    const RADIUS: f32 = 5.0;
    const HEIGHT: f32 = 7.0;

    let [cylinder1, cylinder2] = [(RADIUS, 0.0), (0.0, RADIUS)].map(|(top_radius, bottom_radius)| {
        let mut settings = TaperedCylinderShapeSettings::new(0.5 * HEIGHT, top_radius, bottom_radius, 0.0, None);
        settings.base.density = DENSITY;
        TaperedCylinderShape::from_settings(&settings).unwrap()
    });

    // Check accessors
    assert_eq!(cylinder1.get_top_radius(), RADIUS);
    assert_eq!(cylinder1.get_bottom_radius(), 0.0);
    assert_eq!(cylinder1.get_convex_radius(), 0.0);
    assert_approx!(cylinder1.get_half_height(), 0.5 * HEIGHT);

    let m1 = cylinder1.get_mass_properties();
    let m2 = cylinder2.get_mass_properties();

    // Mass/inertia is the same for both shapes because they are mirrored versions (inertia is calculated from COM)
    assert_approx!(m1.mass, m2.mass);
    assert!(m1.inertia.is_close(m2.inertia, 1.0e-12));

    // Center of mass for a cone is at 1/4 h (if cone runs from -h/2 to h/2)
    // See: https://www.miniphysics.com/uy1-centre-of-mass-of-a-cone.html
    let expected_com = Vec3::new(0.0, HEIGHT / 4.0, 0.0);
    assert_approx!(cylinder1.get_center_of_mass(), expected_com);
    assert_approx!(cylinder2.get_center_of_mass(), -expected_com);

    // Mass of cone
    let expected_mass = DENSITY * JPH_PI * square(RADIUS) * HEIGHT / 3.0;
    assert_approx!(expected_mass, m1.mass);

    // Inertia of cone (according to https://en.wikipedia.org/wiki/List_of_moments_of_inertia)
    let expected_inertia_xx = expected_mass * (3.0 / 20.0 * square(RADIUS) + 3.0 / 80.0 * square(HEIGHT));
    let expected_inertia_yy = expected_mass * (3.0 / 10.0 * square(RADIUS));
    let inertia = m1.inertia.get_diagonal3();
    assert_approx!(expected_inertia_xx, inertia[0], 1.0e-3);
    assert_approx!(expected_inertia_yy, inertia[1], 1.0e-3);
    assert_approx!(expected_inertia_xx, inertia[2], 1.0e-3);
}

// CPP: TaperedCylinderShapeTests::TestCollidePoint
#[test]
fn collide_point() {
    const TOP_RADIUS: f32 = 3.0;
    const BOTTOM_RADIUS: f32 = 5.0;
    const HALF_HEIGHT: f32 = 3.5;
    const EPSILON: f32 = 1.0e-3;

    let settings =
        TaperedCylinderShapeSettings::new(HALF_HEIGHT, TOP_RADIUS, BOTTOM_RADIUS, DEFAULT_CONVEX_RADIUS, None);
    let shape = settings.create().unwrap();
    let test = |x, y, z, expected| {
        let mut collector = AllHitCollisionCollector::default();
        let point = Vec3::new(x, y, z) - shape.get_center_of_mass();
        shape.collide_point(point, SubShapeIDCreator::default(), &mut collector, ShapeFilterArg::default());
        assert_eq!(collector.hits.len(), expected);
    };

    test(0.0, 0.0, 0.0, 1);

    // Top plane
    test(0.0, HALF_HEIGHT - EPSILON, 0.0, 1);
    test(0.0, HALF_HEIGHT + EPSILON, 0.0, 0);

    // Bottom plane
    test(0.0, -HALF_HEIGHT + EPSILON, 0.0, 1);
    test(0.0, -HALF_HEIGHT - EPSILON, 0.0, 0);

    // COM plane
    test(0.5 * (TOP_RADIUS + BOTTOM_RADIUS) - EPSILON, 0.0, 0.0, 1);
    test(0.5 * (TOP_RADIUS + BOTTOM_RADIUS) + EPSILON, 0.0, 0.0, 0);

    // At quarter h above COM plane
    let h = 0.5 * HALF_HEIGHT;
    let r = BOTTOM_RADIUS + (TOP_RADIUS - BOTTOM_RADIUS) * (h + HALF_HEIGHT) / (2.0 * HALF_HEIGHT);
    test(0.0, h, r - EPSILON, 1);
    test(0.0, h, r + EPSILON, 0);
}
