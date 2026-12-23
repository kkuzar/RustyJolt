// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::common::{Approx, assert_approx};
use crate::physics_step_listener_tests::physics_test_context::PhysicsTestContext;
use crate::test_layers::layers;
use rustyjolt_math::{Mat44, Quat, RVec3, Vec3, square};
use rustyjolt_physics::*;

/// Test that small but valid inertia is not replaced by the fallback inertia (see: #2220)
// CPP: PhysicsTests::TestPhysicsSmallInertia
#[test]
fn physics_small_inertia() {
    let c = PhysicsTestContext::new(1.0 / 60.0, 1);
    let create =
        |settings: &BodyCreationSettings| c.system.get_body_interface().create_body_without_id(settings).unwrap();
    /// The inverse inertia is that of this diagonal.
    fn check_inertia(body: BodyRef, diagonal: Vec3) {
        let product = body.get_local_space_inverse_inertia() * Mat44::scale(diagonal);
        assert!(product.is_close(Mat44::identity(), square(1.0e-5)));
    }

    // A cylinder of 9 mm high with a radius of 5 mm and a mass of 4 g
    let (half_height, radius, mass) = (0.0045, 0.005, 0.004);
    let inertia_xz = mass * (3.0 * square(radius) + square(2.0 * half_height)) / 12.0;
    let inertia_y = 0.5 * mass * square(radius);

    // Calculate inertia of the cylinder
    let shape = CylinderShapeSettings::new(half_height, radius, 0.2 * radius, None).create().unwrap();
    let mut settings =
        BodyCreationSettings::new(shape, RVec3::zero(), Quat::identity(), EMotionType::Dynamic, layers::MOVING);
    settings.override_mass_properties = EOverrideMassProperties::CalculateInertia;
    settings.mass_properties_override.mass = mass;
    let b1 = create(&settings);
    assert_approx!(b1.as_ref().get_inverse_mass(), 1.0 / mass);
    check_inertia(b1.as_ref(), Vec3::new(inertia_xz, inertia_y, inertia_xz));

    // Provide the inertia directly (values similar to a finger link of a robot hand)
    let mass = 0.01;
    let diagonal = Vec3::new(3.0e-7, 2.0e-7, 1.0e-7);
    settings.override_mass_properties = EOverrideMassProperties::MassAndInertiaProvided;
    settings.mass_properties_override = MassProperties { mass, inertia: Mat44::scale(diagonal) };
    let b2 = create(&settings);
    assert_approx!(b2.as_ref().get_inverse_mass(), 1.0 / mass);
    check_inertia(b2.as_ref(), diagonal);

    // Degenerate inertia should still fall back to the inertia of a sphere with radius 1
    settings.mass_properties_override.inertia = Mat44::scale_uniform(1.0e-12 * mass);
    let b3 = create(&settings);
    assert_approx!(b3.as_ref().get_inverse_inertia_diagonal(), Vec3::replicate(2.5 / mass));
    assert!(b3.as_ref().get_inertia_rotation().is_close(Quat::identity(), 1.0e-12));
}
