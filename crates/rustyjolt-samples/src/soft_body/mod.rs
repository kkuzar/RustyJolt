// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The samples of the menu "Soft Body".

mod soft_body_creator;
mod soft_body_force_test;
mod soft_body_friction_test;
mod soft_body_gravity_factor_test;
mod soft_body_kinematic_test;
mod soft_body_pressure_test;
mod soft_body_restitution_test;
mod soft_body_shapes_test;
mod soft_body_stress_test;
mod soft_body_update_position_test;
mod soft_body_vertex_radius_test;
mod soft_body_vs_fast_moving_test;

use crate::registry::{Entry, Port};

pub(crate) const SAMPLES: &[Entry] = &[
    Entry::new(
        "SoftBodyShapesTest",
        "Soft Body vs Shapes",
        Port::Equal(|| Box::<soft_body_shapes_test::SoftBodyShapesTest>::default()),
        "Shows interaction between various collision shapes and soft bodies.",
    ),
    Entry::new(
        "SoftBodyVsFastMovingTest",
        "Soft Body vs Fast Moving",
        Port::Equal(|| Box::<soft_body_vs_fast_moving_test::SoftBodyVsFastMovingTest>::default()),
        "Shows interaction between a fast moving (CCD) object and a soft body.",
    ),
    Entry::new(
        "SoftBodyFrictionTest",
        "Soft Body Friction",
        Port::Equal(|| Box::<soft_body_friction_test::SoftBodyFrictionTest>::default()),
        "Tests soft bodies with various values for friction. Note that this has very little effect.",
    ),
    Entry::new(
        "SoftBodyRestitutionTest",
        "Soft Body Restitution",
        Port::Equal(|| Box::<soft_body_restitution_test::SoftBodyRestitutionTest>::default()),
        "Tests soft bodies with various values for restitution. Note that this has very little effect.",
    ),
    Entry::new(
        "SoftBodyPressureTest",
        "Soft Body Pressure",
        Port::Equal(|| Box::<soft_body_pressure_test::SoftBodyPressureTest>::default()),
        "Tests soft bodies with various values for internal pressure.",
    ),
    Entry::new(
        "SoftBodyGravityFactorTest",
        "Soft Body Gravity Factor",
        Port::Equal(|| Box::<soft_body_gravity_factor_test::SoftBodyGravityFactorTest>::default()),
        "Shows soft bodies with various gravity factor values.",
    ),
    Entry::new(
        "SoftBodyForceTest",
        "Soft Body Force",
        Port::Equal(|| Box::<soft_body_force_test::SoftBodyForceTest>::default()),
        "Shows how to apply a global force to a soft body.",
    ),
    Entry::new(
        "SoftBodyKinematicTest",
        "Soft Body Kinematic",
        Port::Equal(|| Box::<soft_body_kinematic_test::SoftBodyKinematicTest>::default()),
        "Shows how to make a soft body vertex kinematic and control it.",
    ),
    Entry::new(
        "SoftBodyUpdatePositionTest",
        "Soft Body Update Position",
        Port::Equal(|| Box::<soft_body_update_position_test::SoftBodyUpdatePositionTest>::default()),
        "This test tests soft bodies with and without 'update position' and 'make rotation identity'.\nThe labels of the bodies that don't update their position will stay in place.\nIf you turn on 'Draw Bounding Boxes' then you will see that the cubes that with 'make rotation identity' have a smaller bounding box.",
    ),
    Entry::new(
        "SoftBodyStressTest",
        "Soft Body Stress Test",
        Port::Equal(|| Box::<soft_body_stress_test::SoftBodyStressTest>::default()),
        "Stresses the soft body system by creating a large number of soft bodies / a soft body with many vertices.",
    ),
    Entry::new(
        "SoftBodyVertexRadiusTest",
        "Soft Body Vertex Radius Test",
        Port::Equal(|| Box::<soft_body_vertex_radius_test::SoftBodyVertexRadiusTest>::default()),
        "Shows how you can use the vertex radius of a soft body to prevent z-fighting while rendering it.",
    ),
    Entry::new(
        "SoftBodyContactListenerTest",
        "Soft Body Contact Listener",
        Port::Missing,
        "Shows how to use contact listeners for soft bodies to affect the simulation.",
    ),
    Entry::new(
        "SoftBodyCustomUpdateTest",
        "Soft Body Custom Update",
        Port::Missing,
        "Shows how you can update a soft body outside of the main physics simulation step.",
    ),
    Entry::new(
        "SoftBodyLRAConstraintTest",
        "Soft Body LRA Constraint",
        Port::Missing,
        "Shows the effect of Long Range Attachment (LRA) constraints in a soft body which can help reduce cloth stretching.",
    ),
    Entry::new(
        "SoftBodyBendConstraintTest",
        "Soft Body Bend Constraint",
        Port::Missing,
        "Shows the effect of bend constraint type in a soft body.",
    ),
    Entry::new(
        "SoftBodySkinnedConstraintTest",
        "Soft Body Skinned Constraint",
        Port::Missing,
        "Shows how to attach a soft body to a skinned mesh and control the animation.",
    ),
    Entry::new(
        "SoftBodyCosseratRodConstraintTest",
        "Soft Body Cosserat Rod Constraint",
        Port::Missing,
        "Shows the effect of Cosserat rod constraints in a soft body that control bend, twist and shear between particles.",
    ),
    Entry::new(
        "SoftBodySensorTest",
        "Soft Body vs Sensor",
        Port::Missing,
        "Shows interaction between a soft body and a sensor.",
    ),
];
