// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The samples of the menu "Soft Body".

use crate::registry::{Entry, Port};

pub(crate) const SAMPLES: &[Entry] = &[
    Entry::new(
        "SoftBodyShapesTest",
        "Soft Body vs Shapes",
        Port::Missing,
        "Shows interaction between various collision shapes and soft bodies.",
    ),
    Entry::new(
        "SoftBodyVsFastMovingTest",
        "Soft Body vs Fast Moving",
        Port::Missing,
        "Shows interaction between a fast moving (CCD) object and a soft body.",
    ),
    Entry::new(
        "SoftBodyFrictionTest",
        "Soft Body Friction",
        Port::Missing,
        "Tests soft bodies with various values for friction. Note that this has very little effect.",
    ),
    Entry::new(
        "SoftBodyRestitutionTest",
        "Soft Body Restitution",
        Port::Missing,
        "Tests soft bodies with various values for restitution. Note that this has very little effect.",
    ),
    Entry::new(
        "SoftBodyPressureTest",
        "Soft Body Pressure",
        Port::Missing,
        "Tests soft bodies with various values for internal pressure.",
    ),
    Entry::new(
        "SoftBodyGravityFactorTest",
        "Soft Body Gravity Factor",
        Port::Missing,
        "Shows soft bodies with various gravity factor values.",
    ),
    Entry::new(
        "SoftBodyForceTest",
        "Soft Body Force",
        Port::Missing,
        "Shows how to apply a global force to a soft body.",
    ),
    Entry::new(
        "SoftBodyKinematicTest",
        "Soft Body Kinematic",
        Port::Missing,
        "Shows how to make a soft body vertex kinematic and control it.",
    ),
    Entry::new(
        "SoftBodyUpdatePositionTest",
        "Soft Body Update Position",
        Port::Missing,
        "This test tests soft bodies with and without 'update position' and 'make rotation identity'.\nThe labels of the bodies that don't update their position will stay in place.\nIf you turn on 'Draw Bounding Boxes' then you will see that the cubes that with 'make rotation identity' have a smaller bounding box.",
    ),
    Entry::new(
        "SoftBodyStressTest",
        "Soft Body Stress Test",
        Port::Missing,
        "Stresses the soft body system by creating a large number of soft bodies / a soft body with many vertices.",
    ),
    Entry::new(
        "SoftBodyVertexRadiusTest",
        "Soft Body Vertex Radius Test",
        Port::Missing,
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
