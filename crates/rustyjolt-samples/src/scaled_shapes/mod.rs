// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The samples of the menu "Scaled Shapes".

use crate::registry::{Entry, Port};

pub(crate) const SAMPLES: &[Entry] = &[
    Entry::new("ScaledSphereShapeTest", "Sphere Shape", Port::Missing, ""),
    Entry::new("ScaledBoxShapeTest", "Box Shape", Port::Missing, ""),
    Entry::new("ScaledCapsuleShapeTest", "Capsule Shape", Port::Missing, ""),
    Entry::new("ScaledTaperedCapsuleShapeTest", "Tapered Capsule Shape", Port::Missing, ""),
    Entry::new("ScaledCylinderShapeTest", "Cylinder Shape", Port::Missing, ""),
    Entry::new("ScaledTaperedCylinderShapeTest", "Tapered Cylinder Shape", Port::Missing, ""),
    Entry::new("ScaledConvexHullShapeTest", "Convex Hull Shape", Port::Missing, ""),
    Entry::new("ScaledMeshShapeTest", "Mesh Shape", Port::Missing, ""),
    Entry::new("ScaledHeightFieldShapeTest", "Height Field Shape", Port::Missing, ""),
    Entry::new("ScaledStaticCompoundShapeTest", "Static Compound Shape", Port::Missing, ""),
    Entry::new("ScaledMutableCompoundShapeTest", "Mutable Compound Shape", Port::Missing, ""),
    Entry::new("ScaledTriangleShapeTest", "Triangle Shape", Port::Missing, ""),
    Entry::new("ScaledPlaneShapeTest", "Plane Shape", Port::Missing, ""),
    Entry::new("ScaledOffsetCenterOfMassShapeTest", "Offset Center Of Mass Shape", Port::Missing, ""),
    Entry::new(
        "DynamicScaledShape",
        "Dynamic Scaled Shape",
        Port::Missing,
        "Demonstrates how you can scale a shape dynamically while a body is being simulated.",
    ),
];
