// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The samples of the menu "Shapes".

use crate::registry::{Entry, Port};

pub(crate) const SAMPLES: &[Entry] = &[
    Entry::new("SphereShapeTest", "Sphere Shape", Port::Missing, ""),
    Entry::new("BoxShapeTest", "Box Shape", Port::Missing, ""),
    Entry::new("CapsuleShapeTest", "Capsule Shape", Port::Missing, ""),
    Entry::new("TaperedCapsuleShapeTest", "Tapered Capsule Shape", Port::Missing, ""),
    Entry::new("CylinderShapeTest", "Cylinder Shape", Port::Missing, ""),
    Entry::new("TaperedCylinderShapeTest", "Tapered Cylinder Shape", Port::Missing, ""),
    Entry::new("ConvexHullShapeTest", "Convex Hull Shape", Port::Missing, ""),
    Entry::new("MeshShapeTest", "Mesh Shape", Port::Missing, ""),
    Entry::new(
        "MeshShapeUserDataTest",
        "Mesh Shape Per Triangle User Data",
        Port::Missing,
        "Shows how to store per triangle user data in a mesh shape and how to retrieve it.",
    ),
    Entry::new("HeightFieldShapeTest", "Height Field Shape", Port::Missing, ""),
    Entry::new(
        "DeformedHeightFieldShapeTest",
        "Deformed Height Field Shape",
        Port::Missing,
        "Shows how to deform a height field shape after it has been created.",
    ),
    Entry::new("StaticCompoundShapeTest", "Static Compound Shape", Port::Missing, ""),
    Entry::new("MutableCompoundShapeTest", "Mutable Compound Shape", Port::Missing, ""),
    Entry::new("TriangleShapeTest", "Triangle Shape", Port::Missing, ""),
    Entry::new("PlaneShapeTest", "Plane Shape", Port::Missing, ""),
    Entry::new("RotatedTranslatedShapeTest", "Rotated Translated Shape", Port::Missing, ""),
    Entry::new("OffsetCenterOfMassShapeTest", "Offset Center Of Mass Shape", Port::Missing, ""),
    Entry::new("EmptyShapeTest", "Empty Shape", Port::Missing, ""),
];
