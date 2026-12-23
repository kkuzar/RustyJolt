// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The samples of the menu "Shapes".

mod box_shape;
mod capsule_shape;
mod convex_hull_shape;
mod cylinder_shape;
mod deformed_height_field_shape;
mod empty_shape;
mod height_field_shape;
mod mesh_shape;
mod mesh_shape_user_data;
mod mutable_compound_shape;
mod offset_center_of_mass_shape;
mod plane_shape;
mod rotated_translated_shape;
mod sphere_shape;
mod static_compound_shape;
mod tapered_capsule_shape;
mod tapered_cylinder_shape;
mod triangle_shape;

use crate::registry::{Entry, Port};

pub(crate) const SAMPLES: &[Entry] = &[
    Entry::new("SphereShapeTest", "Sphere Shape", Port::Equal(|| Box::<sphere_shape::SphereShapeTest>::default()), ""),
    Entry::new("BoxShapeTest", "Box Shape", Port::Equal(|| Box::<box_shape::BoxShapeTest>::default()), ""),
    Entry::new(
        "CapsuleShapeTest",
        "Capsule Shape",
        Port::Equal(|| Box::<capsule_shape::CapsuleShapeTest>::default()),
        "",
    ),
    Entry::new(
        "TaperedCapsuleShapeTest",
        "Tapered Capsule Shape",
        Port::Equal(|| Box::<tapered_capsule_shape::TaperedCapsuleShapeTest>::default()),
        "",
    ),
    Entry::new(
        "CylinderShapeTest",
        "Cylinder Shape",
        Port::Equal(|| Box::<cylinder_shape::CylinderShapeTest>::default()),
        "",
    ),
    Entry::new(
        "TaperedCylinderShapeTest",
        "Tapered Cylinder Shape",
        Port::Equal(|| Box::<tapered_cylinder_shape::TaperedCylinderShapeTest>::default()),
        "",
    ),
    Entry::new(
        "ConvexHullShapeTest",
        "Convex Hull Shape",
        Port::Equal(|| Box::<convex_hull_shape::ConvexHullShapeTest>::default()),
        "",
    ),
    Entry::new("MeshShapeTest", "Mesh Shape", Port::Equal(|| Box::<mesh_shape::MeshShapeTest>::default()), ""),
    Entry::new(
        "MeshShapeUserDataTest",
        "Mesh Shape Per Triangle User Data",
        Port::Equal(|| Box::<mesh_shape_user_data::MeshShapeUserDataTest>::default()),
        "Shows how to store per triangle user data in a mesh shape and how to retrieve it.",
    ),
    Entry::new(
        "HeightFieldShapeTest",
        "Height Field Shape",
        Port::Equal(|| Box::<height_field_shape::HeightFieldShapeTest>::default()),
        "",
    ),
    Entry::new(
        "DeformedHeightFieldShapeTest",
        "Deformed Height Field Shape",
        Port::Equal(|| Box::<deformed_height_field_shape::DeformedHeightFieldShapeTest>::default()),
        "Shows how to deform a height field shape after it has been created.",
    ),
    Entry::new(
        "StaticCompoundShapeTest",
        "Static Compound Shape",
        Port::Equal(|| Box::<static_compound_shape::StaticCompoundShapeTest>::default()),
        "",
    ),
    Entry::new(
        "MutableCompoundShapeTest",
        "Mutable Compound Shape",
        Port::Equal(|| Box::<mutable_compound_shape::MutableCompoundShapeTest>::default()),
        "",
    ),
    Entry::new(
        "TriangleShapeTest",
        "Triangle Shape",
        Port::Equal(|| Box::<triangle_shape::TriangleShapeTest>::default()),
        "",
    ),
    Entry::new("PlaneShapeTest", "Plane Shape", Port::Equal(|| Box::<plane_shape::PlaneShapeTest>::default()), ""),
    Entry::new(
        "RotatedTranslatedShapeTest",
        "Rotated Translated Shape",
        Port::Equal(|| Box::<rotated_translated_shape::RotatedTranslatedShapeTest>::default()),
        "",
    ),
    Entry::new(
        "OffsetCenterOfMassShapeTest",
        "Offset Center Of Mass Shape",
        Port::Equal(|| Box::<offset_center_of_mass_shape::OffsetCenterOfMassShapeTest>::default()),
        "",
    ),
    Entry::new("EmptyShapeTest", "Empty Shape", Port::Equal(|| Box::<empty_shape::EmptyShapeTest>::default()), ""),
];
