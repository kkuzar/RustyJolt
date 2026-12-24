// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The samples of the menu "Scaled Shapes".

mod dynamic_scaled_shape;
mod scaled_box_shape;
mod scaled_capsule_shape;
mod scaled_convex_hull_shape;
mod scaled_cylinder_shape;
mod scaled_height_field_shape;
mod scaled_mesh_shape;
mod scaled_mutable_compound_shape;
mod scaled_offset_center_of_mass_shape;
mod scaled_plane_shape;
mod scaled_sphere_shape;
mod scaled_static_compound_shape;
mod scaled_tapered_capsule_shape;
mod scaled_tapered_cylinder_shape;
mod scaled_triangle_shape;

use crate::registry::{Entry, Port};

pub(crate) const SAMPLES: &[Entry] = &[
    Entry::new(
        "ScaledSphereShapeTest",
        "Sphere Shape",
        Port::Equal(|| Box::<scaled_sphere_shape::ScaledSphereShapeTest>::default()),
        "",
    ),
    Entry::new(
        "ScaledBoxShapeTest",
        "Box Shape",
        Port::Equal(|| Box::<scaled_box_shape::ScaledBoxShapeTest>::default()),
        "",
    ),
    Entry::new(
        "ScaledCapsuleShapeTest",
        "Capsule Shape",
        Port::Equal(|| Box::<scaled_capsule_shape::ScaledCapsuleShapeTest>::default()),
        "",
    ),
    Entry::new(
        "ScaledTaperedCapsuleShapeTest",
        "Tapered Capsule Shape",
        Port::Equal(|| Box::<scaled_tapered_capsule_shape::ScaledTaperedCapsuleShapeTest>::default()),
        "",
    ),
    Entry::new(
        "ScaledCylinderShapeTest",
        "Cylinder Shape",
        Port::Equal(|| Box::<scaled_cylinder_shape::ScaledCylinderShapeTest>::default()),
        "",
    ),
    Entry::new(
        "ScaledTaperedCylinderShapeTest",
        "Tapered Cylinder Shape",
        Port::Equal(|| Box::<scaled_tapered_cylinder_shape::ScaledTaperedCylinderShapeTest>::default()),
        "",
    ),
    Entry::new(
        "ScaledConvexHullShapeTest",
        "Convex Hull Shape",
        Port::Equal(|| Box::<scaled_convex_hull_shape::ScaledConvexHullShapeTest>::default()),
        "",
    ),
    Entry::new(
        "ScaledMeshShapeTest",
        "Mesh Shape",
        Port::Equal(|| Box::<scaled_mesh_shape::ScaledMeshShapeTest>::default()),
        "",
    ),
    Entry::new(
        "ScaledHeightFieldShapeTest",
        "Height Field Shape",
        Port::Equal(|| Box::<scaled_height_field_shape::ScaledHeightFieldShapeTest>::default()),
        "",
    ),
    Entry::new(
        "ScaledStaticCompoundShapeTest",
        "Static Compound Shape",
        Port::Equal(|| Box::<scaled_static_compound_shape::ScaledStaticCompoundShapeTest>::default()),
        "",
    ),
    Entry::new(
        "ScaledMutableCompoundShapeTest",
        "Mutable Compound Shape",
        Port::Equal(|| Box::<scaled_mutable_compound_shape::ScaledMutableCompoundShapeTest>::default()),
        "",
    ),
    Entry::new(
        "ScaledTriangleShapeTest",
        "Triangle Shape",
        Port::Equal(|| Box::<scaled_triangle_shape::ScaledTriangleShapeTest>::default()),
        "",
    ),
    Entry::new(
        "ScaledPlaneShapeTest",
        "Plane Shape",
        Port::Equal(|| Box::<scaled_plane_shape::ScaledPlaneShapeTest>::default()),
        "",
    ),
    Entry::new(
        "ScaledOffsetCenterOfMassShapeTest",
        "Offset Center Of Mass Shape",
        Port::Equal(|| Box::<scaled_offset_center_of_mass_shape::ScaledOffsetCenterOfMassShapeTest>::default()),
        "",
    ),
    Entry::new(
        "DynamicScaledShape",
        "Dynamic Scaled Shape",
        Port::Equal(|| Box::<dynamic_scaled_shape::DynamicScaledShape>::default()),
        "Demonstrates how you can scale a shape dynamically while a body is being simulated.",
    ),
];
