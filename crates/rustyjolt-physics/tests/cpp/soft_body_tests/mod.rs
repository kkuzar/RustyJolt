// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The helpers of `Physics/SoftBodyTests.cpp`.

#![allow(dead_code)] // Until the test cases are ported

mod s7;

use rustyjolt_math::{Float3, Mat44, RVec3};
use rustyjolt_physics::BodyRef;
use rustyjolt_physics::soft_body::{
    EBendType, ELRAType, Face, InvBind, RodBendTwist, RodStretchShear, SkinWeight, Skinned, SoftBodySharedSettings,
    SoftBodySharedSettingsVertex, VertexAttributes, Volume,
};

fn vertex(x: f32, y: f32, z: f32, inv_mass: f32) -> SoftBodySharedSettingsVertex {
    SoftBodySharedSettingsVertex::new(Float3::new(x, y, z), Float3::default(), inv_mass)
}

/// A cloth in the XZ plane with the face normals up.
fn create_cloth(
    num_x: u32,
    num_z: u32,
    spacing: f32,
    inv_mass: impl Fn(u32, u32) -> f32,
    attributes: VertexAttributes,
    bend_type: EBendType,
) -> SoftBodySharedSettings {
    let mut settings = SoftBodySharedSettings::default();
    let offset = |n: u32| -0.5 * spacing * (n - 1) as f32;
    for z in 0..num_z {
        for x in 0..num_x {
            let (px, pz) = (offset(num_x) + spacing * x as f32, offset(num_z) + spacing * z as f32);
            settings.vertices.push(vertex(px, 0.0, pz, inv_mass(x, z)));
        }
    }
    let index = |x: u32, z: u32| x + z * num_x;
    for z in 0..num_z - 1 {
        for x in 0..num_x - 1 {
            settings.add_face(Face::new(index(x, z), index(x, z + 1), index(x + 1, z), 0));
            settings.add_face(Face::new(index(x + 1, z), index(x, z + 1), index(x + 1, z + 1), 0));
        }
    }
    settings.create_constraints(&[attributes], bend_type, 8.0_f32.to_radians()).unwrap();
    settings
}

/// An L shaped chain of Cosserat rods with the first vertex fixed. The last rod points backwards.
fn create_rod_chain() -> SoftBodySharedSettings {
    let mut settings = SoftBodySharedSettings::default();
    for (i, [x, y]) in (0..).zip([[0.0, 0.0], [0.0, -1.0], [0.0, -2.0], [1.0, -2.0], [2.0, -2.0]]) {
        settings.vertices.push(vertex(x, y, 0.0, if i == 0 { 0.0 } else { 1.0 }));
    }
    let rods = [[0, 1], [1, 2], [2, 3], [4, 3]];
    settings.rod_stretch_shear_constraints = rods.map(|[a, b]| RodStretchShear::new(a, b, 0.0)).to_vec();
    settings.rod_bend_twist_constraints = (0..3).map(|i| RodBendTwist::new(i, i + 1, 0.0)).collect();
    settings.calculate_rod_properties().unwrap();
    settings
}

/// The world space position of a vertex.
fn get_vertex_position(body: BodyRef, index: u32) -> RVec3 {
    body.get_center_of_mass_transform() * body.get_soft_body().unwrap().get_vertex(index).position
}

/// Checks that two settings have the same public data.
fn check_settings_equal(lhs: &SoftBodySharedSettings, rhs: &SoftBodySharedSettings) {
    assert_eq!(lhs.vertices, rhs.vertices);
    assert_eq!(lhs.faces, rhs.faces);
    assert_eq!(lhs.edge_constraints, rhs.edge_constraints);
    assert_eq!(lhs.dihedral_bend_constraints, rhs.dihedral_bend_constraints);
    assert_eq!(lhs.volume_constraints, rhs.volume_constraints);
    assert_eq!(lhs.skinned_constraints, rhs.skinned_constraints);
    assert_eq!(lhs.inv_bind_matrices, rhs.inv_bind_matrices);
    assert_eq!(lhs.lra_constraints, rhs.lra_constraints);
    assert_eq!(lhs.rod_stretch_shear_constraints, rhs.rod_stretch_shear_constraints);
    assert_eq!(lhs.rod_bend_twist_constraints, rhs.rod_bend_twist_constraints);
    assert_eq!(lhs.materials.len(), rhs.materials.len());
}

/// Settings with all constraint types.
fn create_settings_with_all_constraint_types() -> SoftBodySharedSettings {
    const NUM_X: u32 = 6;
    const NUM_Z: u32 = 6;
    // The first row is kinematic
    let attributes = VertexAttributes::new(1.0e-4, 1.0e-4, 1.0e-3, ELRAType::EuclideanDistance, 1.1);
    let inv_mass = |_, z| if z == 0 { 0.0 } else { 1.0 };
    let mut settings = create_cloth(NUM_X, NUM_Z, 0.2, inv_mass, attributes, EBendType::Dihedral);

    settings.volume_constraints.push(Volume::new(1, 2, NUM_X + 1, 2 * NUM_X + 1, 1.0e-4));
    settings.calculate_volume_constraint_volumes().unwrap();

    // Skinned constraints for the last row
    settings.inv_bind_matrices.push(InvBind::new(0, Mat44::identity()));
    for x in 0..NUM_X {
        let mut skinned = Skinned::new(x + (NUM_Z - 1) * NUM_X, 0.1, 0.05, 10.0);
        skinned.weights[0] = SkinWeight::new(0, 1.0);
        settings.skinned_constraints.push(skinned);
    }
    settings.calculate_skinned_constraint_normals().unwrap();

    // Rods along the second row
    for x in 0..NUM_X - 1 {
        settings.rod_stretch_shear_constraints.push(RodStretchShear::new(x + NUM_X, x + 1 + NUM_X, 1.0e-4));
        if x > 0 {
            settings.rod_bend_twist_constraints.push(RodBendTwist::new(x - 1, x, 1.0e-3));
        }
    }
    settings.calculate_rod_properties().unwrap();

    settings.optimize().unwrap();
    settings
}
