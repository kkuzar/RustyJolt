// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! C++: the namespace `SoftBodyCreator` of `Utils`.

use crate::Error;
use rustyjolt_math::{JPH_PI, Vec3, degrees_to_radians};
use rustyjolt_physics::soft_body::Face;
use rustyjolt_physics::soft_body::*;

/// The attributes of a cloth when C++ gives none.
pub(super) fn cloth_attributes() -> VertexAttributes {
    VertexAttributes::new(1.0e-5, 1.0e-5, 1.0e-5, ELRAType::None, 1.0)
}

/// The attributes of a sphere when C++ gives none.
pub(super) fn sphere_attributes() -> VertexAttributes {
    VertexAttributes::new(1.0e-4, 1.0e-4, 1.0e-3, ELRAType::None, 1.0)
}

/// The default of `CreateConstraints` in C++.
const ANGLE_TOLERANCE: f32 = degrees_to_radians(8.0);

/// A square cloth with `grid_size_x * grid_size_z` points.
pub(super) fn create_cloth(
    grid_size_x: u32,
    grid_size_z: u32,
    grid_spacing: f32,
    vertex_get_inv_mass: impl Fn(u32, u32) -> f32,
    mut vertex_perturbation: impl FnMut(u32, u32) -> Vec3,
    bend_type: EBendType,
    vertex_attributes: VertexAttributes,
) -> Result<SoftBodySharedSettings, Error> {
    let offset_x = -0.5 * grid_spacing * (grid_size_x - 1) as f32;
    let offset_z = -0.5 * grid_spacing * (grid_size_z - 1) as f32;

    // Create settings
    let mut settings = SoftBodySharedSettings::default();
    for z in 0..grid_size_z {
        for x in 0..grid_size_x {
            let position = vertex_perturbation(x, z)
                + Vec3::new(offset_x + x as f32 * grid_spacing, 0.0, offset_z + z as f32 * grid_spacing);
            settings.vertices.push(SoftBodySharedSettingsVertex {
                position: position.store_float3(),
                inv_mass: vertex_get_inv_mass(x, z),
                ..Default::default()
            });
        }
    }

    // Function to get the vertex index of a point on the cloth
    let vertex_index = |x: u32, y: u32| x + y * grid_size_x;

    // Create faces
    for z in 0..grid_size_z - 1 {
        for x in 0..grid_size_x - 1 {
            let (v0, v2) = (vertex_index(x, z), vertex_index(x + 1, z + 1));
            settings.add_face(Face::new(v0, vertex_index(x, z + 1), v2, 0));
            settings.add_face(Face::new(v0, v2, vertex_index(x + 1, z), 0));
        }
    }

    // Create constraints
    settings.create_constraints(&[vertex_attributes], bend_type, ANGLE_TOLERANCE)?;

    // Optimize the settings
    settings.optimize()?;

    Ok(settings)
}

/// A cloth whose corners do not move. C++ has 30, 30 and 0.75 by default.
pub(super) fn create_cloth_with_fixated_corners(
    grid_size_x: u32,
    grid_size_z: u32,
    grid_spacing: f32,
) -> Result<SoftBodySharedSettings, Error> {
    let inv_mass = |x, z| {
        if (x == 0 || x == grid_size_x - 1) && (z == 0 || z == grid_size_z - 1) { 0.0 } else { 1.0 }
    };
    let flat = |_, _| Vec3::zero();
    create_cloth(grid_size_x, grid_size_z, grid_spacing, inv_mass, flat, EBendType::None, cloth_attributes())
}

/// A hollow sphere. C++ has a radius of 1 and 10 by 20 segments by default.
pub(super) fn create_sphere(
    radius: f32,
    num_theta: u32,
    num_phi: u32,
    bend_type: EBendType,
    vertex_attributes: VertexAttributes,
) -> Result<SoftBodySharedSettings, Error> {
    // Create settings
    let mut settings = SoftBodySharedSettings::default();

    // Create vertices
    // NOTE: This is not how you should create a soft body sphere, we explicitly use polar coordinates to make the
    // vertices unevenly distributed. Doing it this way tests the pressure algorithm as it receives non-uniform
    // triangles.
    let mut add = |theta, phi| {
        settings.vertices.push(SoftBodySharedSettingsVertex {
            position: (radius * Vec3::unit_spherical(theta, phi)).store_float3(),
            ..Default::default()
        });
    };
    add(0.0, 0.0);
    add(JPH_PI, 0.0);
    for theta in 1..num_theta - 1 {
        for phi in 0..num_phi {
            add(JPH_PI * theta as f32 / (num_theta - 1) as f32, 2.0 * JPH_PI * phi as f32 / num_phi as f32);
        }
    }

    // Function to get the vertex index of a point on the sphere
    let vertex_index = |theta: u32, phi: u32| {
        if theta == 0 {
            0
        } else if theta == num_theta - 1 {
            1
        } else {
            2 + (theta - 1) * num_phi + phi % num_phi
        }
    };

    // Create faces
    for phi in 0..num_phi {
        for theta in 0..num_theta - 2 {
            let (v0, v2) = (vertex_index(theta, phi), vertex_index(theta + 1, phi + 1));
            settings.add_face(Face::new(v0, vertex_index(theta + 1, phi), v2, 0));
            if theta > 0 {
                settings.add_face(Face::new(v0, v2, vertex_index(theta, phi + 1), 0));
            }
        }

        let (v0, v1) = (vertex_index(num_theta - 2, phi + 1), vertex_index(num_theta - 2, phi));
        settings.add_face(Face::new(v0, v1, vertex_index(num_theta - 1, 0), 0));
    }

    // Create constraints
    settings.create_constraints(&[vertex_attributes], bend_type, ANGLE_TOLERANCE)?;

    // Optimize the settings
    settings.optimize()?;

    Ok(settings)
}

/// The sphere with the default values of C++.
pub(super) fn default_sphere() -> Result<SoftBodySharedSettings, Error> {
    create_sphere(1.0, 10, 20, EBendType::None, sphere_attributes())
}
