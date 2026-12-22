// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use rustyjolt_core::insertion_sort;
use rustyjolt_math::*;
use rustyjolt_stream::{binary_state, rtti};

/// The mass and inertia of a body, used only to create one.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct MassProperties {
    /// The mass (kg).
    pub mass: f32,
    /// The inertia tensor (kg m^2).
    pub inertia: Mat44,
}

binary_state!(MassProperties { mass, inertia });
rtti!(MassProperties, "MassProperties" { "mMass": mass, "mInertia": inertia });

impl MassProperties {
    /// Splits the inertia tensor into `R * D * R^-1`: a right-handed rotation `R` and the diagonal of `D`, largest value
    /// first. `None` when the eigenvalues cannot be found, for example with a NaN outside the
    /// diagonal.
    pub fn decompose_principal_moments_of_inertia(&self) -> Option<(Mat44, Vec3)> {
        // See: https://en.wikipedia.org/wiki/Eigendecomposition_of_a_matrix
        let mut inertia = Matrix::<3, 3>::zero();
        inertia.copy_part(&self.inertia, 0, 0, 3, 3, 0, 0);
        let mut eigen_vec = Matrix::<3, 3>::identity();
        let mut eigen_val = Vector::<3>::zero();
        if !eigen_value_symmetric(&inertia, &mut eigen_vec, &mut eigen_val) {
            return None;
        }

        // The biggest value goes first
        let mut indices = [0, 1, 2];
        insertion_sort(&mut indices, |&left, &right| eigen_val[left] > eigen_val[right]);

        let mut rotation = Mat44::identity();
        let mut diagonal = Vec3::zero();
        for (i, index) in indices.into_iter().enumerate() {
            let [x, y, z] = eigen_vec.get_column(index).0;
            rotation.set_column3(i, Vec3::new(x, y, z));
            diagonal.set_component(i, eigen_val[index]);
        }

        // Make the rotation right handed
        if rotation.get_axis_x().cross(rotation.get_axis_y()).dot(rotation.get_axis_z()) < 0.0 {
            rotation.set_axis_z(-rotation.get_axis_z());
        }

        // The error of each axis must be a small fraction of its inertia
        if cfg!(debug_assertions) {
            let new_inertia = rotation * Mat44::scale(diagonal) * rotation.inversed();
            for i in 0..3 {
                let column = self.inertia.get_column3(i);
                debug_assert!(new_inertia.get_column3(i).is_close(column, column.length_sq() * 1.0e-10));
            }
        }

        Some((rotation, diagonal))
    }

    /// Sets the mass and inertia of a box with edges `box_size`.
    pub fn set_mass_and_inertia_of_solid_box(&mut self, box_size: Vec3, density: f32) {
        self.mass = box_size.get_x() * box_size.get_y() * box_size.get_z() * density;

        let size_sq = box_size * box_size;
        let scale = (size_sq.swizzle::<SWIZZLE_Y, SWIZZLE_X, SWIZZLE_X>()
            + size_sq.swizzle::<SWIZZLE_Z, SWIZZLE_Z, SWIZZLE_Y>())
            * (self.mass / 12.0);
        self.inertia = Mat44::scale(scale);
    }

    /// Sets the mass and scales the inertia with it. The inertia stays the same when the old mass is not positive.
    pub fn scale_to_mass(&mut self, mass: f32) {
        if self.mass > 0.0 {
            let mass_scale = mass / self.mass;
            for i in 0..3 {
                self.inertia.set_column4(i, self.inertia.get_column4(i) * mass_scale);
            }
        }
        self.mass = mass;
    }

    /// The size of the solid box that has the mass `mass` and an inertia tensor with this diagonal.
    pub fn get_equivalent_solid_box_size(mass: f32, inertia_diagonal: Vec3) -> Vec3 {
        // The diagonal of a solid box is:
        // mass / 12 * [size_y^2 + size_z^2, size_x^2 + size_z^2, size_x^2 + size_y^2]
        let d = inertia_diagonal * (12.0 / mass);
        Vec3::new(
            (0.5 * (-d[0] + d[1] + d[2])).sqrt(),
            (0.5 * (d[0] - d[1] + d[2])).sqrt(),
            (0.5 * (d[0] + d[1] - d[2])).sqrt(),
        )
    }

    /// Rotates the inertia by the 3x3 part of `rotation`.
    pub fn rotate(&mut self, rotation: Mat44) {
        self.inertia = rotation.multiply_3x3_mat(self.inertia).multiply_3x3_right_transposed(rotation);
    }

    /// Translates the inertia.
    pub fn translate(&mut self, translation: Vec3) {
        // The parallel axis theorem: I' = I + m * (translation^2 E - translation translation^T)
        // See: https://en.wikipedia.org/wiki/Parallel_axis_theorem
        self.inertia += self.mass
            * (Mat44::scale_uniform(translation.dot(translation)) - Mat44::outer_product(translation, translation));

        // The sum changed the bottom right element
        self.inertia.set_column4(3, Vec4::new(0.0, 0.0, 0.0, 1.0));
    }

    /// Scales the mass and inertia. Components of `scale` can be negative to flip the shape.
    pub fn scale(&mut self, scale: Vec3) {
        // See: https://en.wikipedia.org/wiki/Moment_of_inertia#Inertia_tensor
        // Ixx = sum(m_k * (y_k^2 + z_k^2)), Iyy = sum(m_k * (x_k^2 + z_k^2)), Izz = sum(m_k * (x_k^2 + y_k^2)), so with
        // d = [0.5, 0.5, 0.5] . [Ixx, Iyy, Izz]:
        // [sum(m_k * x_k^2), sum(m_k * y_k^2), sum(m_k * z_k^2)] = [d, d, d] - [Ixx, Iyy, Izz]
        let diagonal = self.inertia.get_diagonal3();
        let xyz_sq = Vec3::replicate(Vec3::replicate(0.5).dot(diagonal)) - diagonal;

        // These sums scale with the square of the scale
        let xyz_scaled_sq = scale * scale * xyz_sq;
        let i_xx = xyz_scaled_sq.get_y() + xyz_scaled_sq.get_z();
        let i_yy = xyz_scaled_sq.get_x() + xyz_scaled_sq.get_z();
        let i_zz = xyz_scaled_sq.get_x() + xyz_scaled_sq.get_y();

        // Ixy = -sum(m_k * x_k * y_k), and so on
        let i_xy = scale.get_x() * scale.get_y() * self.inertia[(0, 1)];
        let i_xz = scale.get_x() * scale.get_z() * self.inertia[(0, 2)];
        let i_yz = scale.get_y() * scale.get_z() * self.inertia[(1, 2)];

        self.inertia[(0, 0)] = i_xx;
        self.inertia[(0, 1)] = i_xy;
        self.inertia[(1, 0)] = i_xy;
        self.inertia[(1, 1)] = i_yy;
        self.inertia[(0, 2)] = i_xz;
        self.inertia[(2, 0)] = i_xz;
        self.inertia[(1, 2)] = i_yz;
        self.inertia[(2, 1)] = i_yz;
        self.inertia[(2, 2)] = i_zz;

        // The mass, and so m_k above, scales with the volume
        let mass_scale = (scale.get_x() * scale.get_y() * scale.get_z()).abs();
        self.mass *= mass_scale;
        self.inertia *= mass_scale;
        self.inertia[(3, 3)] = 1.0;
    }
}
