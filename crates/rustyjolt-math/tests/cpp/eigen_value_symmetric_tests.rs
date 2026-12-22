// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2024 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use rustyjolt_math::*;
use rustyjolt_testkit::Random;

// CPP: EigenValueSymmetricTests::TestEigenValueSymmetric
#[test]
fn test_eigen_value_symmetric() {
    let mut random = Random::default();

    for _ in 0..1000 {
        // Random scale vector
        let x = random.range(0.1, 10.0);
        let y = random.range(0.1, 10.0);
        let z = random.range(0.1, 10.0);
        let scale = Vec3::new(x, y, z);

        // Random rotation matrix
        let axis = Vec3::random(|| random.bits());
        let rotation = Mat44::rotation_axis_angle(axis, random.range(0.0, 2.0 * JPH_PI));

        // Construct a symmetric tensor from this rotation and scale
        let tensor4 = rotation.multiply_3x3_mat(Mat44::scale(scale)).multiply_3x3_right_transposed(rotation);

        // Get the eigenvalues and eigenvectors
        let mut tensor = Matrix::<3, 3>::zero();
        let mut eigen_vec = Matrix::<3, 3>::identity();
        let mut eigen_val = Vector::<3>::zero();
        tensor.copy_part(&tensor4, 0, 0, 3, 3, 0, 0);
        assert!(eigen_value_symmetric(&tensor, &mut eigen_vec, &mut eigen_val));

        for c in 0..3 {
            // Check that we found a valid eigenvalue
            assert!((0..3).any(|c2| (scale[c2] - eigen_val[c]).abs() < 1.0e-5));

            // Check if the eigenvector is normalized
            assert!(eigen_vec.get_column(c).is_normalized(1.0e-6));

            // Check if matrix * eigen_vector = eigen_value * eigen_vector
            let mat_eigvec = tensor * *eigen_vec.get_column(c);
            let eigval_eigvec = eigen_val[c] * *eigen_vec.get_column(c);
            assert!(mat_eigvec.is_close(eigval_eigvec, square(1.0e-5)));
        }
    }
}
