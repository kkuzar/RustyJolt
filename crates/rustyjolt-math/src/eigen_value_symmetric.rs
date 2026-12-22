// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{Matrix, Vector, square, std_max};

/// Finds the eigenvectors (the columns of `eig_vec`, which must be the identity on entry) and eigenvalues of a real
/// symmetric matrix with Jacobi rotations (Numerical Recipes 11.1). Only the upper triangle of `matrix` is used by
/// the rotations. Returns false after 50 sweeps without convergence, which happens for a NaN outside the diagonal and
/// when a value overflows. C++ also asserts then; here bad input does not panic.
pub fn eigen_value_symmetric<const N: usize>(
    matrix: &Matrix<N, N>,
    eig_vec: &mut Matrix<N, N>,
    eig_val: &mut Vector<N>,
) -> bool {
    const MAX_SWEEPS: usize = 50;
    const { assert!(N > 0) };
    debug_assert!(eig_vec.is_identity());

    let mut a = *matrix;
    let mut b = Vector::<N>::zero();
    let mut z = Vector::<N>::zero();

    for ip in 0..N {
        b[ip] = a[(ip, ip)];
        eig_val[ip] = a[(ip, ip)];
    }

    for sweep in 0..MAX_SWEEPS {
        // The sum of the off-diagonal elements
        let mut sm = 0.0;
        for ip in 0..N - 1 {
            for iq in ip + 1..N {
                sm += a[(ip, iq)].abs();
            }
        }
        let avg_sm = sm / square(N) as f32;

        // Converged when the average is zero or denormal
        if avg_sm < f32::MIN_POSITIVE {
            if cfg!(debug_assertions) {
                for c in 0..N {
                    let column = *eig_vec.get_column(c);
                    debug_assert!(column.is_normalized(1.0e-6));
                    let mat_eigvec = *matrix * column;
                    let eigval_eigvec = eig_val[c] * column;
                    let max_dist_sq = std_max(mat_eigvec.length_sq(), eigval_eigvec.length_sq()) * 1.0e-6;
                    debug_assert!(mat_eigvec.is_close(eigval_eigvec, max_dist_sq));
                }
            }
            return true;
        }

        // On the first four sweeps only rotate elements above a fraction of the average. The minimum of
        // f32::MIN_POSITIVE avoids a division by a denormal.
        let thresh = if sweep < 4 { 0.2 * avg_sm } else { f32::MIN_POSITIVE };

        for ip in 0..N - 1 {
            for iq in ip + 1..N {
                let a_pq = a[(ip, iq)];
                let abs_a_pq = a_pq.abs();
                let g = 100.0 * abs_a_pq;

                // After four sweeps, skip the rotation if the off-diagonal element is small
                if sweep > 4 && eig_val[ip].abs() + g == eig_val[ip].abs() && eig_val[iq].abs() + g == eig_val[iq].abs()
                {
                    a[(ip, iq)] = 0.0;
                } else if abs_a_pq > thresh {
                    let h = eig_val[iq] - eig_val[ip];
                    let abs_h = h.abs();

                    let t = if abs_h + g == abs_h {
                        a_pq / h
                    } else {
                        // Can be infinite when a_pq is very small, then t is 0
                        let theta = 0.5 * h / a_pq;
                        let t = 1.0 / (theta.abs() + (1.0 + theta * theta).sqrt());
                        if theta < 0.0 { -t } else { t }
                    };

                    let c = 1.0 / (1.0 + t * t).sqrt();
                    let s = t * c;
                    let tau = s / (1.0 + c);
                    let h = t * a_pq;

                    a[(ip, iq)] = 0.0;

                    z[ip] -= h;
                    z[iq] += h;

                    eig_val[ip] -= h;
                    eig_val[iq] += h;

                    let rotate = |m: &mut Matrix<N, N>, first: (usize, usize), second: (usize, usize)| {
                        let g = m[first];
                        let h = m[second];
                        m[first] = g - s * (h + g * tau);
                        m[second] = h + s * (g - h * tau);
                    };
                    for j in 0..ip {
                        rotate(&mut a, (j, ip), (j, iq));
                    }
                    for j in ip + 1..iq {
                        rotate(&mut a, (ip, j), (j, iq));
                    }
                    for j in iq + 1..N {
                        rotate(&mut a, (ip, j), (iq, j));
                    }
                    for j in 0..N {
                        rotate(eig_vec, (j, ip), (j, iq));
                    }
                }
            }
        }

        // Add the sum of the changes to the eigenvalues
        for ip in 0..N {
            b[ip] += z[ip];
            eig_val[ip] = b[ip];
            z[ip] = 0.0;
        }
    }

    false
}
