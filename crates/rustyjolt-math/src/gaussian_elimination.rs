// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::AnyMatrix;

/// Solves `a * x = b` for an N x N matrix `a` and an N x M matrix `b` with partial pivoting and back substitution.
/// On return `b` holds x and `a` is destroyed. Returns false when `a` is singular: a column has no element of at
/// least `tolerance` (C++ uses 1.0e-16 when it is not given).
pub fn gaussian_elimination<A: AnyMatrix, B: AnyMatrix>(a: &mut A, b: &mut B, tolerance: f32) -> bool {
    let n = a.get_cols();
    let m = b.get_cols();
    debug_assert!(a.get_rows() == n);
    debug_assert!(b.get_rows() == n);

    // Forward elimination, reduce a to upper triangular form
    for i in 0..n {
        // The pivot is the largest element in column i on or below the diagonal
        let mut pivot_row = i;
        let mut largest = a[(i, i)].abs();
        for j in i + 1..n {
            let element = a[(j, i)].abs();
            if element > largest {
                largest = element;
                pivot_row = j;
            }
        }

        // The whole column is zero: singular
        if largest < tolerance {
            return false;
        }

        // Exchange rows so that the pivot is at (i, i)
        if pivot_row != i {
            for j in i..n {
                let (p, q) = (a[(pivot_row, j)], a[(i, j)]);
                a[(pivot_row, j)] = q;
                a[(i, j)] = p;
            }
            for j in 0..m {
                let (p, q) = (b[(pivot_row, j)], b[(i, j)]);
                b[(pivot_row, j)] = q;
                b[(i, j)] = p;
            }
        }

        // Eliminate column i from the rows below the pivot
        let pivot = a[(i, i)];
        for j in i + 1..n {
            let factor = a[(j, i)] / pivot;
            for k in i + 1..n {
                a[(j, k)] -= factor * a[(i, k)];
            }
            for k in 0..m {
                b[(j, k)] -= factor * b[(i, k)];
            }
            a[(j, i)] = 0.0;
        }
    }

    // Back substitution, from the last row up
    for i in (0..n).rev() {
        let diagonal = a[(i, i)];
        for k in 0..m {
            let mut sum = b[(i, k)];
            for j in i + 1..n {
                sum -= a[(i, j)] * b[(j, k)];
            }
            b[(i, k)] = sum / diagonal;
        }
    }

    true
}
