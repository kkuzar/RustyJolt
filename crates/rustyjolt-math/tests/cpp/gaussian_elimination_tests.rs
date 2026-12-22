// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::common::{Approx, assert_approx};
use rustyjolt_math::*;
use rustyjolt_testkit::Random;

/// The residual |A * X - B| relative to the magnitude of the terms involved.
fn relative_residual<const N: usize, const M: usize>(a: &Matrix<N, N>, x: &Matrix<N, M>, b: &Matrix<N, M>) -> f32 {
    let (mut max_residual, mut max_term) = (0.0_f32, 0.0_f32);
    for r in 0..N {
        for c in 0..M {
            let mut sum = 0.0;
            let mut abs_sum = b[(r, c)].abs();
            for k in 0..N {
                sum += a[(r, k)] * x[(k, c)];
                abs_sum += (a[(r, k)] * x[(k, c)]).abs();
            }
            max_residual = std_max(max_residual, (sum - b[(r, c)]).abs());
            max_term = std_max(max_term, abs_sum);
        }
    }
    if max_term > 0.0 { max_residual / max_term } else { max_residual }
}

/// Solves random systems and checks that the solution satisfies the equation.
fn test_random<const N: usize, const M: usize>(random: &mut Random) {
    for _ in 0..100 {
        let mut a = Matrix::<N, N>::zero();
        let mut b = Matrix::<N, M>::zero();
        for r in 0..N {
            for c in 0..N {
                a[(r, c)] = random.range(-10.0, 10.0);
            }
            for c in 0..M {
                b[(r, c)] = random.range(-10.0, 10.0);
            }
        }

        let mut a_copy = a;
        let mut x = b;
        assert!(gaussian_elimination(&mut a_copy, &mut x, 1.0e-16));
        assert!(relative_residual(&a, &x, &b) < 1.0e-5);
    }
}

// CPP: GaussianEliminationTests::TestGaussianEliminationRandom
#[test]
fn test_gaussian_elimination_random() {
    let mut random = Random::new(1234);
    test_random::<1, 1>(&mut random);
    test_random::<2, 1>(&mut random);
    test_random::<2, 3>(&mut random);
    test_random::<3, 1>(&mut random);
    test_random::<3, 5>(&mut random);
    test_random::<4, 4>(&mut random);
    test_random::<5, 1>(&mut random);
    test_random::<6, 2>(&mut random);
    test_random::<8, 8>(&mut random);
}

// CPP: GaussianEliminationTests::TestGaussianEliminationPermutation
#[test]
fn test_gaussian_elimination_permutation() {
    // Matrix with zeros on the diagonal so that the solver must swap rows
    // All values are powers of 2 so the result should be exact
    let mut a = Matrix::<4, 4>::zero();
    a[(0, 2)] = 2.0;
    a[(1, 0)] = 4.0;
    a[(2, 3)] = 0.5;
    a[(3, 1)] = 8.0;

    let mut expected = Matrix::<4, 4>::zero();
    expected[(2, 0)] = 0.5;
    expected[(0, 1)] = 0.25;
    expected[(3, 2)] = 2.0;
    expected[(1, 3)] = 0.125;

    // Solve with identity on the right hand side to get the inverse
    let mut a_copy = a;
    let mut inverse = Matrix::<4, 4>::identity();
    assert!(gaussian_elimination(&mut a_copy, &mut inverse, 1.0e-16));
    assert_eq!(inverse, expected);

    // Also go through Matrix::set_inversed
    let mut inverse2 = Matrix::<4, 4>::zero();
    assert!(inverse2.set_inversed(&a));
    assert_eq!(inverse2, expected);
}

// CPP: GaussianEliminationTests::TestGaussianEliminationSmallDiagonal
#[test]
fn test_gaussian_elimination_small_diagonal() {
    // Without pivoting the tiny element at (0, 0) would be used as pivot and the result would be inaccurate
    let a = Matrix([Vector([1.0e-8, 1.0]), Vector([1.0, 1.0])]);
    let b = Matrix([Vector([1.0, 2.0])]);

    // The exact solution is x = [1 / (1 - 1e-8), (1 - 2e-8) / (1 - 1e-8)] ~ [1, 1]
    let mut a_copy = a;
    let mut x = b;
    assert!(gaussian_elimination(&mut a_copy, &mut x, 1.0e-16));
    assert_approx!(x[(0, 0)], 1.0, 1.0e-6);
    assert_approx!(x[(1, 0)], 1.0, 1.0e-6);
}

// CPP: GaussianEliminationTests::TestGaussianEliminationHilbert
#[test]
fn test_gaussian_elimination_hilbert() {
    // The 5x5 Hilbert matrix is ill conditioned but has an exact integer inverse
    // See: https://en.wikipedia.org/wiki/Hilbert_matrix
    let mut a = Matrix::<5, 5>::zero();
    for r in 0..5 {
        for c in 0..5 {
            a[(r, c)] = 1.0 / (r + c + 1) as f32;
        }
    }

    let expected: [[f32; 5]; 5] = [
        [25.0, -300.0, 1050.0, -1400.0, 630.0],
        [-300.0, 4800.0, -18900.0, 26880.0, -12600.0],
        [1050.0, -18900.0, 79380.0, -117600.0, 56700.0],
        [-1400.0, 26880.0, -117600.0, 179200.0, -88200.0],
        [630.0, -12600.0, 56700.0, -88200.0, 44100.0],
    ];

    let mut a_copy = a;
    let mut inverse = Matrix::<5, 5>::identity();
    assert!(gaussian_elimination(&mut a_copy, &mut inverse, 1.0e-16));
    for r in 0..5 {
        for c in 0..5 {
            assert!((inverse[(r, c)] - expected[r][c]).abs() < 2.0e-3 * expected[r][c].abs());
        }
    }
}

/// A matrix from its rows.
fn rows<const R: usize, const C: usize>(v: [[f32; C]; R]) -> Matrix<R, C> {
    let mut m = Matrix::<R, C>::zero();
    for r in 0..R {
        for c in 0..C {
            m[(r, c)] = v[r][c];
        }
    }
    m
}

// CPP: GaussianEliminationTests::TestGaussianEliminationSingular
#[test]
fn test_gaussian_elimination_singular() {
    // Zero matrix
    {
        let mut a = Matrix::<3, 3>::zero();
        let mut b = Matrix::<3, 1>::zero();
        assert!(!gaussian_elimination(&mut a, &mut b, 1.0e-16));
    }

    // Zero column
    {
        let mut a = Matrix::<3, 3>::identity();
        a[(1, 1)] = 0.0;
        let mut b = Matrix::<3, 3>::identity();
        assert!(!gaussian_elimination(&mut a, &mut b, 1.0e-16));
    }

    // Zero row
    {
        let mut a = rows([[1.0, 2.0, 3.0], [0.0, 0.0, 0.0], [4.0, 5.0, 6.0]]);
        let mut b = Matrix::<3, 3>::identity();
        assert!(!gaussian_elimination(&mut a, &mut b, 1.0e-16));
    }

    // Linearly dependent rows (all values exact so elimination produces exact zeros)
    {
        let mut a = rows([[1.0, 2.0, 3.0], [2.0, 4.0, 6.0], [1.0, 0.0, 1.0]]);
        let mut b = Matrix::<3, 3>::identity();
        assert!(!gaussian_elimination(&mut a, &mut b, 1.0e-16));
    }

    // Third row is the sum of the first two
    {
        let mut a = rows([[1.0, 0.0, 2.0, 1.0], [0.0, 1.0, 1.0, 2.0], [1.0, 1.0, 3.0, 3.0], [2.0, 0.0, 1.0, 0.0]]);
        let mut b = Matrix::<4, 1>::zero();
        assert!(!gaussian_elimination(&mut a, &mut b, 1.0e-16));
    }
}

// CPP: GaussianEliminationTests::TestGaussianEliminationTolerance
#[test]
fn test_gaussian_elimination_tolerance() {
    let mut a = Matrix::<2, 2>::identity();
    a[(1, 1)] = 1.0e-3;

    // With the default tolerance the matrix is invertible
    {
        let mut a_copy = a;
        let mut b = Matrix::<2, 2>::identity();
        assert!(gaussian_elimination(&mut a_copy, &mut b, 1.0e-16));
        assert_approx!(b[(0, 0)], 1.0);
        assert_approx!(b[(1, 1)], 1000.0, 1.0e-3);
    }

    // With a larger tolerance the matrix is considered singular
    {
        let mut a_copy = a;
        let mut b = Matrix::<2, 2>::identity();
        assert!(!gaussian_elimination(&mut a_copy, &mut b, 1.0e-2));
    }
}
