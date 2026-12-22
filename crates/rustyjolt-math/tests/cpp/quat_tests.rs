// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::common::*;
use rustyjolt_math::*;
use rustyjolt_testkit::Random;

// CPP: QuatTests::TestQuatSetXYZW
#[test]
fn test_quat_set_xyzw() {
    let mut q = Quat::new(0.0, 0.0, 0.0, 0.0);
    assert_eq!(q, Quat::new(0.0, 0.0, 0.0, 0.0));
    q.set_x(1.0);
    q.set_y(2.0);
    q.set_z(3.0);
    q.set_w(4.0);
    assert_eq!(q, Quat::new(1.0, 2.0, 3.0, 4.0));

    q.set(4.0, 3.0, 2.0, 1.0);
    assert_eq!(q, Quat::new(4.0, 3.0, 2.0, 1.0));
}

// CPP: QuatTests::TestQuatEqual
#[test]
fn test_quat_equal() {
    assert_eq!(Quat::new(1.0, 2.0, 3.0, 4.0), Quat::new(1.0, 2.0, 3.0, 4.0));
    assert_ne!(Quat::new(1.0, 2.0, 3.0, 4.0), Quat::new(0.0, 2.0, 3.0, 4.0));
    assert_ne!(Quat::new(1.0, 2.0, 3.0, 4.0), Quat::new(1.0, 0.0, 3.0, 4.0));
    assert_ne!(Quat::new(1.0, 2.0, 3.0, 4.0), Quat::new(1.0, 2.0, 0.0, 4.0));
    assert_ne!(Quat::new(1.0, 2.0, 3.0, 4.0), Quat::new(1.0, 2.0, 3.0, 0.0));
}

// CPP: QuatTests::TestQuatZero
#[test]
fn test_quat_zero() {
    let zero = Quat::zero();
    assert_eq!(zero, Quat::new(0.0, 0.0, 0.0, 0.0));
}

// CPP: QuatTests::TestQuatIdentity
#[test]
fn test_quat_identity() {
    let identity = Quat::identity();

    assert_approx!(identity.get_x(), 0.0);
    assert_approx!(identity.get_y(), 0.0);
    assert_approx!(identity.get_z(), 0.0);
    assert_approx!(identity.get_w(), 1.0);
}

// CPP: QuatTests::TestQuatIsNaN
#[test]
fn test_quat_is_nan() {
    assert!(Quat::new(f32::NAN, 0.0, 0.0, 0.0).is_nan());
    assert!(Quat::new(0.0, f32::NAN, 0.0, 0.0).is_nan());
    assert!(Quat::new(0.0, 0.0, f32::NAN, 0.0).is_nan());
    assert!(Quat::new(0.0, 0.0, 0.0, f32::NAN).is_nan());
}

// CPP: QuatTests::TestQuatOperators
#[test]
fn test_quat_operators() {
    assert_eq!(-Quat::new(1.0, 2.0, 3.0, 4.0), Quat::new(-1.0, -2.0, -3.0, -4.0));
    assert_eq!(Quat::new(1.0, 2.0, 3.0, 4.0) + Quat::new(5.0, 6.0, 7.0, 8.0), Quat::new(6.0, 8.0, 10.0, 12.0));
    assert_eq!(Quat::new(5.0, 6.0, 7.0, 8.0) - Quat::new(4.0, 3.0, 2.0, 1.0), Quat::new(1.0, 3.0, 5.0, 7.0));
    assert_eq!(Quat::new(1.0, 2.0, 3.0, 4.0) * 5.0, Quat::new(5.0, 10.0, 15.0, 20.0));
    assert_eq!(5.0 * Quat::new(1.0, 2.0, 3.0, 4.0), Quat::new(5.0, 10.0, 15.0, 20.0));
    assert_eq!(Quat::new(2.0, 4.0, 6.0, 8.0) / 2.0, Quat::new(1.0, 2.0, 3.0, 4.0));

    let mut v = Quat::new(1.0, 2.0, 3.0, 4.0);
    v += Quat::new(5.0, 6.0, 7.0, 8.0);
    assert_eq!(v, Quat::new(6.0, 8.0, 10.0, 12.0));
    v -= Quat::new(4.0, 3.0, 2.0, 1.0);
    assert_eq!(v, Quat::new(2.0, 5.0, 8.0, 11.0));
    v *= 2.0;
    assert_eq!(v, Quat::new(4.0, 10.0, 16.0, 22.0));
    v /= 2.0;
    assert_eq!(v, Quat::new(2.0, 5.0, 8.0, 11.0));
}

// CPP: QuatTests::TestQuatPerpendicular
#[test]
fn test_quat_perpendicular() {
    let q1 = Quat::new(1.0, 2.0, 3.0, 4.0);
    assert_eq!(q1.get_perpendicular().dot(q1), 0.0);

    let q2 = Quat::new(-5.0, 4.0, -3.0, 2.0);
    assert_eq!(q2.get_perpendicular().dot(q2), 0.0);
}

// CPP: QuatTests::TestQuatNormalized
#[test]
fn test_quat_normalized() {
    assert!(Quat::new(1.0, 0.0, 0.0, 0.0).is_normalized(1.0e-5));
    assert!(Quat::new(-0.7071067, 0.7071067, 0.0, 0.0).is_normalized(1.0e-5));
    assert!(Quat::new(0.5773502, -0.5773502, 0.5773502, 0.0).is_normalized(1.0e-5));
    assert!(Quat::new(0.5, -0.5, 0.5, -0.5).is_normalized(1.0e-5));
    assert!(!Quat::new(2.0, 0.0, 0.0, 0.0).is_normalized(1.0e-5));
    assert!(!Quat::new(0.0, 2.0, 0.0, 0.0).is_normalized(1.0e-5));
    assert!(!Quat::new(0.0, 0.0, 2.0, 0.0).is_normalized(1.0e-5));
    assert!(!Quat::new(0.0, 0.0, 0.0, 2.0).is_normalized(1.0e-5));
}

// CPP: QuatTests::TestQuatConvertMatrix
#[test]
fn test_quat_convert_matrix() {
    let mut random = Random::default();
    let zero_to_two_pi = |random: &mut Random| random.range(0.0, 2.0 * JPH_PI);
    for _ in 0..1000 {
        let axis = Vec3::random(|| random.bits());
        let angle: f32 = zero_to_two_pi(&mut random);

        let m1 = Mat44::rotation_axis_angle(axis, angle);
        let q1 = m1.get_quaternion();
        let q2 = Quat::rotation(axis, angle);
        assert_approx!(q1, q2);
        let m2 = Mat44::rotation(q2);
        assert_approx!(m1, m2);
    }
}

// CPP: QuatTests::TestQuatMultiplyVec3
#[test]
fn test_quat_multiply_vec3() {
    let mut random = Random::default();
    let zero_to_two_pi = |random: &mut Random| random.range(0.0, 2.0 * JPH_PI);
    for _ in 0..1000 {
        let axis = Vec3::random(|| random.bits());
        let angle: f32 = zero_to_two_pi(&mut random);
        let m1 = Mat44::rotation_axis_angle(axis, angle);
        let q1 = Quat::rotation(axis, angle);

        let rv = 10.0 * Vec3::random(|| random.bits());
        let r1 = m1 * rv;
        let r2 = q1 * rv;
        assert_approx!(r1, r2, 1.0e-5);

        let r3 = q1.inverse_rotate(r2);
        assert_approx!(r3, rv, 1.0e-5);
    }
}

// CPP: QuatTests::TestQuatRotateAxisXYZ
#[test]
fn test_quat_rotate_axis_xyz() {
    let mut random = Random::default();
    let zero_to_two_pi = |random: &mut Random| random.range(0.0, 2.0 * JPH_PI);
    for _ in 0..1000 {
        let axis = Vec3::random(|| random.bits());
        let angle: f32 = zero_to_two_pi(&mut random);
        let q1 = Quat::rotation(axis, angle);

        let mut r1 = q1 * Vec3::axis_x();
        let mut r2 = q1.rotate_axis_x();
        assert_approx!(r1, r2, 1.0e-5);

        r1 = q1 * Vec3::axis_y();
        r2 = q1.rotate_axis_y();
        assert_approx!(r1, r2, 1.0e-5);

        r1 = q1 * Vec3::axis_z();
        r2 = q1.rotate_axis_z();
        assert_approx!(r1, r2, 1.0e-5);
    }
}

// CPP: QuatTests::TestQuatMultiplyQuat
#[test]
fn test_quat_multiply_quat() {
    {
        // We use a right handed system, so test that: i * j = k
        let r1 = Quat::new(1.0, 0.0, 0.0, 0.0) * Quat::new(0.0, 1.0, 0.0, 0.0);
        let r2 = Quat::new(0.0, 0.0, 1.0, 0.0);
        assert!(r1.is_close(r2, 1.0e-12));
    }

    {
        // Test: j * i = -k
        let r1 = Quat::new(0.0, 1.0, 0.0, 0.0) * Quat::new(1.0, 0.0, 0.0, 0.0);
        let r2 = Quat::new(0.0, 0.0, -1.0, 0.0);
        assert!(r1.is_close(r2, 1.0e-12));
    }

    {
        // Test predefined multiplication
        let r1 = Quat::new(2.0, 3.0, 4.0, 1.0) * Quat::new(6.0, 7.0, 8.0, 5.0);
        let r2 = Quat::new(12.0, 30.0, 24.0, -60.0);
        assert!(r1.is_close(r2, 1.0e-12));
    }

    // Compare random matrix multiplications with quaternion multiplications
    let mut random = Random::default();
    let zero_to_two_pi = |random: &mut Random| random.range(0.0, 2.0 * JPH_PI);
    for _ in 0..1000 {
        let axis1 = Vec3::random(|| random.bits());
        let angle1: f32 = zero_to_two_pi(&mut random);
        let q1 = Quat::rotation(axis1, angle1);
        let m1 = Mat44::rotation_axis_angle(axis1, angle1);

        let axis2 = Vec3::random(|| random.bits());
        let angle2: f32 = zero_to_two_pi(&mut random);
        let q2 = Quat::rotation(axis2, angle2);
        let m2 = Mat44::rotation_axis_angle(axis2, angle2);

        let r1 = q1 * q2;
        let r2 = (m1 * m2).get_quaternion();

        assert_approx!(r1, r2);
    }
}

// CPP: QuatTests::TestQuatRotationAxisAngle
#[test]
fn test_quat_rotation_axis_angle() {
    let mut r1 = Mat44::rotation_axis_angle(Vec3::new(1.0, 0.0, 0.0), 0.1 * JPH_PI);
    let mut r2 = Mat44::rotation(Quat::rotation(Vec3::new(1.0, 0.0, 0.0), 0.1 * JPH_PI));
    assert_approx!(r1, r2);

    r1 = Mat44::rotation_axis_angle(Vec3::new(0.0, 1.0, 0.0), 0.2 * JPH_PI);
    r2 = Mat44::rotation(Quat::rotation(Vec3::new(0.0, 1.0, 0.0), 0.2 * JPH_PI));
    assert_approx!(r1, r2);

    r1 = Mat44::rotation_axis_angle(Vec3::new(0.0, 0.0, 1.0), 0.3 * JPH_PI);
    r2 = Mat44::rotation(Quat::rotation(Vec3::new(0.0, 0.0, 1.0), 0.3 * JPH_PI));
    assert_approx!(r1, r2);
}

// CPP: QuatTests::TestQuatGetAxisAngle
#[test]
fn test_quat_get_axis_angle() {
    // Test identity rotation
    {
        let (axis, angle) = Quat::identity().get_axis_angle();
        assert_approx!(Vec3::zero(), axis);
        assert_approx!(0.0, angle);
    }

    {
        let (axis, angle) = (-Quat::identity()).get_axis_angle();
        assert_approx!(Vec3::zero(), axis);
        assert_approx!(0.0, angle);
    }

    // Test positive rotation
    let q1 = Quat::rotation(Vec3::new(0.0, 1.0, 0.0), 0.2 * JPH_PI);

    {
        let (axis, angle) = q1.get_axis_angle();
        assert_approx!(Vec3::new(0.0, 1.0, 0.0), axis);
        assert_approx!(0.2 * JPH_PI, angle, 1.0e-5);
    }

    {
        let (axis, angle) = (-q1).get_axis_angle();
        assert_approx!(Vec3::new(0.0, 1.0, 0.0), axis);
        assert_approx!(0.2 * JPH_PI, angle, 1.0e-5);
    }

    // Test negative rotation
    let q2 = Quat::rotation(Vec3::new(0.0, 1.0, 0.0), -0.2 * JPH_PI);

    {
        let (axis, angle) = q2.get_axis_angle();
        assert_approx!(Vec3::new(0.0, -1.0, 0.0), axis);
        assert_approx!(0.2 * JPH_PI, angle, 1.0e-5);
    }

    {
        let (axis, angle) = (-q2).get_axis_angle();
        assert_approx!(Vec3::new(0.0, -1.0, 0.0), axis);
        assert_approx!(0.2 * JPH_PI, angle, 1.0e-5);
    }

    // Test keeping range between [0, PI]
    let q3 = Quat::rotation(Vec3::new(0.0, 1.0, 0.0), 1.1 * JPH_PI);

    {
        let (axis, angle) = q3.get_axis_angle();
        assert_approx!(Vec3::new(0.0, -1.0, 0.0), axis);
        assert_approx!(0.9 * JPH_PI, angle, 1.0e-5);
    }

    {
        let (axis, angle) = (-q3).get_axis_angle();
        assert_approx!(Vec3::new(0.0, -1.0, 0.0), axis);
        assert_approx!(0.9 * JPH_PI, angle, 1.0e-5);
    }
}

// CPP: QuatTests::TestQuatGetAngularVelocity
#[test]
fn test_quat_get_angular_velocity() {
    let delta_time: f32 = 1.0 / 60.0;

    let mut random = Random::default();
    let angle_range = |random: &mut Random| random.range(-JPH_PI, JPH_PI);
    for _ in 0..1000 {
        let axis = Vec3::random(|| random.bits());
        let angle: f32 = angle_range(&mut random);
        let expected_angular_velocity = axis * angle / delta_time;

        let q = Quat::rotation(axis, angle);

        let max_error: f32 = 2.0e-4 * expected_angular_velocity.length();

        let mut angular_velocity = q.get_angular_velocity(delta_time);
        assert_approx!(angular_velocity, expected_angular_velocity, max_error);

        angular_velocity = (-q).get_angular_velocity(delta_time);
        assert_approx!(angular_velocity, expected_angular_velocity, max_error);
    }

    let small_angle: f32 = 1.0e-6;

    // Test very small angles
    {
        let q = Quat::rotation(Vec3::axis_x(), small_angle);
        let angular_velocity = q.get_angular_velocity(delta_time);
        assert_approx!(angular_velocity, Vec3::new(small_angle / delta_time, 0.0, 0.0), 1.0e-5 * small_angle);
    }

    {
        let q = Quat::rotation(-Vec3::axis_y(), small_angle);
        let angular_velocity = q.get_angular_velocity(delta_time);
        assert_approx!(angular_velocity, Vec3::new(0.0, -small_angle / delta_time, 0.0), 1.0e-5 * small_angle);
    }

    {
        let q = -Quat::rotation(Vec3::axis_z(), -small_angle);
        let angular_velocity = q.get_angular_velocity(delta_time);
        assert_approx!(angular_velocity, Vec3::new(0.0, 0.0, -small_angle / delta_time), 1.0e-5 * small_angle);
    }
}

// CPP: QuatTests::TestQuatInverse
#[test]
fn test_quat_inverse() {
    let mut random = Random::default();
    let zero_to_two_pi = |random: &mut Random| random.range(0.0, 2.0 * JPH_PI);
    for _ in 0..1000 {
        let axis = Vec3::random(|| random.bits());
        let angle: f32 = zero_to_two_pi(&mut random);

        let q1 = Quat::rotation(axis, angle);
        let q2 = q1.inversed();

        assert_approx!(Quat::identity(), q1 * q2);
    }
}

// CPP: QuatTests::TestQuatConjugate
#[test]
fn test_quat_conjugate() {
    assert_eq!(Quat::new(1.0, 2.0, 3.0, 4.0).conjugated(), Quat::new(-1.0, -2.0, -3.0, 4.0));
    assert_eq!(Quat::new(-1.0, -2.0, -3.0, -4.0).conjugated(), Quat::new(1.0, 2.0, 3.0, -4.0));
}

// CPP: QuatTests::TestQuatEnsureWPositive
#[test]
fn test_quat_ensure_w_positive() {
    assert_eq!(Quat::new(1.0, -2.0, 3.0, -4.0).ensure_w_positive(), Quat::new(-1.0, 2.0, -3.0, 4.0));
    assert_eq!(Quat::new(-4.0, 5.0, -6.0, 7.0).ensure_w_positive(), Quat::new(-4.0, 5.0, -6.0, 7.0));
    assert_eq!(Quat::new(1.0, 2.0, 3.0, 0.0).ensure_w_positive(), Quat::new(1.0, 2.0, 3.0, 0.0));
}

// CPP: QuatTests::TestQuatStoreFloat3
#[test]
fn test_quat_store_float3() {
    let q1 = Quat::new(0.7071067, 0.0, 0.0, -0.7071067).store_float3();
    assert_eq!(q1, Float3::new(-0.7071067, 0.0, 0.0));

    let q2 = Quat::new(0.0, 0.7071067, 0.0, 0.7071067).store_float3();
    assert_eq!(q2, Float3::new(0.0, 0.7071067, 0.0));

    let q3 = Quat::new(0.0, 0.0, 1.0, 0.0).store_float3();
    assert_eq!(q3, Float3::new(0.0, 0.0, 1.0));
}

// CPP: QuatTests::TestQuatGetTwistAxis
#[test]
fn test_quat_get_twist_axis() {
    let q1 = Quat::rotation(Vec3::axis_x(), degrees_to_radians(-10.0));
    let q2 = Quat::rotation(Vec3::axis_y(), degrees_to_radians(20.0));
    let q = q1 * q2;

    let twist1 = q.get_twist(Vec3::axis_x());
    assert_approx!(twist1, q1);
    let swing1 = twist1.inversed() * q;
    assert_approx!(swing1, q2);
    let twist2 = swing1.get_twist(Vec3::axis_y());
    assert_approx!(twist2, q2);
    let swing2 = twist2.inversed() * swing1;
    assert_approx!(swing2, Quat::identity());

    assert_eq!(Quat::zero().get_twist(Vec3::axis_x()), Quat::identity());
}

// CPP: QuatTests::TestQuatGetRotationAngle
#[test]
fn test_quat_get_rotation_angle() {
    let q1 = Quat::rotation(Vec3::axis_x(), degrees_to_radians(-10.0));
    let q2 = Quat::rotation(Vec3::axis_y(), degrees_to_radians(20.0));
    let q3 = Quat::rotation(Vec3::axis_z(), degrees_to_radians(-95.0));

    let mut a: f32 = q1.get_rotation_angle(Vec3::axis_x());
    assert_approx!(a, degrees_to_radians(-10.0), 1.0e-5);

    a = q2.get_rotation_angle(Vec3::axis_y());
    assert_approx!(a, degrees_to_radians(20.0), 1.0e-5);

    a = q3.get_rotation_angle(Vec3::axis_z());
    assert_approx!(a, degrees_to_radians(-95.0), 1.0e-5);

    a = (q1 * q2).get_rotation_angle(Vec3::axis_x());
    assert_approx!(a, degrees_to_radians(-10.0), 1.0e-5);

    a = (q3 * q1).get_rotation_angle(Vec3::axis_x());
    assert_approx!(a, degrees_to_radians(-10.0), 1.0e-5);
}

// CPP: QuatTests::TestQuatEulerAngles
#[test]
fn test_quat_euler_angles() {
    let mut random = Random::default();

    // Pitch clamped to +/- 85 degrees to avoid gimbal lock singularity near +/- 90 degrees
    let full_range = |random: &mut Random| random.range(degrees_to_radians(-180.0), degrees_to_radians(180.0));
    let pitch_range = |random: &mut Random| random.range(degrees_to_radians(-85.0), degrees_to_radians(85.0));

    // i == -1 runs a fixed regression case before random cases
    let fixed_input = Vec3::new(degrees_to_radians(-10.0), degrees_to_radians(20.0), degrees_to_radians(-95.0));
    for i in -1..1000 {
        let input = if i == -1 {
            fixed_input
        } else {
            Vec3::new(full_range(&mut random), pitch_range(&mut random), full_range(&mut random))
        };

        // Create ground truth by multiplying 3 separate axis rotations (ZYX order)
        let qx = Quat::rotation(Vec3::axis_x(), input.get_x());
        let qy = Quat::rotation(Vec3::axis_y(), input.get_y());
        let qz = Quat::rotation(Vec3::axis_z(), input.get_z());
        let q_expected = qz * qy * qx;

        // Test sEulerAngles (Euler -> Quat)
        let q_actual = Quat::euler_angles(input);
        assert_approx!(q_expected, q_actual, 1.0e-4);

        // Test GetEulerAngles (Quat -> Euler), tested against both q_actual and q_expected
        // to catch cases where sEulerAngles and GetEulerAngles share a bug
        assert_approx!(q_actual.get_euler_angles(), input, 1.0e-4);
        assert_approx!(q_expected.get_euler_angles(), input, 1.0e-4);
    }
}

// CPP: QuatTests::TestQuatRotationFromTo
#[test]
fn test_quat_rotation_from_to() {
    {
        // Parallel vectors
        let v1 = Vec3::new(10.0, 0.0, 0.0);
        let v2 = Vec3::new(20.0, 0.0, 0.0);
        let q = Quat::from_to(v1, v2);
        assert_approx!(q, Quat::identity());
    }

    {
        // Perpendicular vectors
        let v1 = Vec3::new(10.0, 0.0, 0.0);
        let v2 = Vec3::new(0.0, 20.0, 0.0);
        let q = Quat::from_to(v1, v2);
        assert_approx!(v2.normalized(), (q * v1).normalized());
    }

    {
        // Vectors with 180 degree angle
        let v1 = Vec3::new(10.0, 0.0, 0.0);
        let v2 = Vec3::new(-20.0, 0.0, 0.0);
        let q = Quat::from_to(v1, v2);
        assert_approx!(v2.normalized(), (q * v1).normalized());
    }

    {
        // Test v1 zero
        let v1 = Vec3::zero();
        let v2 = Vec3::new(10.0, 0.0, 0.0);
        let q = Quat::from_to(v1, v2);
        assert_eq!(q, Quat::identity());
    }

    {
        // Test v2 zero
        let v1 = Vec3::new(10.0, 0.0, 0.0);
        let v2 = Vec3::zero();
        let q = Quat::from_to(v1, v2);
        assert_eq!(q, Quat::identity());
    }

    {
        // Length of a vector is squared inside the function: try with sqrt(FLT_MIN) to see if that still returns a valid rotation
        let v1 = Vec3::new(0.0, f32::MIN_POSITIVE.sqrt(), 0.0);
        let v2 = Vec3::new(1.0, 0.0, 0.0);
        let q = Quat::from_to(v1, v2);
        assert_approx!(v2.normalized(), (q * v1).normalized());
    }
}

// CPP: QuatTests::TestQuatRotationFromToRandom
#[test]
fn test_quat_rotation_from_to_random() {
    let mut random = Random::default();
    let one_to_ten = |random: &mut Random| random.range(1.0, 10.0);
    for _ in 0..1000 {
        let v1 = one_to_ten(&mut random) * Vec3::random(|| random.bits());
        let v2 = one_to_ten(&mut random) * Vec3::random(|| random.bits());

        let q = Quat::from_to(v1, v2);

        let v1t = (q * v1).normalized();
        let v2t = v2.normalized();
        assert_approx!(v2t, v1t, 0.5e-4);
    }
}

// CPP: QuatTests::TestQuatConvertToString
#[test]
fn test_quat_convert_to_string() {
    let v = Quat::new(1.0, 2.0, 3.0, 4.0);
    assert_eq!(v.to_string(), "1, 2, 3, 4");
}

// CPP: QuatTests::TestQuatLERP
#[test]
fn test_quat_lerp() {
    let v1 = Quat::new(1.0, 2.0, 3.0, 4.0);
    let v2 = Quat::new(5.0, 6.0, 7.0, 8.0);
    assert_eq!(v1.lerp(v2, 0.25), Quat::new(2.0, 3.0, 4.0, 5.0));
}

// CPP: QuatTests::TestQuatSLERP
#[test]
fn test_quat_slerp() {
    let v1 = Quat::identity();
    let v2 = Quat::rotation(Vec3::axis_x(), 0.99 * JPH_PI);
    assert_approx!(v1.slerp(v2, 0.25), Quat::rotation(Vec3::axis_x(), 0.25 * 0.99 * JPH_PI));

    // Check that we ignore the sign
    let v3 = Quat::new(1.0, 2.0, 3.0, 4.0).normalized();
    assert_approx!(v3.slerp(-v3, 0.5), v3);
}

// CPP: QuatTests::TestQuatMultiplyImaginary
#[test]
fn test_quat_multiply_imaginary() {
    let mut random = Random::default();
    for _ in 0..1000 {
        let imaginary = Vec3::random(|| random.bits());
        let quat = Quat::random(|| random.bits());

        let r1 = Quat::multiply_imaginary(imaginary, quat);
        let r2 = Quat::from(Vec4::from_vec3(imaginary, 0.0)) * quat;
        assert_approx!(r1, r2);
    }
}

// CPP: QuatTests::TestQuatCompressUnitQuat
#[test]
fn test_quat_compress_unit_quat() {
    let mut random = Random::default();
    for _ in 0..1000 {
        let quat = Quat::random(|| random.bits());
        let compressed = quat.compress_unit_quat();
        let decompressed = Quat::decompress_unit_quat(compressed);
        let (_, angle) = (quat * decompressed.conjugated()).get_axis_angle();
        assert!((angle).abs() < 0.009);
    }
}
