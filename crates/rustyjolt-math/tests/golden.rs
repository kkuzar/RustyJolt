// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Compares every function with the recorded results of C++, bit by bit. The modules are in `oracle/src/Math*.cpp`.

use rustyjolt_core::Hash;
use rustyjolt_math::*;
use rustyjolt_testkit::{Golden, In, Out};

/// Reads the types of `Oracle.h`.
trait Read {
    fn v3(&mut self) -> Vec3;
    fn v4(&mut self) -> Vec4;
    fn u4(&mut self) -> UVec4;
    fn d3(&mut self) -> DVec3;
    fn q(&mut self) -> Quat;
    fn m(&mut self) -> Mat44;
    /// A matrix with zeros in the bottom row of the 3x3 part.
    fn r(&mut self) -> Mat44;
    fn dm(&mut self) -> DMat44;
}

impl Read for In<'_> {
    fn v3(&mut self) -> Vec3 {
        let [x, y, z] = self.f32s();
        Vec3::new(x, y, z)
    }

    fn v4(&mut self) -> Vec4 {
        let [x, y, z, w] = self.f32s();
        Vec4::new(x, y, z, w)
    }

    fn u4(&mut self) -> UVec4 {
        UVec4::load_int4(&self.u32s())
    }

    fn d3(&mut self) -> DVec3 {
        let [x, y, z] = self.f64s();
        DVec3::new(x, y, z)
    }

    fn q(&mut self) -> Quat {
        self.v4().into()
    }

    fn m(&mut self) -> Mat44 {
        Mat44::new(self.v4(), self.v4(), self.v4(), self.v4())
    }

    fn r(&mut self) -> Mat44 {
        let mut m = Mat44::identity();
        (0..4).for_each(|c| m.set_column3(c, self.v3()));
        m
    }

    fn dm(&mut self) -> DMat44 {
        DMat44::with_translation(self.v4(), self.v4(), self.v4(), self.d3())
    }
}

/// Writes a value as `sPush` of `Oracle.h` does.
trait Put {
    fn put(self, o: &mut Out);
}

impl Put for bool {
    fn put(self, o: &mut Out) {
        o.bool(self);
    }
}

impl Put for u32 {
    fn put(self, o: &mut Out) {
        o.u32(self);
    }
}

impl Put for usize {
    fn put(self, o: &mut Out) {
        o.u32(self as u32);
    }
}

impl Put for f32 {
    fn put(self, o: &mut Out) {
        o.f32(self);
    }
}

impl Put for f64 {
    fn put(self, o: &mut Out) {
        o.f64(self);
    }
}

impl Put for Vec3 {
    fn put(self, o: &mut Out) {
        o.f32s(&[self[0], self[1], self[2]]);
    }
}

impl Put for Vec4 {
    fn put(self, o: &mut Out) {
        o.f32s(&[self[0], self[1], self[2], self[3]]);
    }
}

impl Put for UVec4 {
    fn put(self, o: &mut Out) {
        o.u32s(&self.store_int4());
    }
}

impl Put for Quat {
    fn put(self, o: &mut Out) {
        self.get_xyzw().put(o);
    }
}

impl Put for DVec3 {
    fn put(self, o: &mut Out) {
        o.f64s(&[self[0], self[1], self[2]]);
    }
}

impl Put for Mat44 {
    fn put(self, o: &mut Out) {
        (0..4).for_each(|c| self.get_column4(c).put(o));
    }
}

impl Put for DMat44 {
    fn put(self, o: &mut Out) {
        (0..3).for_each(|c| self.get_column4(c).put(o));
        self.get_translation().put(o);
    }
}

/// `put!(o, a, b)` is `o(a, b)` of the oracle.
macro_rules! put {
    ($o:expr, $($v:expr),+ $(,)?) => {{ $($v.put($o);)+ }};
}

#[test]
fn scalar() {
    let g = Golden::load("math.scalar");
    g.check("center_angle_around_zero", |i, o| put!(o, center_angle_around_zero(i.f32())));
    g.check("difference_of_products", |i, o| {
        put!(o, difference_of_products(i.f32(), i.f32(), i.f32(), i.f32()));
    });
    g.check("clamp", |i, o| put!(o, clamp(i.f32(), i.f32(), i.f32())));
    g.check("sin_cos", |i, o| {
        let a = i.f32();
        put!(o, sin(a), cos(a));
    });
    g.check("tan", |i, o| put!(o, tan(i.f32())));
    g.check("inverse", |i, o| {
        let a = i.f32();
        put!(o, asin(a), acos(a), acos_approximate(a));
    });
    g.check("mul_rsqrt", |i, o| put!(o, mul_rsqrt_approximate(i.f32(), i.f32())));
    g.check("sign", |i, o| {
        let a = i.f32();
        put!(o, sign(a), square(a), cubed(a), degrees_to_radians(a), radians_to_degrees(a));
    });
    g.check("find_root", |i, o| {
        let (n, x1, x2) = find_root(i.f32(), i.f32(), i.f32());
        put!(o, n, x1, x2);
    });
    g.check("atan", |i, o| {
        let (a, b) = (i.f32(), i.f32());
        put!(o, atan(a), atan2(a, b));
    });
}

#[test]
fn vec4() {
    let g = Golden::load("math.vec4");
    g.check("arithmetic", |i, o| {
        let (a, b, s) = (i.v4(), i.v4(), i.f32());
        put!(o, a + b, a - b, a * b, a / b, a * s, s * a, a / s, -a, (a / b).is_nan());
    });
    g.check("assign", |i, o| {
        let (mut a, b, s) = (i.v4(), i.v4(), i.f32());
        a += b;
        put!(o, a);
        a *= b;
        put!(o, a);
        a -= b;
        put!(o, a);
        a *= s;
        put!(o, a);
        a /= s;
        put!(o, a);
    });
    g.check("fused", |i, o| {
        let (a, b, c, d) = (i.v4(), i.v4(), i.v4(), i.v4());
        put!(o, Vec4::fused_multiply_add(a, b, c), Vec4::difference_of_products(a, b, c, d));
    });
    g.check("min_max", |i, o| {
        let (a, b, c) = (i.v4(), i.v4(), i.v4());
        put!(o, Vec4::min(a, b), Vec4::max(a, b), Vec4::clamp(c, a, b), a.abs(), a.reduce_min(), a.reduce_max());
    });
    g.check("compare", |i, o| {
        let (a, b) = (i.v4(), i.v4());
        put!(o, Vec4::equals(a, b), Vec4::less(a, b), Vec4::less_or_equal(a, b));
        put!(o, Vec4::greater(a, b), Vec4::greater_or_equal(a, b));
        put!(o, a == b, a.get_lowest_component_index(), a.get_highest_component_index());
    });
    g.check("bits", |i, o| {
        let (a, b, c) = (i.v4(), i.v4(), i.u4());
        put!(o, Vec4::select(a, b, c), Vec4::or(a, b), Vec4::xor(a, b), Vec4::and(a, b));
        put!(o, a.get_sign(), a.get_sign_bits(), a.flip_sign::<-1, 1, -1, 1>(), a.flip_sign::<1, -1, 1, -1>());
        put!(o, a.reinterpret_as_int());
    });
    g.check("sort", |i, o| {
        let (mut a, mut c) = (i.v4(), i.u4());
        let (mut b, mut d) = (a, c);
        Vec4::sort4(&mut a, &mut c);
        Vec4::sort4_reverse(&mut b, &mut d);
        put!(o, a, c, b, d);
    });
    g.check("reduce", |i, o| {
        let (a, b) = (i.v4(), i.v4());
        put!(o, a.reduce_sum(), a.dot(b), a.dot_v(b), a.length_sq(), a.length());
        put!(o, a.is_close(b, 1.0), a.is_near_zero(1.0), a.is_normalized(0.5));
    });
    g.check("normalized", |i, o| {
        let a = i.v4();
        put!(o, a.normalized(), a.reciprocal(), a.sqrt());
    });
    g.check("to_int", |i, o| put!(o, i.v4().to_int()));
    g.check("sin_cos", |i, o| {
        let (s, c) = i.v4().sin_cos();
        put!(o, s, c);
    });
    g.check("tan", |i, o| put!(o, i.v4().tan()));
    g.check("asin_acos", |i, o| {
        let (a, b) = (i.v4(), i.v4());
        put!(o, a.asin(), a.acos(), b.asin(), b.acos());
    });
    g.check("atan", |i, o| {
        let (a, b) = (i.v4(), i.v4());
        put!(o, a.atan(), Vec4::atan2(a, b));
    });
    g.check("compress", |i, o| {
        put!(o, i.v4().compress_unit_vector(), Vec4::decompress_unit_vector(i.u32()));
    });
    g.check("access", |i, o| {
        let (a, b) = (i.v4(), i.v3());
        put!(o, a.swizzle::<SWIZZLE_W, SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_X>());
        put!(o, a.swizzle::<SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_X, SWIZZLE_W>());
        put!(o, a.splat_x(), a.splat_y(), a.splat_z(), a.splat_w());
        put!(o, a.splat_x3(), a.splat_y3(), a.splat_z3(), a.splat_w3());
        put!(o, Vec4::from(b), Vec4::from_vec3(b, a.get_w()));
    });
    g.check("gather", |i, o| {
        let (v, at) = (i.f32s::<8>(), i.u4());
        put!(o, Vec4::gather_float4::<4>(&v, at), Vec4::gather_float4::<1>(&v, at.logical_shift_left::<2>()));
    });
}

#[test]
fn uvec4() {
    let g = Golden::load("math.uvec4");
    g.check("arithmetic", |i, o| {
        let (a, b) = (i.u4(), i.u4());
        put!(o, a + b, a - b, a * b, a.dot(b), a.dot_v(b));
        put!(o, UVec4::min(a, b), UVec4::max(a, b), UVec4::equals(a, b), a == b);
    });
    g.check("bits", |i, o| {
        let (a, b, c) = (i.u4(), i.u4(), i.u4());
        put!(o, UVec4::or(a, b), UVec4::xor(a, b), UVec4::and(a, b), UVec4::not(a), UVec4::select(a, b, c));
    });
    g.check("trues", |i, o| {
        let a = i.u4();
        put!(o, a.get_trues(), a.count_trues(), a.test_any_true(), a.test_any_xyz_true());
        put!(o, a.test_all_true(), a.test_all_xyz_true());
    });
    g.check("sort", |i, o| put!(o, UVec4::sort4_true(i.u4(), i.u4())));
    g.check("shift", |i, o| {
        let a = i.u4();
        put!(o, a.logical_shift_left::<1>(), a.logical_shift_left::<31>());
        put!(o, a.logical_shift_right::<7>(), a.logical_shift_right::<31>());
        put!(o, a.arithmetic_shift_right::<7>(), a.arithmetic_shift_right::<31>());
    });
    g.check("expand", |i, o| {
        let a = i.u4();
        put!(o, a.expand4_uint16_lo(), a.expand4_uint16_hi());
        put!(o, a.expand4_byte0(), a.expand4_byte4(), a.expand4_byte8(), a.expand4_byte12());
    });
    g.check("to_float", |i, o| put!(o, i.u4().to_float()));
    g.check("reinterpret", |i, o| put!(o, i.u4().reinterpret_as_float()));
    g.check("access", |i, o| {
        let (a, n) = (i.u4(), i.u32());
        put!(o, a.swizzle::<SWIZZLE_W, SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_X>());
        put!(o, a.swizzle::<SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_X, SWIZZLE_W>());
        put!(o, a.splat_x(), a.splat_y(), a.splat_z(), a.splat_w(), a.shift_components4_minus(n as usize));
    });
    g.check("gather", |i, o| {
        let (v, at) = (i.u32s::<8>(), i.u4());
        put!(o, UVec4::gather_int4::<4>(&v, at), UVec4::gather_int4::<1>(&v, at.logical_shift_left::<2>()));
        put!(o, UVec4::load_int(v[0]));
    });
}

#[test]
fn vec3() {
    let g = Golden::load("math.vec3");
    g.check("arithmetic", |i, o| {
        let (a, b, s) = (i.v3(), i.v3(), i.f32());
        put!(o, a + b, a - b, a * b, a / b, a * s, s * a, a / s, -a, (a / b).is_nan());
    });
    g.check("assign", |i, o| {
        let (mut a, b, s) = (i.v3(), i.v3(), i.f32());
        a += b;
        put!(o, a);
        a *= b;
        put!(o, a);
        a -= b;
        put!(o, a);
        a *= s;
        put!(o, a);
        a /= s;
        put!(o, a);
    });
    g.check("fused", |i, o| {
        let (a, b, c, d) = (i.v3(), i.v3(), i.v3(), i.v3());
        put!(o, Vec3::fused_multiply_add(a, b, c), Vec3::difference_of_products(a, b, c, d));
    });
    g.check("min_max", |i, o| {
        let (a, b, c) = (i.v3(), i.v3(), i.v3());
        put!(o, Vec3::min(a, b), Vec3::max(a, b), Vec3::clamp(c, a, b), a.abs(), a.reduce_min(), a.reduce_max());
    });
    g.check("compare", |i, o| {
        let (a, b) = (i.v3(), i.v3());
        put!(o, Vec3::equals(a, b), Vec3::less(a, b), Vec3::less_or_equal(a, b));
        put!(o, Vec3::greater(a, b), Vec3::greater_or_equal(a, b));
        put!(o, a == b, a.get_lowest_component_index(), a.get_highest_component_index());
    });
    g.check("bits", |i, o| {
        let (a, b, c) = (i.v3(), i.v3(), i.u4());
        put!(o, Vec3::select(a, b, c), Vec3::or(a, b), Vec3::xor(a, b), Vec3::and(a, b));
        put!(o, a.get_sign(), a.flip_sign::<-1, 1, -1>(), a.flip_sign::<1, -1, 1>(), a.reinterpret_as_int());
    });
    g.check("reduce", |i, o| {
        let (a, b) = (i.v3(), i.v3());
        put!(o, a.reduce_sum(), a.dot(b), a.dot_v(b), a.dot_v4(b), a.length_sq(), a.length());
        put!(o, a.is_close(b, 1.0), a.is_near_zero(1.0), a.is_normalized(0.5));
    });
    g.check("cross", |i, o| {
        let (a, b) = (i.v3(), i.v3());
        put!(o, a.cross(b), a.cross_precise(b));
    });
    g.check("normalized", |i, o| {
        let (a, b) = (i.v3(), i.v3());
        put!(o, a.normalized(), a.normalized_or(b), a.reciprocal(), a.sqrt());
    });
    g.check("perpendicular", |i, o| put!(o, i.v3().get_normalized_perpendicular()));
    g.check("to_int", |i, o| put!(o, i.v3().to_int()));
    g.check("unit_spherical", |i, o| put!(o, Vec3::unit_spherical(i.f32(), i.f32())));
    g.check("random", |i, o| put!(o, Vec3::random(|| i.u32())));
    g.check("unit_sphere", |i, o| put!(o, Vec3::unit_sphere()[i.u32() as usize]));
    g.check("compress", |i, o| {
        put!(o, i.v3().compress_unit_vector(), Vec3::decompress_unit_vector(i.u32()));
    });
    g.check("access", |i, o| {
        let (a, b) = (i.v3(), i.v4());
        put!(o, a.swizzle::<SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_X>(), a.swizzle::<SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_X>());
        put!(o, a.splat_x(), a.splat_y(), a.splat_z(), Vec3::from(b), Vec3::from(a.store_float3()));
    });
}

#[test]
fn quat() {
    let g = Golden::load("math.quat");
    g.check("multiply", |i, o| put!(o, i.q() * i.q()));
    g.check("multiply_imaginary", |i, o| put!(o, Quat::multiply_imaginary(i.v3(), i.q())));
    g.check("arithmetic", |i, o| {
        let (a, b, s) = (i.q(), i.q(), i.f32());
        put!(o, a + b, a - b, -a, a * s, s * a, a / s, a.lerp(b, s));
    });
    g.check("unary", |i, o| {
        let (a, b) = (i.q(), i.q());
        put!(o, a.dot(b), a.length_sq(), a.length(), a.normalized(), a.conjugated(), a.inversed());
        put!(o, a.ensure_w_positive(), a.get_perpendicular(), a.is_close(b, 1.0e-12), a.is_normalized(0.5), a == b);
    });
    g.check("rotation", |i, o| put!(o, Quat::rotation(i.v3(), i.f32())));
    g.check("axis_angle", |i, o| {
        let (q, dt) = (i.q(), i.f32());
        let (axis, angle) = q.get_axis_angle();
        put!(o, axis, angle, q.get_angular_velocity(dt));
    });
    g.check("axis_angle_small", |i, o| {
        let (q, dt) = (Quat::from(Vec4::from_vec3(i.v3(), 1.0)).normalized(), i.f32());
        let (axis, angle) = q.get_axis_angle();
        put!(o, axis, angle, q.get_angular_velocity(dt));
    });
    g.check("from_to", |i, o| {
        let (a, b, c, d) = (i.v3(), i.v3(), i.v3(), i.v3());
        put!(o, Quat::from_to(a, b), Quat::from_to(c, d), Quat::from_to(c, -c), Quat::from_to(a, a));
    });
    g.check("random", |i, o| put!(o, Quat::random(|| i.u32())));
    g.check("euler", |i, o| put!(o, Quat::euler_angles(i.v3()), i.q().get_euler_angles()));
    g.check("rotate", |i, o| {
        let (q, v) = (i.q(), i.v3());
        put!(o, q * v, q.inverse_rotate(v), q.rotate_axis_x(), q.rotate_axis_y(), q.rotate_axis_z());
    });
    for name in ["twist", "twist_any"] {
        g.check(name, |i, o| {
            let (q, a) = (i.q(), i.v3());
            let (swing, twist) = q.get_swing_twist();
            put!(o, q.get_twist(a), q.get_rotation_angle(a), swing, twist);
        });
    }
    g.check("slerp", |i, o| {
        let (a, b, d, s) = (i.q(), i.q(), i.v4(), i.f32());
        put!(o, a.slerp(b, s), a.slerp(Quat::from(a.get_xyzw() + d).normalized(), s));
    });
    g.check("storage", |i, o| {
        let a = i.q();
        let f = a.store_float3();
        put!(o, f.x, f.y, f.z, Quat::load_float3(f), a.compress_unit_quat(), Quat::decompress_unit_quat(i.u32()));
    });
}

#[test]
fn mat44() {
    let g = Golden::load("math.mat44");
    g.check("rotation_xyz", |i, o| {
        let a = i.f32();
        put!(o, Mat44::rotation_x(a), Mat44::rotation_y(a), Mat44::rotation_z(a));
    });
    g.check("rotation", |i, o| put!(o, Mat44::rotation(i.q())));
    g.check("rotation_axis_angle", |i, o| put!(o, Mat44::rotation_axis_angle(i.v3(), i.f32())));
    g.check("rotation_translation", |i, o| {
        let (q, t) = (i.q(), i.v3());
        put!(o, Mat44::rotation_translation(q, t), Mat44::inverse_rotation_translation(q, t));
    });
    g.check("construct", |i, o| {
        let (a, b, s) = (i.v3(), i.v3(), i.f32());
        put!(o, Mat44::translation(a), Mat44::scale(a), Mat44::scale_uniform(s), Mat44::outer_product(a, b));
    });
    g.check("cross_product", |i, o| put!(o, Mat44::cross_product(i.v3())));
    g.check("quat_multiply", |i, o| {
        let q = i.q();
        put!(o, Mat44::quat_left_multiply(q), Mat44::quat_right_multiply(q));
    });
    g.check("look_at", |i, o| put!(o, Mat44::look_at(i.v3(), i.v3(), i.v3())));
    g.check("perspective", |i, o| put!(o, Mat44::perspective(i.f32(), i.f32(), i.f32(), i.f32())));
    g.check("multiply", |i, o| put!(o, i.m() * i.m()));
    g.check("multiply_vector", |i, o| {
        let (a, b, c) = (i.m(), i.v3(), i.v4());
        put!(o, a * b, a * c, a.multiply_3x3(b), a.multiply_3x3_transposed(b));
    });
    g.check("multiply_3x3", |i, o| {
        let (a, b) = (i.r(), i.r());
        put!(o, a.multiply_3x3_mat(b), a.multiply_3x3_left_transposed(b), a.multiply_3x3_right_transposed(b));
    });
    g.check("arithmetic", |i, o| {
        let (a, b, s) = (i.m(), i.m(), i.f32());
        put!(o, a + b, a - b, -a, a * s, a == b, a.is_close(b, 1.0));
    });
    g.check("transposed", |i, o| {
        let a = i.m();
        put!(o, a.transposed(), a.transposed_3x3(), a.get_rotation_safe(), a.get_diagonal3(), a.get_diagonal4());
    });
    g.check("inversed", |i, o| put!(o, i.m().inversed()));
    g.check("inversed_transform", |i, o| {
        let a = Mat44::rotation_translation(i.q(), i.v3());
        put!(o, a.inversed(), a.inversed_rotation_translation(), a.inversed_3x3());
    });
    g.check("inversed_3x3", |i, o| {
        let a = i.m();
        put!(o, a.get_determinant_3x3(), a.adjointed_3x3(), a.inversed_3x3());
        let inverse = a.try_inversed_3x3();
        put!(o, inverse.is_some(), inverse.unwrap_or(Mat44::zero()));
    });
    g.check("quaternion", |i, o| put!(o, Mat44::rotation(i.q()).get_quaternion(), i.m().get_quaternion()));
    g.check("direction_preserving", |i, o| {
        let a = i.r();
        put!(o, a.get_direction_preserving_matrix(), a.get_rotation());
    });
    g.check("translated_scaled", |i, o| {
        let (a, b) = (i.m(), i.v3());
        put!(o, a.pre_translated(b), a.post_translated(b), a.pre_scaled(b), a.post_scaled(b));
    });
    g.check("decompose", |i, o| {
        let (m, s) = i.m().decompose();
        put!(o, m, s);
    });
}

#[test]
fn dvec3() {
    let g = Golden::load("math.dvec3");
    g.check("arithmetic", |i, o| {
        let (a, b, s) = (i.d3(), i.d3(), i.f64());
        put!(o, a + b, a - b, a * b, a / b, a * s, s * a, a / s, -a, (a / b).is_nan());
    });
    g.check("assign", |i, o| {
        let (mut a, b, s, c) = (i.d3(), i.d3(), i.f64(), i.v3());
        a += b;
        put!(o, a);
        a *= b;
        put!(o, a);
        a -= b;
        put!(o, a);
        a *= s;
        put!(o, a);
        a /= s;
        put!(o, a);
        a += c;
        put!(o, a);
        a -= c;
        put!(o, a);
    });
    g.check("mixed", |i, o| {
        let (a, b, c) = (i.d3(), i.v3(), i.v4());
        put!(o, a + b, a - b, DVec3::from(b), DVec3::from(c));
        put!(o, DVec3::fused_multiply_add(a, b.into(), c.into()));
    });
    g.check("min_max", |i, o| {
        let (a, b, c) = (i.d3(), i.d3(), i.d3());
        put!(o, DVec3::min(a, b), DVec3::max(a, b), DVec3::clamp(c, a, b), a.abs());
    });
    g.check("compare", |i, o| {
        let (a, b) = (i.d3(), i.d3());
        let compare = [DVec3::equals, DVec3::less, DVec3::less_or_equal, DVec3::greater, DVec3::greater_or_equal];
        for c in compare.map(|f| f(a, b)) {
            put!(o, c, c.get_trues(), c.test_any_true(), c.test_all_true());
        }
        put!(o, a == b);
    });
    g.check("bits", |i, o| {
        let (a, b, c) = (i.d3(), i.d3(), i.d3());
        put!(o, DVec3::select(a, b, c), DVec3::or(a, b), DVec3::xor(a, b), DVec3::and(a, b));
        put!(o, a.get_sign(), a.get_trues());
    });
    g.check("reduce", |i, o| {
        let (a, b) = (i.d3(), i.d3());
        put!(o, a.dot(b), a.length_sq(), a.length());
        put!(o, a.is_close(b, 1.0), a.is_near_zero(1.0), a.is_normalized(0.5));
    });
    g.check("cross", |i, o| put!(o, i.d3().cross(i.d3())));
    g.check("normalized", |i, o| {
        let a = i.d3();
        put!(o, a.normalized(), a.reciprocal(), a.sqrt());
    });
    g.check("round", |i, o| {
        let a = i.d3();
        put!(o, a.prepare_round_to_zero(), a.prepare_round_to_inf());
        put!(o, a.to_vec3_round_down(), a.to_vec3_round_up(), Vec3::from(a));
    });
}

#[test]
fn dmat44() {
    let g = Golden::load("math.dmat44");
    g.check("rotation_translation", |i, o| {
        let (q, t) = (i.q(), i.d3());
        put!(o, DMat44::rotation(q), DMat44::rotation_translation(q, t), DMat44::inverse_rotation_translation(q, t));
    });
    g.check("construct", |i, o| {
        let (a, b, c) = (i.m(), i.d3(), i.v3());
        put!(o, DMat44::from(a), DMat44::from_rotation(a, b), DMat44::translation(b), DMat44::scale(c));
    });
    g.check("to_mat44", |i, o| {
        let a = i.dm();
        put!(o, a.to_mat44(), a.get_rotation(), a.transposed_3x3(), a.get_quaternion());
        put!(o, a.get_direction_preserving_matrix());
    });
    g.check("multiply", |i, o| {
        let (a, b) = (i.dm(), i.dm());
        put!(o, a * b, a == b, a.is_close(b, 1.0));
    });
    g.check("multiply_mat44", |i, o| put!(o, i.dm() * i.m()));
    g.check("multiply_vector", |i, o| {
        let (a, b, c) = (i.dm(), i.v3(), i.d3());
        put!(o, a * b, a * c, a.multiply_3x3(b), a.multiply_3x3_d(c), a.multiply_3x3_transposed(b));
    });
    g.check("inversed", |i, o| {
        let a = i.dm();
        put!(o, a.inversed(), a.inversed_rotation_translation());
    });
    g.check("translated_scaled", |i, o| {
        let (a, b, c) = (i.dm(), i.v3(), i.d3());
        put!(o, a.pre_translated(b), a.pre_translated_d(c), a.post_translated(b), a.post_translated(c));
        put!(o, a.pre_scaled(b), a.post_scaled(b));
    });
    g.check("decompose", |i, o| {
        let (m, s) = i.dm().decompose();
        put!(o, m, s);
    });
}

fn vector<const R: usize>(i: &mut In) -> Vector<R> {
    Vector(i.f32s())
}

/// One in three matrices holds small integers.
fn matrix<const R: usize, const C: usize>(i: &mut In) -> Matrix<R, C> {
    let small = i.u32() == 0;
    Matrix(std::array::from_fn(|_| Vector(std::array::from_fn(|_| if small { i.i32() as f32 } else { i.f32() }))))
}

fn push<const R: usize, const C: usize>(o: &mut Out, m: &Matrix<R, C>) {
    m.0.iter().for_each(|column| o.f32s(&column.0));
}

fn inverse<const N: usize>(i: &mut In, o: &mut Out) {
    let m = matrix::<N, N>(i);
    let mut inv = Matrix::zero();
    o.bool(inv.set_inversed(&m));
    push(o, &inv);
}

fn gauss<const N: usize, const M: usize>(i: &mut In, o: &mut Out) {
    let mut a = matrix::<N, N>(i);
    let mut b = matrix::<N, M>(i);
    let tolerance = if i.u32() == 0 { 1.0e-16 } else { 1.0e-2 };
    o.bool(gaussian_elimination(&mut a, &mut b, tolerance));
    push(o, &a);
    push(o, &b);
}

fn eigen<const N: usize>(o: &mut Out, m: &Matrix<N, N>) {
    let mut vec = Matrix::identity();
    let mut val = Vector::zero();
    o.bool(eigen_value_symmetric(m, &mut vec, &mut val));
    o.f32s(&val.0);
    push(o, &vec);
}

fn eigen_random<const N: usize>(i: &mut In, o: &mut Out) {
    let b = Matrix::<N, N>(std::array::from_fn(|_| vector(i)));
    eigen(o, &(b * b.transposed() + Matrix::identity()));
}

#[test]
fn bvec16() {
    let g = Golden::load("math.bvec16");
    g.check("all", |i, o| {
        let bytes = |v: [u32; 4]| BVec16::new(std::array::from_fn(|k| v[k / 4].to_le_bytes()[k % 4]));
        let (x, y) = (bytes(i.u32s()), bytes(i.u32s()));
        for v in [BVec16::equals(x, y), BVec16::or(x, y), BVec16::xor(x, y), BVec16::and(x, y), BVec16::not(x)] {
            (0..4).for_each(|w| o.u32(u32::from_le_bytes(std::array::from_fn(|k| v[w * 4 + k]))));
        }
        o.u32(x.get_trues());
        o.bool(x.test_any_true());
        o.bool(x.test_all_true());
        o.bool(x == y);
    });
}

#[test]
fn half_float() {
    use RoundingMode::{ToNearest, ToNegInf, ToPosInf};
    use half_float_conversion::*;
    let to_f = |v: u32| to_float(UVec4::new(v, 0, 0, 0)).get_x();
    let all_modes = |o: &mut Out, v: f32| {
        [ToNegInf, ToPosInf, ToNearest].into_iter().for_each(|m| o.u32(from_float(v, m).into()));
    };
    // FNV-1a over 32 bit words
    let hash = |h: u32, v: u32| (h ^ v).wrapping_mul(0x0100_0193);

    let g = Golden::load("math.half");
    g.check("to_float_all", |i, o| {
        let first = i.u32();
        o.u32((first..first + 2048).fold(0x811c_9dc5, |h, v| hash(h, to_f(v).to_bits())));
    });
    g.check("boundaries", |i, o| {
        let first = i.u32();
        let mut h = 0x811c_9dc5;
        for v in first..first + 1024 {
            let a = to_f(v);
            let b = if v == 0x7bff { 65536.0 } else { to_f(v + 1) };
            for f in [a, (a + b) * 0.5] {
                for offset in [-1, 0, 1] {
                    for sign in 0..2_u32 {
                        let bits = f.to_bits();
                        if bits == 0 && offset < 0 {
                            continue;
                        }
                        let x = f32::from_bits(bits.wrapping_add_signed(offset) | (sign << 31));
                        for mode in [ToNegInf, ToPosInf, ToNearest] {
                            h = hash(h, from_float(x, mode).into());
                        }
                    }
                }
            }
        }
        o.u32(h);
    });
    g.check("from_float", |i, o| {
        let exact = i.u32() != 0;
        let raw = i.u32();
        let exponent = if i.u32() == 0 { 255 } else { i.u32() };
        for v in [raw, (raw & 0x807f_ffff) | (exponent << 23)] {
            if exact || v & 0x7fff_ffff <= 0x7f80_0000 {
                all_modes(o, f32::from_bits(v));
            }
        }
    });
    g.check("special", |i, o| all_modes(o, i.f32()));
    g.check("to_float", |i, o| o.u32s(&to_float(i.u4()).reinterpret_as_int().store_int4()));
}

#[test]
fn matrix_and_vector() {
    let g = Golden::load("math.matrix");
    g.check("vector", |i, o| {
        let (a, b, s) = (vector::<5>(i), vector::<5>(i), i.f32());
        for v in [a * s, a / s, a + b, a - b, -a, a.normalized()] {
            o.f32s(&v.0);
        }
        o.f32(a.dot(b));
        o.f32(a.length_sq());
        o.f32(a.length());
        o.bool(a == b);
        o.bool(a.is_zero());
        o.bool(a.is_near_zero(1.0e-12));
        o.bool(a.is_close(b, 1.0e-12));
        o.bool(a.is_normalized(1.0e-6));
    });
    g.check("multiply", |i, o| {
        let (a, b, v) = (matrix::<3, 5>(i), matrix::<5, 4>(i), vector::<5>(i));
        push(o, &(a * b));
        o.f32s(&(a * v).0);
        push(o, &a.transposed());
    });
    g.check("arithmetic", |i, o| {
        let (a, b, s) = (matrix::<3, 4>(i), matrix::<3, 4>(i), i.f32());
        for m in [a * s, a + b, a - b] {
            push(o, &m);
        }
        o.bool(a == b);
        o.bool(a.is_zero());
        o.bool(a.is_identity());
        push(o, &Matrix::<3, 4>::diagonal(&vector::<3>(i)));
    });
    g.check("inverse2", inverse::<2>);
    g.check("inverse3", inverse::<3>);
    g.check("inverse4", inverse::<4>);
    g.check("inverse6", inverse::<6>);
}

#[test]
fn gaussian() {
    let g = Golden::load("math.gaussian");
    g.check("g1x1", gauss::<1, 1>);
    g.check("g2x3", gauss::<2, 3>);
    g.check("g3x2", gauss::<3, 2>);
    g.check("g4x4", gauss::<4, 4>);
    g.check("g6x1", gauss::<6, 1>);
    g.check("dynamic", |i, o| {
        let n = i.u32() as usize;
        let small = i.u32() == 0;
        let (mut a, mut b) = (DynMatrix::new(n, n), DynMatrix::new(n, 1));
        for r in 0..n {
            for c in 0..n {
                a[(r, c)] = if small { i.i32() as f32 } else { i.f32() };
            }
            b[(r, 0)] = i.f32();
        }
        o.bool(gaussian_elimination(&mut a, &mut b, 1.0e-16));
        (0..n).for_each(|r| o.f32(b[(r, 0)]));
    });
}

#[test]
fn eigen_values() {
    let g = Golden::load("math.eigen");
    g.check("inertia", |i, o| {
        let rotation = Mat44::rotation(i.q());
        let x = i.f32();
        let y = if i.u32() == 0 { x } else { i.f32() };
        let z = if i.u32() == 0 { y } else { i.f32() };
        let unit = if i.u32() == 0 { 1.0e6 } else { 1.0 };
        let scale = Mat44::scale(Vec3::new(x, y, z) * unit);
        let mut m = Matrix::<3, 3>::zero();
        m.copy_part(&rotation.multiply_3x3_mat(scale).multiply_3x3_right_transposed(rotation), 0, 0, 3, 3, 0, 0);
        eigen(o, &m);
    });
    g.check("diagonal", |i, o| {
        let m = Matrix::<3, 3>::diagonal(&Vector::<3>(std::array::from_fn(|_| i.i32() as f32)));
        eigen(o, &m);
    });
    g.check("n1", eigen_random::<1>);
    g.check("n2", eigen_random::<2>);
    g.check("n4", eigen_random::<4>);
    g.check("n6", eigen_random::<6>);
    g.check("failure", |i, o| {
        let mut m = Matrix::<3, 3>::diagonal(&vector::<3>(i));
        m[(0, 1)] = f32::NAN;
        m[(1, 0)] = f32::NAN;
        m[(0, 2)] = i.f32();
        m[(2, 0)] = m[(0, 2)];
        eigen(o, &m);
    });
}

#[test]
fn hash() {
    let g = Golden::load("math.hash");
    g.check("vec3", |i, o| {
        let v = i.v3();
        o.u64(v.get_hash());
        o.u64(v.store_float3().get_hash());
    });
    g.check("dvec3", |i, o| {
        let v = i.d3();
        o.u64(v.get_hash());
        o.u64(v.store_double3().get_hash());
    });
}

#[test]
fn color() {
    let color = |i: &mut In| {
        let [r, g, b, a] = i.u32().to_le_bytes();
        Color { r, g, b, a }
    };
    let g = Golden::load("math.color");
    g.check("distinct", |i, o| o.u32(Color::get_distinct_color(i.u32() as usize).get_u32()));
    g.check("gradient", |i, o| o.u32(Color::green_red_gradient(i.f32()).get_u32()));
    g.check("multiply", |i, o| o.u32((color(i) * color(i)).get_u32()));
    g.check("intensity", |i, o| o.u32((color(i) * i.f32()).get_u32()));
    g.check("constants", |_, o| {
        use Color as C;
        let first = [C::BLACK, C::DARK_RED, C::RED, C::DARK_GREEN, C::GREEN, C::DARK_BLUE, C::BLUE, C::YELLOW];
        let second = [C::PURPLE, C::CYAN, C::ORANGE, C::DARK_ORANGE, C::GREY, C::LIGHT_GREY, C::WHITE];
        first.iter().chain(&second).for_each(|c| o.u32(c.get_u32()));
    });
}
