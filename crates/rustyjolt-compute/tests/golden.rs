// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Compares the functions of shaders with C++, bit by bit. See `oracle/src/ComputeMath.cpp`.

use rustyjolt_compute::hlsl::*;
use rustyjolt_testkit::{Golden, In, Out};

fn v2(i: &mut In) -> Float2 {
    let [x, y] = i.f32s();
    Float2::new(x, y)
}

fn v3(i: &mut In) -> Float3 {
    let [x, y, z] = i.f32s();
    Float3::new(x, y, z)
}

fn v4(i: &mut In) -> Float4 {
    let [x, y, z, w] = i.f32s();
    Float4::new(x, y, z, w)
}

fn put2(o: &mut Out, v: Float2) {
    o.f32s(&[v.x, v.y]);
}

fn put3(o: &mut Out, v: Float3) {
    o.f32s(&[v.x, v.y, v.z]);
}

fn put4(o: &mut Out, v: Float4) {
    o.f32s(&[v.x, v.y, v.z, v.w]);
}

fn put_int4(o: &mut Out, v: Int4) {
    o.u32s(&[v.x, v.y, v.z, v.w].map(|c| c as u32));
}

/// All operators and functions that the float vectors have in common, as `sVector` of the oracle.
macro_rules! vector {
    ($o:ident, $put:ident, $a:ident, $b:ident, $s:ident) => {
        for v in [$a + $b, $a - $b, $a * $b, $a / $b, $a * $s, $s * $a, $a / $s, -$a] {
            $put($o, v);
        }
        let mut c = $a;
        c += $b;
        $put($o, c);
        c -= $a;
        $put($o, c);
        c *= $a;
        $put($o, c);
        c /= $b;
        $put($o, c);
        c *= $s;
        $put($o, c);
        c /= $s;
        $put($o, c);
        $o.f32s(&[$a.dot($b), $a.length()]);
        $put($o, $a.normalize());
        $put($o, $a.min($b));
        $put($o, $a.max($b));
    };
}

#[test]
fn math() {
    let golden = Golden::load("compute.math");
    golden.check("float2", |i, o| {
        let (a, b, s) = (v2(i), v2(i), i.f32());
        vector!(o, put2, a, b, s);
    });
    golden.check("float3", |i, o| {
        let (a, b, s) = (v3(i), v3(i), i.f32());
        vector!(o, put3, a, b, s);
        for v in [a.cross(b), a.yzx(), a.zxy(), a.xzy()] {
            put3(o, v);
        }
    });
    golden.check("float4", |i, o| {
        let (a, b, s) = (v4(i), v4(i), i.f32());
        vector!(o, put4, a, b, s);
        put3(o, a.xyz());
        put3(o, a.yzx());
        put4(o, Float4::from_float3(a.xyz(), s));
        put_int4(o, a.as_int());
    });
    golden.check("round", |i, o| {
        let v = v4(i);
        put4(o, v.round());
        put_int4(o, v.to_int4());
        put_int4(o, v.round().to_int4());
    });
    golden.check("uint3", |i, o| {
        let [ax, ay, az, bx, by, bz] = i.u32s();
        let (a, b) = (UInt3::new(ax, ay, az), UInt3::new(bx, by, bz));
        let m = a.min(b);
        o.u32s(&[m.x, m.y, m.z]);
        put3(o, a.to_float3());
        let c = v3(i).to_uint3();
        o.u32s(&[c.x, c.y, c.z]);
    });
    golden.check("int4", |i, o| {
        let [x, y, z, w] = i.u32s().map(|c| c as i32);
        put4(o, Int4::new(x, y, z, w).to_float4());
    });
    for function in ["closest_point_on_line", "closest_point_on_segment"] {
        golden.check(function, |i, o| {
            let (a, ab) = (v3(i), v3(i));
            put3(o, get_closest_point_on_line(a, ab));
        });
    }
    golden.check("mat44", |i, o| {
        let (m, v) = ([v4(i), v4(i), v4(i), v4(i)], v3(i));
        put3(o, mat44_mul_3x4_vec3(&m, v));
        put3(o, mat44_mul_3x3_vec3(&m, v));
    });
    golden.check("plane", |i, o| {
        let (point, normal, plane) = (v3(i), v3(i), v4(i));
        put4(o, plane_from_point_and_normal(point, normal));
        put3(o, plane_get_normal(plane));
        o.f32(plane_signed_distance(plane, point));
    });
    golden.check("quat_mul_vec3", |i, o| {
        let (q, v) = (v4(i), v3(i));
        put3(o, quat_mul_vec3(q, v));
    });
    golden.check("quat_mul_quat", |i, o| {
        let (a, b) = (v4(i), v4(i));
        put4(o, quat_mul_quat(a, b));
    });
    golden.check("quat_imaginary_mul_quat", |i, o| {
        let (a, b) = (v3(i), v4(i));
        put4(o, quat_imaginary_mul_quat(a, b));
    });
    golden.check("quat_rotate_axis_z", |i, o| {
        let q = v4(i);
        put3(o, quat_rotate_axis_z(q));
        put4(o, quat_conjugate(q));
    });
    golden.check("rotation", |i, o| {
        let (a, b, p) = (v4(i), v4(i), v3(i));
        put3(o, quat_mul_vec3(a, p));
        put4(o, quat_mul_quat(a, b));
        put4(o, quat_imaginary_mul_quat(p, a));
        put3(o, quat_rotate_axis_z(a));
        let [x, y, z] = [Float3::new(1.0, 0.0, 0.0), Float3::new(0.0, 1.0, 0.0), Float3::new(0.0, 0.0, 1.0)]
            .map(|axis| quat_mul_vec3(a, axis));
        put4(o, quat_from_mat33(x, y, z));
    });
    golden.check("quat_from_mat33", |i, o| {
        let (a, b, c) = (v3(i), v3(i), v3(i));
        put4(o, quat_from_mat33(a, b, c));
    });
    golden.check("quat_from_mat33_ties", |i, o| {
        for _ in 0..16 {
            let (a, b, c) = (v3(i), v3(i), v3(i));
            put4(o, quat_from_mat33(a, b, c));
        }
    });
    golden.check("signed_zeros", |i, o| {
        for _ in 0..4 {
            let (a, b, q, r) = (v3(i), v3(i), v4(i), v4(i));
            put3(o, a.cross(b));
            put3(o, get_closest_point_on_line(a, b));
            put4(o, plane_from_point_and_normal(a, b));
            put3(o, quat_mul_vec3(q, a));
            put4(o, quat_mul_quat(q, r));
            put4(o, quat_imaginary_mul_quat(a, q));
            put3(o, quat_rotate_axis_z(q));
        }
    });
    golden.check("quat_decompress", |i, o| put4(o, quat_decompress(i.u32())));
    golden.check("vec3_decompress_unit", |i, o| put3(o, vec3_decompress_unit(i.u32())));
}
