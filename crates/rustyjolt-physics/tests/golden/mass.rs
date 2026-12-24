// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! See `oracle/src/PhysMass.cpp`.

use rustyjolt_geometry::Plane;
use rustyjolt_math::*;
use rustyjolt_physics::*;
use rustyjolt_stream::{BinaryState, StreamIn};
use rustyjolt_testkit::{Golden, In, Out};
use std::array::from_fn;

fn vec3(i: &mut In) -> Vec3 {
    let [x, y, z] = i.f32s();
    Vec3::new(x, y, z)
}

fn vec4(i: &mut In) -> Vec4 {
    let [x, y, z, w] = i.f32s();
    Vec4::new(x, y, z, w)
}

fn mat44(i: &mut In) -> Mat44 {
    let [x, y, z, w] = from_fn(|_| vec4(i));
    Mat44::new(x, y, z, w)
}

fn mass(i: &mut In) -> MassProperties {
    MassProperties { mass: i.f32(), inertia: mat44(i) }
}

fn put3(o: &mut Out, v: Vec3) {
    o.f32s(&[v[0], v[1], v[2]]);
}

fn put_mat(o: &mut Out, m: Mat44) {
    (0..4).map(|c| m.get_column4(c)).for_each(|c| o.f32s(&[c[0], c[1], c[2], c[3]]));
}

fn put_mass(o: &mut Out, m: &MassProperties) {
    o.f32(m.mass);
    put_mat(o, m.inertia);
}

#[test]
fn mass_properties() {
    let g = Golden::load("phys.mass_properties");
    for function in ["decompose", "decompose_singular"] {
        g.check(function, |i, o| {
            let result = mass(i).decompose_principal_moments_of_inertia();
            o.bool(result.is_some());
            if let Some((rotation, diagonal)) = result {
                put_mat(o, rotation);
                put3(o, diagonal);
            }
        });
    }
    g.check("solid_box", |i, o| {
        let mut m = MassProperties::default();
        put_mass(o, &m);
        m.set_mass_and_inertia_of_solid_box(vec3(i), i.f32());
        put_mass(o, &m);
        put3(o, MassProperties::get_equivalent_solid_box_size(m.mass, m.inertia.get_diagonal3()));
        put3(o, MassProperties::get_equivalent_solid_box_size(i.f32(), vec3(i)));
    });
    g.check("scale_to_mass", |i, o| {
        let mut m = mass(i);
        m.scale_to_mass(i.f32());
        put_mass(o, &m);
    });
    g.check("rotate", |i, o| {
        let mut m = mass(i);
        m.rotate(mat44(i));
        put_mass(o, &m);
    });
    g.check("translate", |i, o| {
        let mut m = mass(i);
        m.translate(vec3(i));
        put_mass(o, &m);
    });
    g.check("scale", |i, o| {
        let mut m = mass(i);
        m.scale(vec3(i));
        put_mass(o, &m);
    });
    g.check("equal", |i, o| {
        let (a, b) = (mass(i), mass(i));
        o.bool(a == b);
        o.bool(a != b);
    });
    g.check("binary_state", |i, o| {
        let m = mass(i);
        let mut bytes = Vec::new();
        m.save_binary_state(&mut bytes).unwrap();
        bytes.as_chunks::<4>().0.iter().for_each(|c| o.f32(f32::from_le_bytes([c[0], c[1], c[2], c[3]])));

        let mut restored = MassProperties::default();
        restored.restore_binary_state(&mut StreamIn::without_factory(&mut &bytes[..])).unwrap();
        put_mass(o, &restored);
        let cut = &mut &bytes[..bytes.len() - 1];
        assert!(restored.restore_binary_state(&mut StreamIn::without_factory(cut)).is_err());
    });
}

#[test]
fn scale_helpers() {
    use rustyjolt_physics::scale_helpers::*;
    let g = Golden::load("phys.scale_helpers");
    g.check("properties", |i, o| {
        let s = vec3(i);
        o.bool(is_not_scaled(s));
        o.bool(is_uniform_scale(s));
        o.bool(is_uniform_scale_xz(s));
        o.f32(scale_convex_radius(i.f32(), s));
        o.bool(is_inside_out(s));
        o.bool(is_zero_scale(s));
    });
    g.check("make", |i, o| {
        let s = vec3(i);
        put3(o, make_non_zero_scale(s));
        put3(o, make_uniform_scale(s));
        put3(o, make_uniform_scale_xz(s));
    });
    g.check("rotated", |i, o| {
        let (q, s) = (Quat::from(vec4(i)), vec3(i));
        o.bool(can_scale_be_rotated(q, s));
        put3(o, rotate_scale(q, s));
    });
}

/// `faces` are triangles in counterclockwise order.
fn submerged<const N: usize>(i: &mut In, o: &mut Out, faces: &[[usize; 3]]) {
    let transform = mat44(i);
    let points: [Vec3; N] = from_fn(|_| vec3(i));
    let surface = Plane::from(vec4(i));
    let mut buffer = [PolyhedronSubmergedVolumeCalculatorPoint::default(); N];
    let mut calculator = PolyhedronSubmergedVolumeCalculator::new(transform, points, &surface, &mut buffer);
    let reference = calculator.get_reference_point_idx();
    o.bool(calculator.are_all_above());
    o.bool(calculator.are_all_below());
    o.u32(reference as u32);
    if !calculator.are_all_above() {
        for &[a, b, c] in faces.iter().filter(|f| !f.contains(&reference)) {
            calculator.add_face(a, b, c);
            let (volume, center) = calculator.get_result();
            o.f32(volume);
            put3(o, center);
        }
    }
    let (volume, center) = calculator.get_result();
    o.f32(volume);
    put3(o, center);
    for p in buffer {
        put3(o, p.position);
        o.f32(p.distance_to_surface);
        o.bool(p.above_surface);
    }
}

#[test]
fn polyhedron_submerged_volume_calculator() {
    let g = Golden::load("phys.submerged");
    g.check("box", |i, o| {
        let quads = [[0, 2, 3, 1], [4, 6, 2, 0], [4, 5, 7, 6], [1, 3, 7, 5], [2, 6, 7, 3], [0, 1, 5, 4]];
        let faces: Vec<_> = quads.iter().flat_map(|&[a, b, c, d]| [[a, b, c], [a, c, d]]).collect();
        submerged::<8>(i, o, &faces);
    });
    g.check("tetrahedron", |i, o| submerged::<4>(i, o, &[[0, 1, 2], [0, 3, 1], [0, 2, 3], [1, 3, 2]]));
    g.check("no_points", |i, o| submerged::<0>(i, o, &[]));
}
