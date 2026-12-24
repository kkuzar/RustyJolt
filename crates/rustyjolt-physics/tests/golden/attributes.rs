// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The attributes of the ObjectStream.

use rustyjolt_geometry::*;
use rustyjolt_math::*;
use rustyjolt_physics::*;
use rustyjolt_stream::*;
use rustyjolt_testkit::{Golden, In, Out};
use std::sync::Arc;

fn vec3(i: &mut In) -> Vec3 {
    let [x, y, z] = i.f32s();
    Vec3::new(x, y, z)
}

fn vec4(i: &mut In) -> Vec4 {
    let [x, y, z, w] = i.f32s();
    Vec4::new(x, y, z, w)
}

/// Writes an object, and again after reading it.
fn write<T: SerializableObject + HasRTTI>(o: &mut Out, object: &T) {
    let mut factory = Factory::default();
    assert!(factory.register(T::RTTI) && factory.register(PhysicsMaterialSimple::RTTI));
    for stream_type in [EStreamType::Text, EStreamType::Binary] {
        let (mut bytes, mut again) = (Vec::new(), Vec::new());
        write_object(object, stream_type, &mut bytes).unwrap();
        write_object(&*read_object::<T>(&bytes, &factory).unwrap(), stream_type, &mut again).unwrap();
        assert_eq!(bytes, again);
        o.u32(bytes.len() as u32);
        bytes.resize(bytes.len().next_multiple_of(4), 0);
        bytes.as_chunks::<4>().0.iter().for_each(|c| o.u32(u32::from_le_bytes([c[0], c[1], c[2], c[3]])));
    }
}

fn convex_shape_settings(i: &mut In) -> ConvexShapeSettings {
    let mut settings = ConvexShapeSettings::default();
    settings.base.user_data = i.u32().into();
    settings.density = i.f32();
    let [r, g, b, a] = i.u32().to_le_bytes();
    if i.u32() != 0 {
        let debug_color = Color { r, g, b, a };
        settings.material = Some(Arc::new(PhysicsMaterialSimple { debug_name: "Material".into(), debug_color }));
    }
    settings
}

#[test]
fn attributes() {
    let g = Golden::load("phys.attributes");
    g.check("geometry", |i, o| {
        let (a, b, c, f, [x, y, z, m, u]) = (vec3(i), vec3(i), vec3(i), i.f32(), i.u32s());
        write(o, &AABox::new(a, b));
        write(o, &Plane::new(a, f));
        write(o, &Triangle::new(a, b, c, m, u));
        write(o, &IndexedTriangleNoMaterial { idx: [x, y, z] });
        write(o, &IndexedTriangle::new(x, y, z, m, u));
    });
    g.check("mass_properties", |i, o| {
        let mass = i.f32();
        write(o, &MassProperties { mass, inertia: Mat44::new(vec4(i), vec4(i), vec4(i), vec4(i)) });
    });
    g.check("shapes", |i, o| {
        write(o, &SphereShapeSettings { base: convex_shape_settings(i), radius: i.f32() });
        let (base, half_extent, convex_radius) = (convex_shape_settings(i), vec3(i), i.f32());
        write(o, &BoxShapeSettings { base, half_extent, convex_radius });
    });
}
