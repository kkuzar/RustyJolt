// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The attributes and defaults of the settings of all shapes, and the parameters of their constructors.

use super::vec3;
use rustyjolt_geometry::{IndexedTriangle, Plane};
use rustyjolt_math::*;
use rustyjolt_physics::*;
use rustyjolt_stream::*;
use rustyjolt_testkit::{Golden, In, Out};
use std::sync::Arc;

/// Writes an object as text, and again after reading it.
fn write<T: ShapeSettings + HasRTTI>(o: &mut Out, object: &T) {
    let mut factory = Factory::default();
    for class in [T::RTTI, SphereShapeSettings::RTTI, PhysicsMaterialSimple::RTTI] {
        assert!(factory.register(class));
    }
    let (mut bytes, mut again) = (Vec::new(), Vec::new());
    write_object(object, EStreamType::Text, &mut bytes).unwrap();
    write_object(&*read_object::<T>(&bytes, &factory).unwrap(), EStreamType::Text, &mut again).unwrap();
    assert_eq!(bytes, again);
    o.u32(bytes.len() as u32);
    bytes.resize(bytes.len().next_multiple_of(4), 0);
    bytes.as_chunks::<4>().0.iter().for_each(|c| o.u32(u32::from_le_bytes([c[0], c[1], c[2], c[3]])));
}

fn material(i: &mut In) -> Option<PhysicsMaterialRef> {
    let [r, g, b, a] = i.u32().to_le_bytes();
    Some(Arc::new(PhysicsMaterialSimple { debug_name: "Material".into(), debug_color: Color { r, g, b, a } }))
}

#[test]
fn shape_settings() {
    let golden = Golden::load("phys.shape_settings");
    golden.check("convex", |i, o| {
        let ([a, b, c, d], v, w, m) = (i.f32s(), vec3(i), vec3(i), material(i));
        write(o, &CapsuleShapeSettings::new(a, b, m.clone()));
        write(o, &TaperedCapsuleShapeSettings::new(a, b, c, m.clone()));
        write(o, &CylinderShapeSettings::new(a, b, c, m.clone()));
        write(o, &TaperedCylinderShapeSettings::new(a, b, c, d, m.clone()));
        write(o, &TriangleShapeSettings::new(v, w, v + w, a, m.clone()));
        write(o, &ConvexHullShapeSettings::new(vec![v, w], a, m));
        write(o, &ConvexHullShapeSettings::default());
    });
    golden.check("other", |i, o| {
        let ([a, b], v, w, [x, y, z, s]) = (i.f32s(), vec3(i), vec3(i), i.f32s());
        let (rotation, user_data, m) = (Quat::new(x, y, z, s), i.u32(), material(i));
        let sphere: Arc<dyn ShapeSettings> = Arc::new(SphereShapeSettings::new(a, None));
        write(o, &PlaneShapeSettings::new(Plane::new(v, a), m.clone(), b));
        write(o, &PlaneShapeSettings { plane: Plane::new(v, a), ..Default::default() });
        write(o, &EmptyShapeSettings::new(v));
        write(o, &ScaledShapeSettings::new(sphere.clone(), v));
        write(o, &RotatedTranslatedShapeSettings::new(v, rotation, sphere.clone()));
        write(o, &OffsetCenterOfMassShapeSettings::new(v, sphere.clone()));
        let mut base = CompoundShapeSettings::default();
        base.add_shape(v, rotation, sphere.clone(), user_data);
        base.add_shape(-v, Quat::identity(), sphere, 0);
        write(o, &StaticCompoundShapeSettings { base: base.clone() });
        write(o, &MutableCompoundShapeSettings { base });
        let vertices = [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]].map(|[x, y, z]| Float3::new(x, y, z));
        let triangles = vec![IndexedTriangle::new(0, 2, 1, 0, user_data)];
        let mut mesh = MeshShapeSettings::from_indexed(vertices.into(), triangles, vec![m.clone()]);
        write(o, &mesh);
        mesh.build_quality = EBuildQuality::FavorBuildSpeed;
        write(o, &mesh);
        write(o, &HeightFieldShapeSettings::new(vec![a, b, b, a], v, w, 2, vec![0], vec![m]));
        write(o, &HeightFieldShapeSettings::default());
    });
}
