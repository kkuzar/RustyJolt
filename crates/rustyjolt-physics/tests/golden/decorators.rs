// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! See `oracle/src/PhysDecorators.cpp`.

#![cfg_attr(not(feature = "double-precision"), expect(clippy::useless_conversion))] // `RVec3` to `Vec3`

use super::{put, put_result, vec3};
use rustyjolt_geometry::{AABox, Plane};
use rustyjolt_math::*;
use rustyjolt_physics::*;
use rustyjolt_stream::StreamIn;
use rustyjolt_testkit::{Golden, In, Out};
use std::array::from_fn;
use std::cell::RefCell;
use std::collections::BTreeMap;
use std::sync::Arc;

fn put4(o: &mut Out, v: Vec4) {
    o.f32s(&[v[0], v[1], v[2], v[3]]);
}

fn quat(i: &mut In) -> Quat {
    let [x, y, z, w] = i.f32s();
    Quat::new(x, y, z, w)
}

fn transform(i: &mut In) -> Mat44 {
    let rotation = quat(i);
    Mat44::rotation_translation(rotation, vec3(i))
}

/// `sScale` of the oracle.
fn scale(i: &mut In) -> Vec3 {
    i.u32();
    vec3(i)
}

/// `sRotation` of the oracle.
fn rotation(i: &mut In) -> Quat {
    i.u32();
    quat(i)
}

fn shape(i: &mut In) -> Shape {
    let depth = i.u32();
    shape_with_depth(i, true, depth)
}

fn shape_with_depth(i: &mut In, plane: bool, depth: u32) -> Shape {
    let shape: Shape = if depth == 0 {
        match i.u32() {
            0 | 4 if plane => {
                let plane = Plane::new(vec3(i), i.f32());
                PlaneShape::new(plane, None, i.f32()).unwrap().into()
            }
            1 | 4 | 5 => BoxShape::new(vec3(i), DEFAULT_CONVEX_RADIUS, None).unwrap().into(),
            2 | 6 => SphereShape::new(i.f32(), None).unwrap().into(),
            _ => EmptyShape::new(vec3(i)).unwrap().into(),
        }
    } else {
        let kind = i.u32();
        let inner = shape_with_depth(i, plane, depth - 1);
        match kind {
            0 => ScaledShape::new(inner, scale(i)).unwrap().into(),
            1 => RotatedTranslatedShape::new(vec3(i), rotation(i), inner).unwrap().into(),
            _ => OffsetCenterOfMassShape::new(inner, vec3(i)).unwrap().into(),
        }
    };
    shape.set_user_data(i.u32().into());
    shape
}

fn id(i: &mut In) -> SubShapeIDCreator {
    SubShapeIDCreator::default().push_id(i.u32(), 4)
}

fn back_face_mode(i: &mut In) -> EBackFaceMode {
    [EBackFaceMode::IgnoreBackFaces, EBackFaceMode::CollideWithBackFaces][i.u32() as usize]
}

/// Remembers for which shapes it was called.
#[derive(Default)]
struct Filter(RefCell<Vec<u32>>);

impl ShapeFilter for Filter {
    fn should_collide(&self, shape2: &Shape, id2: SubShapeID, _: BodyID) -> bool {
        self.0.borrow_mut().extend([shape2.get_sub_type() as u32, id2.get_value()]);
        true
    }

    fn should_collide_pair(&self, s1: &Shape, id1: SubShapeID, s2: &Shape, id2: SubShapeID, _: BodyID) -> bool {
        let words = [s1.get_sub_type() as u32, id1.get_value(), s2.get_sub_type() as u32, id2.get_value()];
        self.0.borrow_mut().extend(words);
        true
    }
}

/// Calls `f` with a filter and writes for which shapes it was called.
fn filtered(o: &mut Out, f: impl FnOnce(ShapeFilterArg)) {
    let filter = Filter::default();
    f(ShapeFilterArg::new(&filter));
    o.u32s(&filter.0.borrow());
}

fn context() -> TransformedShape {
    TransformedShape { body_id: BodyID::new(7), ..Default::default() }
}

fn put_transformed(o: &mut Out, ts: &TransformedShape) {
    let p = ts.shape_position_com;
    o.u32(ts.shape.as_ref().unwrap().get_sub_type() as u32);
    #[cfg(not(feature = "double-precision"))]
    put(o, p);
    #[cfg(feature = "double-precision")]
    o.f64s(&[p[0], p[1], p[2]]);
    put4(o, ts.shape_rotation.get_xyzw());
    put(o, ts.get_shape_scale());
    o.u32(ts.body_id.get_index_and_sequence_number());
    o.u32(ts.sub_shape_id_creator.get_id().get_value());
}

fn queries(i: &mut In, o: &mut Out) {
    let shape = shape(i);
    let local = shape.get_local_bounds();
    [shape.get_center_of_mass(), local.min, local.max].into_iter().for_each(|v| put(o, v));
    o.u32(shape.get_sub_shape_id_bits_recursive());
    o.f32s(&[shape.get_inner_radius(), shape.get_volume()]);
    o.bool(shape.must_be_static());
    let mass = shape.get_mass_properties();
    o.f32(mass.mass);
    (0..4).for_each(|c| put4(o, mass.inertia.get_column4(c)));
    o.u32(shape.get_stats_recursive(&mut BTreeMap::new()).num_triangles);
    o.u64(shape.get_user_data());
    o.u64(shape.get_sub_shape_user_data(SubShapeID::default()));

    let (scale, any_scale, transform) = (scale(i), vec3(i), transform(i));
    let world = shape.get_world_space_bounds(transform, scale);
    put(o, world.min);
    put(o, world.max);
    o.bool(shape.is_valid_scale(scale));
    o.bool(shape.is_valid_scale(any_scale));
    put(o, shape.make_scale_valid(any_scale));
    o.bool(shape.is_valid_scale(Vec3::new(1.0, 0.0, 1.0)));

    let (leaf, remainder) = shape.get_leaf_shape(SubShapeID::default()).unwrap();
    o.u32s(&[leaf.get_sub_type() as u32, remainder.get_value()]);
    for _ in 0..2 {
        put(o, shape.get_surface_normal(SubShapeID::default(), vec3(i)));
        let mut face = Face::default();
        shape.get_supporting_face(SubShapeID::default(), vec3(i), scale, transform, &mut face);
        o.u32(face.len() as u32);
        face.iter().for_each(|&v| put(o, v));
    }

    let (position, rotation) = (transform.get_translation(), transform.get_quaternion());
    let (child, remainder) = shape.get_sub_shape_transformed_shape(SubShapeID::default(), position, rotation, scale);
    put_transformed(o, &child);
    o.u32(remainder.get_value());

    let mut collector = AllHitCollisionCollector::default();
    collector.set_context(Some(&context()));
    let id = id(i);
    filtered(o, |filter| {
        shape.collect_transformed_shapes(&AABox::biggest(), position, rotation, scale, id, &mut collector, filter);
    });
    shape.transform_shape(transform.pre_scaled(scale), &mut collector);
    o.u32(collector.hits.len() as u32);
    for ts in &collector.hits {
        put_transformed(o, ts);
        let shape = ts.shape.as_ref().unwrap();
        if shape.get_type() == EShapeType::Convex {
            continue;
        }
        let (position, scale) = (Vec3::from(ts.shape_position_com), ts.get_shape_scale());
        let mut triangles = shape.get_triangles_start(&AABox::biggest(), position, ts.shape_rotation, scale);
        let mut vertices = [Float3::default(); 3 * 32];
        loop {
            let mut materials: [PhysicsMaterialRef; 32] = from_fn(|_| Arc::new(PhysicsMaterialBase) as _);
            let count = triangles.get_triangles_next(32, &mut vertices, Some(&mut materials));
            assert_eq!(materials.iter().filter(|m| Arc::ptr_eq(m, default_physics_material())).count(), count);
            if count == 0 {
                break;
            }
            vertices[..3 * count].iter().for_each(|&v| put(o, v.into()));
        }
    }
}

fn rays(i: &mut In, o: &mut Out) {
    let shape = shape(i);
    for _ in 0..4 {
        let origin = vec3(i);
        let (ray, id) = (RayCast { origin, direction: vec3(i) - 1.5 * origin }, id(i));
        let mut hit = RayCastResult { fraction: i.f32(), ..Default::default() };
        o.bool(shape.cast_ray(&ray, id, &mut hit));
        o.f32(hit.fraction);
        o.u32(hit.sub_shape_id2.get_value());

        let settings = RayCastSettings {
            back_face_mode_convex: back_face_mode(i),
            treat_convex_as_solid: i.u32() != 0,
            ..Default::default()
        };
        let mut all = AllHitCollisionCollector::default();
        all.set_context(Some(&context()));
        if i.u32() == 0 {
            all.reset_early_out_fraction(0.0);
        }
        filtered(o, |filter| shape.cast_ray_all(&ray, &settings, id, &mut all, filter));
        o.u32(all.hits.len() as u32);
        for hit in all.hits {
            o.u32(hit.body_id.get_index_and_sequence_number());
            o.f32(hit.fraction);
            o.u32(hit.sub_shape_id2.get_value());
        }

        let mut points = AllHitCollisionCollector::default();
        points.set_context(Some(&context()));
        let point = vec3(i);
        filtered(o, |filter| shape.collide_point(point, id, &mut points, filter));
        o.u32(points.hits.len() as u32);
        for hit in points.hits {
            o.u32s(&[hit.body_id.get_index_and_sequence_number(), hit.sub_shape_id2.get_value()]);
        }
    }
}

fn volumes(i: &mut In, o: &mut Out) {
    let (shape, scale, transform) = (shape(i), scale(i), transform(i));
    let mut vertices: [_; 8] = from_fn(|v| CollideSoftBodyVertex {
        position: vec3(i),
        inv_mass: i.u32() as f32,
        largest_penetration: i.f32(),
        collision_plane: Plane::new(Vec3::axis_x(), v as f32),
        colliding_shape_index: -1,
    });
    shape.collide_soft_body_vertices(transform, scale, &mut vertices, 7);
    for v in vertices {
        put(o, v.collision_plane.get_normal());
        o.f32s(&[v.collision_plane.get_constant(), v.largest_penetration]);
        o.u32(v.colliding_shape_index as u32);
    }

    let surface = Plane::new(vec3(i), i.f32());
    // A plane does not support it
    if !shape.must_be_static() {
        let volume = shape.get_submerged_volume(transform, scale, &surface);
        o.f32s(&[volume.total_volume, volume.submerged_volume]);
        put(o, volume.center_of_buoyancy);
    }
}

fn save(shape: &Shape) -> Vec<u8> {
    let mut bytes = Vec::new();
    shape.save_with_children(&mut bytes, &mut ShapeToIDMap::new(), &mut MaterialToIDMap::new()).unwrap();
    bytes
}

fn create(i: &mut In, o: &mut Out) {
    let mut write = |settings: &Arc<dyn ShapeSettings>| {
        let result = settings.create();
        o.bool(result.is_ok());
        let bytes = result.map_or_else(
            |e| e.0.as_bytes().to_vec(),
            |shape| {
                let bytes = save(&shape);
                let (mut data, mut shapes, mut materials) = (&bytes[..], Vec::new(), Vec::new());
                let mut stream = StreamIn::without_factory(&mut data);
                let restored = Shape::restore_with_children(&mut stream, &mut shapes, &mut materials);
                assert_eq!(save(&restored.unwrap().unwrap()), bytes);
                bytes
            },
        );
        o.u32(bytes.len() as u32);
        bytes.iter().for_each(|&b| o.u32(b.into()));
    };

    /// Reads the user data.
    fn finish(i: &mut In, mut settings: impl ShapeSettings) -> Arc<dyn ShapeSettings> {
        settings.base_mut().user_data = i.u32().into();
        Arc::new(settings)
    }
    let source =
        |settings: Option<&Arc<dyn ShapeSettings>>| settings.cloned().map(ShapeSource::from).unwrap_or_default();

    let mut normal = vec3(i);
    if i.u32() == 0 {
        normal *= 1.01;
    }
    let plane = Plane::new(normal, i.f32());
    let settings = PlaneShapeSettings::new(plane, None, i.f32());
    let plane = finish(i, settings);
    write(&plane);
    let settings = EmptyShapeSettings::new(vec3(i));
    let empty = finish(i, settings);
    write(&empty);
    let sphere: Arc<dyn ShapeSettings> = Arc::new(SphereShapeSettings::new(i.f32(), None));

    let mut scale = vec3(i);
    if i.u32() == 0 {
        scale.set_component(i.u32() as usize, 1.0e-7);
    }
    let inner = [None, Some(&plane), Some(&empty), Some(&sphere), Some(&sphere), Some(&sphere)];
    let settings = ScaledShapeSettings::new(source(inner[i.u32() as usize]), scale);
    let scaled = finish(i, settings);
    write(&scaled);
    let (position, rotation) = (vec3(i), rotation(i));
    let inner = [None, Some(&plane), Some(&empty), Some(&sphere), Some(&scaled), Some(&scaled)];
    let settings = RotatedTranslatedShapeSettings::new(position, rotation, source(inner[i.u32() as usize]));
    let rotated = finish(i, settings);
    write(&rotated);
    let offset = vec3(i);
    let inner = [None, Some(&plane), Some(&empty), Some(&sphere), Some(&rotated), Some(&rotated)];
    let settings = OffsetCenterOfMassShapeSettings::new(offset, source(inner[i.u32() as usize]));
    write(&finish(i, settings));
}

fn pair(i: &mut In) -> [Shape; 2] {
    let plane1 = i.u32() == 0;
    [plane1, !plane1].map(|plane| {
        let depth = i.u32();
        shape_with_depth(i, plane, depth)
    })
}

fn collect_faces_mode(i: &mut In) -> ECollectFacesMode {
    if i.u32() == 0 { ECollectFacesMode::NoFaces } else { ECollectFacesMode::CollectFaces }
}

fn collide(i: &mut In, o: &mut Out) {
    for _ in 0..3 {
        let [shape1, shape2] = pair(i);
        let (scale1, scale2, transform1, transform2) = (scale(i), scale(i), transform(i), transform(i));
        let mut settings = CollideShapeSettings::default();
        settings.base.collect_faces_mode = collect_faces_mode(i);
        settings.max_separation_distance = i.f32();
        let (id1, id2) = (id(i), id(i));
        let mut all = AllHitCollisionCollector::default();
        all.set_context(Some(&context()));
        filtered(o, |filter| {
            CollisionDispatch::collide_shape_vs_shape(
                &shape1,
                &shape2,
                scale1,
                scale2,
                &transform1,
                &transform2,
                id1,
                id2,
                &settings,
                &mut all,
                filter,
            );
        });
        o.u32(all.hits.len() as u32);
        all.hits.iter().for_each(|hit| put_result(o, hit));
    }
}

fn cast(i: &mut In, o: &mut Out) {
    for _ in 0..6 {
        let [shape1, shape2] = pair(i);
        let (scale1, scale2, transform2, start) = (scale(i), scale(i), transform(i), transform(i));
        let direction = vec3(i) - 1.5 * start.get_translation();
        let mut settings = ShapeCastSettings::default();
        settings.base.collect_faces_mode = collect_faces_mode(i);
        settings.back_face_mode_convex = back_face_mode(i);
        settings.use_shrunken_shape_and_convex_radius = i.u32() != 0;
        settings.return_deepest_point = i.u32() != 0;
        settings.extra_convex_radius = 0.1 * i.u32() as f32;
        let (id1, id2) = (id(i), id(i));
        let mut all = AllHitCollisionCollector::default();
        all.set_context(Some(&context()));
        if let Some(&fraction) = [0.3, -4.0].get(i.u32() as usize) {
            all.reset_early_out_fraction(fraction);
        }
        let cast = ShapeCast::new(&shape1, scale1, start, direction);
        filtered(o, |filter| {
            CollisionDispatch::cast_shape_vs_shape_local_space(
                &cast,
                &settings,
                &shape2,
                scale2,
                filter,
                &transform2,
                id1,
                id2,
                &mut all,
            );
        });
        o.u32(all.hits.len() as u32);
        for hit in &all.hits {
            put_result(o, &hit.base);
            o.f32(hit.fraction);
            o.bool(hit.is_back_face_hit);
        }
    }
}

#[test]
fn decorators() {
    let g = Golden::load("phys.decorators");
    g.check("queries", queries);
    g.check("rays", rays);
    g.check("volumes", volumes);
    g.check("create", create);
    g.check("collide", collide);
    g.check("cast", cast);
}
