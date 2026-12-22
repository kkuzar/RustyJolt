// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Contact points and internal edges with ties, NaN and many points.

use rustyjolt_math::{JPH_PI, Mat44, Quat, Vec3};
use rustyjolt_physics::*;
use rustyjolt_testkit::Random;

fn v(x: f32, z: f32) -> Vec3 {
    Vec3::new(x, 0.0, z)
}

fn regular_polygon(n: usize, radius: f32, start: f32) -> Face {
    let point = |i| Quat::rotation(Vec3::axis_y(), start + 2.0 * JPH_PI * i as f32 / n as f32) * v(radius, 0.0);
    (0..n).map(point).collect()
}

/// The contact points of two faces that touch, with `axis` as penetration axis.
fn contact_points(face1: &Face, face2: &Face, axis: Vec3) -> ContactPoints {
    let (mut p1, mut p2) = (ContactPoints::default(), ContactPoints::default());
    manifold_between_two_faces(v(7.0, 1.0), v(7.0, 2.0), axis, 0.1, face1, face2, &mut p1, &mut p2);
    assert_eq!(p1.len(), p2.len());
    p1
}

#[test]
fn small_and_degenerate_faces_give_the_contact_point() {
    let up = Vec3::axis_y();
    let square: Face = [v(-1.0, -1.0), v(-1.0, 1.0), v(1.0, 1.0), v(1.0, -1.0)].into_iter().collect();
    let face = |n: usize| -> Face { square[..n].iter().copied().collect() };
    for (n1, n2) in [(0, 0), (0, 4), (4, 0), (1, 4), (4, 1), (2, 2), (1, 1)] {
        assert_eq!(*contact_points(&face(n1), &face(n2), up), [v(7.0, 1.0)], "{n1} {n2}");
    }
    let edge: Face = [v(-0.5, 0.0), v(3.0, 0.0)].into_iter().collect();
    assert_eq!(contact_points(&edge, &square, up).len(), 2);
    assert_eq!(contact_points(&square, &edge, up).len(), 2);
    assert_eq!(contact_points(&square, &square, up).len(), 4);

    let line: Face = [v(0.0, 0.0), v(0.5, 0.0), v(1.0, 0.0)].into_iter().collect();
    let nan: Face = [Vec3::nan(); 4].into_iter().collect();
    for (face1, face2, axis) in [
        (&square, &square, Vec3::axis_x()),
        (&square, &square, Vec3::zero()),
        (&square, &square, Vec3::nan()),
        (&line, &square, up),
        (&nan, &square, up),
        (&square, &nan, up),
    ] {
        assert_eq!(*contact_points(face1, face2, axis), [v(7.0, 1.0)]);
    }
}

#[test]
fn more_points_than_fit_are_dropped() {
    // The first face has 32 points, so C++ writes outside its array here
    let (face1, face2) = (regular_polygon(32, 1.0, 0.0), regular_polygon(32, 1.0, JPH_PI / 32.0));
    let points = contact_points(&face1, &face2, Vec3::axis_y());
    assert!(points.len() >= 60, "{}", points.len());

    // The array is almost full or full
    for free in 0..3 {
        let mut p1: ContactPoints = (0..64 - free).map(|_| Vec3::zero()).collect();
        let mut p2 = p1.clone();
        let (c, axis) = (Vec3::zero(), Vec3::axis_y());
        manifold_between_two_faces(c, c, axis, 0.1, &face1, &face2, &mut p1, &mut p2);
        assert_eq!((p1.len(), p2.len()), (64, 64));
        assert!(p1[64 - free..] == points[..free]);
        p1.pop();
        p2.pop();
        manifold_between_two_faces(c, c, axis, 0.1, &Face::default(), &face2, &mut p1, &mut p2);
        manifold_between_two_faces(c, c, axis, 0.1, &Face::default(), &face2, &mut p1, &mut p2);
        assert_eq!((p1.len(), p2.len()), (64, 64));
    }

    // Faces that are not convex: each clipping plane goes through all edges
    let mut random = Random::default();
    let zigzag: Face = (0..32).map(|i| v(i as f32 / 16.0 - 1.0, if i % 2 == 0 { -1.0 } else { 1.0 })).collect();
    let mut most = 0;
    for _ in 0..1000 {
        let mut any: Face = Face::default();
        (0..32).for_each(|_| any.push(v(random.range(-1.0, 1.0), random.range(-1.0, 1.0))));
        let small = regular_polygon(3 + random.bits() as usize % 30, random.range(0.1, 1.4), random.range(0.0, 6.0));
        for (a, b) in [(&small, &zigzag), (&small, &any), (&any, &any), (&zigzag, &any), (&face1, &any)] {
            most = most.max(contact_points(a, b, Vec3::axis_y()).len());
            contact_points(a, b, -Vec3::axis_y());
        }
    }
    assert_eq!(most, 64);
}

#[test]
fn prune_takes_the_first_of_equal_points() {
    let up = Vec3::axis_y();
    let prune = |points: &[Vec3]| {
        let (mut p1, mut p2): (ContactPoints, _) = (points.iter().copied().collect(), ContactPoints::default());
        // The depth is the same everywhere; y finds the points again
        p1.iter().for_each(|&p| p2.push(p - up));
        prune_contact_points(up, &mut p1, &mut p2);
        assert!(p1.iter().zip(p2.iter()).all(|(&a, &b)| b == a - up));
        p1.iter().map(|p| p[1]).collect::<Vec<_>>()
    };
    let corners = [(-1.0, -1.0), (-1.0, 1.0), (1.0, 1.0), (1.0, -1.0)];
    let square = |n: usize| (0..n).map(|i| Vec3::new(corners[i % 4].0, i as f32, corners[i % 4].1)).collect::<Vec<_>>();
    for n in [5, 8, 64] {
        assert_eq!(prune(&square(n)), [0.0, 3.0, 2.0, 1.0]);
    }
    // No point is beside the line between the first two
    assert_eq!(prune(&[up; 5]), [1.0, 1.0]);
    let (mut p1, mut p2): (ContactPoints, _) = ([Vec3::nan(); 5].into_iter().collect(), [up; 5].into_iter().collect());
    prune_contact_points(up, &mut p1, &mut p2);
    assert_eq!((p1.len(), &*p2), (2, &[up; 2][..]));
}

/// A hit with the edge v0-v1 of a triangle. The normal of the triangle is up.
fn edge_hit(id: u32, depth: f32, [v0, v1, v2]: [Vec3; 3]) -> CollideShapeResult {
    CollideShapeResult {
        contact_point_on2: 0.5 * (v0 + v1),
        penetration_axis: Vec3::axis_x(),
        penetration_depth: depth,
        sub_shape_id2: SubShapeID::from_value(id),
        shape2_face: [v0, v1, v2].into_iter().collect(),
        ..Default::default()
    }
}

fn ids(hits: &[CollideShapeResult]) -> Vec<u32> {
    hits.iter().map(|hit| hit.sub_shape_id2.get_value()).collect()
}

#[test]
fn flush_keeps_the_order_of_equal_hits_and_removes_shared_edges() {
    // Triangles that share no vertex, then one that shares an edge with triangle 2
    let triangle = |i: u32| [v(0.0, 3.0 * i as f32), v(0.0, 3.0 * i as f32 + 1.0), v(1.0, 3.0 * i as f32)];
    let mut log = AllHitCollisionCollector::default();
    let mut collector = InternalEdgeRemovingCollector::new(&mut log, 1.0e-8);
    for (id, depth) in [(0, 1.0), (1, 2.0), (2, 1.0), (3, 2.0), (4, f32::NAN)] {
        collector.add_hit(&edge_hit(id, depth, triangle(id)));
    }
    let [v0, v1, _] = triangle(2);
    collector.add_hit(&edge_hit(5, 0.5, [v1, v0, v(-1.0, 6.0)]));
    // The same edge for another part of shape 1
    let other_part =
        CollideShapeResult { sub_shape_id1: SubShapeID::from_value(1), ..edge_hit(6, 0.5, [v1, v0, v(-1.0, 6.0)]) };
    collector.add_hit(&other_part);
    collector.flush();
    collector.flush();
    // After a flush nothing is voided
    collector.add_hit(&edge_hit(7, 0.5, triangle(2)));
    collector.on_body_end();
    assert_eq!(ids(&log.hits), [1, 3, 0, 2, 4, 6, 7]);
}

#[test]
fn a_new_collector_does_not_see_the_hits_of_a_dropped_one() {
    let edge = [v(0.0, 0.0), v(0.0, 1.0), v(1.0, 0.0)];
    let mut log = AllHitCollisionCollector::default();
    let mut collector = InternalEdgeRemovingCollector::new(&mut log, 1.0e-8);
    collector.add_hit(&CollideShapeResult { penetration_axis: -Vec3::axis_y(), ..edge_hit(0, 0.1, edge) });
    collector.add_hit(&edge_hit(1, 0.1, [v(9.0, 0.0), v(9.0, 1.0), v(8.0, 0.0)]));
    drop(collector);
    assert_eq!(ids(&log.hits), [0]);

    let mut collector = InternalEdgeRemovingCollector::new(&mut log, 1.0e-8);
    collector.add_hit(&edge_hit(2, 0.1, edge));
    collector.flush();
    assert_eq!(ids(&log.hits), [0, 2]);
}

#[test]
fn the_first_of_equally_close_edges_counts() {
    let square = [v(0.0, 0.0), v(0.0, 1.0), v(1.0, 1.0), v(1.0, 0.0)];
    let mut hit = edge_hit(1, 0.1, [square[0], square[1], square[2]]);
    hit.shape2_face.push(square[3]);
    hit.contact_point_on2 = v(0.5, 0.5);
    // All edges are equally close. The first is that from the last to the first vertex, which the other hit voids
    for (a, b, expected) in [(3, 0, vec![0]), (0, 1, vec![0, 1]), (1, 2, vec![0, 1]), (2, 3, vec![0, 1])] {
        let mut log = AllHitCollisionCollector::default();
        let mut collector = InternalEdgeRemovingCollector::new(&mut log, 1.0e-8);
        collector.add_hit(&edge_hit(0, 0.2, [square[a], square[b], v(9.0, 9.0)]));
        collector.add_hit(&hit);
        collector.flush();
        assert_eq!(ids(&log.hits), expected);
    }
}

#[test]
fn collide_shape_vs_shape_flushes() {
    fn collide(
        _: &Shape,
        _: &Shape,
        _: Vec3,
        _: Vec3,
        _: &Mat44,
        _: &Mat44,
        _: SubShapeIDCreator,
        _: SubShapeIDCreator,
        _: &CollideShapeSettings,
        collector: &mut CollideShapeCollector,
        _: ShapeFilterArg,
    ) {
        let face_hit = CollideShapeResult {
            penetration_axis: Vec3::axis_y(),
            ..edge_hit(1, 0.1, [v(0.0, 0.0), v(1.0, 0.0), v(0.0, 1.0)])
        };
        // The second hit waits for the first, which has the same edge
        collector.add_hit(&edge_hit(0, 0.2, [v(1.0, 0.0), v(0.0, 0.0), v(0.0, -1.0)]));
        collector.add_hit(&face_hit);
        collector.add_hit(&edge_hit(2, 0.1, [v(5.0, 0.0), v(6.0, 0.0), v(5.0, 1.0)]));
    }
    let mut dispatch = CollisionDispatch::default();
    dispatch.register_collide_shape(EShapeSubType::Sphere, EShapeSubType::Sphere, collide);
    assert!(dispatch.set_global().is_ok());

    let shape = Shape::from(SphereShape::new(1.0, None).unwrap());
    let mut settings = CollideShapeSettings::default();
    settings.base.active_edge_mode = EActiveEdgeMode::CollideWithAll;
    settings.base.collect_faces_mode = ECollectFacesMode::CollectFaces;
    let mut log = AllHitCollisionCollector::default();
    let (one, identity, id) = (Vec3::one(), Mat44::identity(), SubShapeIDCreator::default());
    InternalEdgeRemovingCollector::collide_shape_vs_shape(
        &shape,
        &shape,
        one,
        one,
        &identity,
        &identity,
        id,
        id,
        &settings,
        &mut log,
        ShapeFilterArg::default(),
    );
    assert_eq!(ids(&log.hits), [1, 2]);
}
