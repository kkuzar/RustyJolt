// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::common::{Approx, assert_approx};
use crate::physics_step_listener_tests::physics_test_context::PhysicsTestContext;
use crate::test_layers::layers;
use rustyjolt_geometry::Triangle;
use rustyjolt_math::{Mat44, Quat, RVec3, Vec3};
use rustyjolt_physics::*;

/// A flat mesh of 7 x 7 squares: only its outer edges are active.
fn create_mesh_shape() -> Shape {
    let mut triangles = Vec::new();
    for z in 0..7 {
        for x in 0..7 {
            let [x, z] = [x, z].map(|v| v as f32 - 3.5);
            let (v, v_xz) = (Vec3::new(x, 0.0, z), Vec3::new(x + 1.0, 0.0, z + 1.0));
            triangles.push(Triangle::new(v, Vec3::new(x, 0.0, z + 1.0), v_xz, 0, 0));
            triangles.push(Triangle::new(v, v_xz, Vec3::new(x + 1.0, 0.0, z), 0, 0));
        }
    }
    MeshShapeSettings::new(&triangles, Vec::new()).create().unwrap()
}

/// A cube without friction that slides over the shape: its start and its body.
fn create_cube_slide(
    shape: &Shape,
    check_active_edges: bool,
    [height, velocity_y, velocity_x]: [f32; 3],
    quality: EMotionQuality,
) -> (PhysicsTestContext, BodyID, RVec3, Vec3) {
    let c = PhysicsTestContext::new(1.0 / 60.0, 1);

    // Set simulation settings
    c.system.set_physics_settings(PhysicsSettings { check_active_edges, ..Default::default() });

    // Create frictionless floor
    let (floor_type, floor_layer) = (EMotionType::Static, layers::NON_MOVING);
    let (rotation, discrete) = (Quat::identity(), EMotionQuality::Discrete);
    let floor = c.create_body_with_shape(
        shape.clone(),
        RVec3::zero(),
        rotation,
        floor_type,
        discrete,
        floor_layer,
        EActivation::DontActivate,
    );
    let bodies = c.system.get_body_interface();
    bodies.set_friction(floor, 0.0);

    // Create box. The context makes bodies without damping.
    let (position, velocity) = (RVec3::from(Vec3::new(-3.0, height, 0.0)), Vec3::new(velocity_x, velocity_y, 0.0));
    let (extent, activation) = (Vec3::replicate(0.1), EActivation::Activate);
    let cube = c.create_box(position, rotation, EMotionType::Dynamic, quality, layers::MOVING, extent, activation);
    bodies.set_linear_velocity(cube, velocity);
    bodies.set_friction(cube, 0.0);
    (c, cube, position, velocity)
}

/// The box moves over internal edges without a collision if they are not active. Otherwise it hits one and stops.
fn check_cube_slide(
    c: &PhysicsTestContext,
    cube: BodyID,
    check_active_edges: bool,
    expected_position: RVec3,
    velocity: Vec3,
    tolerances: [f32; 2],
) {
    let bodies = c.system.get_body_interface();
    let position = bodies.get_position(cube);
    if check_active_edges {
        assert_approx!(position, expected_position, tolerances[0]);
        assert_approx!(bodies.get_linear_velocity(cube), velocity, tolerances[1]);
    } else {
        assert!(position.get_x() < expected_position.get_x() - 1.0);
    }
}

/// Slides a cube over the shape and its mirror image.
pub(super) fn test_discrete_cube_slide(shape: Shape) {
    let scaled = ScaledShape::new(shape.clone(), Vec3::new(-1.0, 1.0, 1.0)).unwrap().into();
    for shape in [shape, scaled] {
        for check_active_edges in [false, true] {
            const SIMULATION_TIME: f32 = 2.0;
            let start = [0.1 - PhysicsSettings::default().penetration_slop, 0.0, 3.0];
            let (c, cube, position, velocity) =
                create_cube_slide(&shape, check_active_edges, start, EMotionQuality::Discrete);
            c.simulate(SIMULATION_TIME, || ());
            let expected = position + SIMULATION_TIME * velocity;
            check_cube_slide(&c, cube, check_active_edges, expected, velocity, [1.0e-3, 2.0e-3]);
        }
    }
}

/// As [`test_discrete_cube_slide`], in one step.
pub(super) fn test_linear_cast_cube_slide(shape: Shape) {
    let scaled = ScaledShape::new(shape.clone(), Vec3::new(-1.0, 1.0, 1.0)).unwrap().into();
    for shape in [shape, scaled] {
        for check_active_edges in [false, true] {
            // The box starts a little bit above the floor and ends 0.5 * the penetration slop below it, so that if no
            // internal edges are hit the motion should not be stopped. Without the vertical velocity back face culling
            // would ignore the face.
            let slop = PhysicsSettings::default().penetration_slop;
            let start = [0.1 + slop, -1.5 * slop * 60.0, 6.0 * 60.0];
            let (c, cube, position, velocity) =
                create_cube_slide(&shape, check_active_edges, start, EMotionQuality::LinearCast);

            // To avoid extra vertical velocity being picked up in 1 step, zero gravity
            c.zero_gravity();
            c.simulate_single_step();
            let expected = position + velocity / 60.0;
            check_cube_slide(&c, cube, check_active_edges, expected, velocity, [1.0e-4, 1.0e-4]);
        }
    }
}

/// A capsule that is long enough to always give a horizontal penetration axis with active edges.
fn create_probe_capsule() -> Shape {
    CapsuleShape::new(1.0, CAPSULE_RADIUS, None).unwrap().into()
}

const CAPSULE_RADIUS: f32 = 0.1;

/// Keeps the probe above y = 0, so that it does not hit a back face.
const PROBE_OFFSET: f32 = 0.1;

/// `expected`: the contact on 2 and the penetration axis of each hit. `hits` has the same for what was found.
fn check_match(hits: &[(Vec3, Vec3)], expected: &[[Vec3; 2]], accuracy_sq: f32) {
    assert_eq!(hits.len(), expected.len(), "{hits:?}");
    for [position, axis] in expected {
        let found = |(point, normal): &(Vec3, Vec3)| {
            point.is_close(*position, accuracy_sq) && normal.normalized().is_close(*axis, accuracy_sq)
        };
        assert!(hits.iter().any(found), "no hit at {position:?} with axis {axis:?}: {hits:?}");
    }
}

/// The places on the edges of the flat shape that a probe touches, and the axes. Internal edges give 2 hits.
fn edge_cases(active_edges_only: bool) -> [(Vec3, Vec<[Vec3; 2]>); 6] {
    let v = Vec3::new;
    let up = v(0.0, -1.0, 0.0);
    let internal = |position: Vec3, a: Vec3, b: Vec3| {
        let [a, b] = if active_edges_only { [up, up] } else { [a, b] };
        (position, vec![[position, a], [position, b]])
    };
    let active = |position: Vec3, axis: Vec3| (position, vec![[position, axis]]);
    [
        active(v(-3.5, 0.0, 0.0), v(1.0, 0.0, 0.0)),
        active(v(3.5, 0.0, 0.0), v(-1.0, 0.0, 0.0)),
        active(v(0.0, 0.0, -3.5), v(0.0, 0.0, 1.0)),
        active(v(0.0, 0.0, 3.5), v(0.0, 0.0, -1.0)),
        internal(v(-2.5, 0.0, 0.0), v(-1.0, 0.0, 0.0), v(1.0, 0.0, 0.0)),
        internal(v(0.0, 0.0, -2.5), v(0.0, 0.0, -1.0), v(0.0, 0.0, -1.0)),
    ]
}

fn test_collide_shape(shape: &Shape, scale: Vec3, active_edges_only: bool) {
    let mut settings = CollideShapeSettings::default();
    settings.base.active_edge_mode =
        if active_edges_only { EActiveEdgeMode::CollideOnlyWithActive } else { EActiveEdgeMode::CollideWithAll };
    let capsule = create_probe_capsule();

    let test = |probe: Vec3, expected: &[[Vec3; 2]]| {
        let mut collector = AllHitCollisionCollector::<CollideShapeResult, _>::default();
        CollisionDispatch::collide_shape_vs_shape(
            &capsule,
            shape,
            Vec3::one(),
            scale,
            &Mat44::translation(probe + Vec3::new(0.0, PROBE_OFFSET, 0.0)),
            &Mat44::identity(),
            SubShapeIDCreator::default(),
            SubShapeIDCreator::default(),
            &settings,
            &mut collector,
            ShapeFilterArg::default(),
        );
        let hits: Vec<_> = collector.hits.iter().map(|h| (h.contact_point_on2, h.penetration_axis)).collect();
        check_match(&hits, expected, 1.0e-8);
    };
    for (position, expected) in edge_cases(active_edges_only) {
        test(position, &expected);
    }

    // An interior diagonal
    let position = Vec3::new(-3.0, 0.0, 0.0);
    let axes = if active_edges_only {
        [Vec3::new(0.0, -1.0, 0.0); 2]
    } else {
        [Vec3::new(1.0, 0.0, -1.0), Vec3::new(-1.0, 0.0, 1.0)].map(|a| (scale * a).normalized())
    };
    test(position, &axes.map(|axis| [position, axis]));
}

// CPP: ActiveEdgesTests::CollideShapeMesh
#[test]
fn collide_shape_mesh() {
    let shape = create_mesh_shape();
    for scale in [Vec3::one(), Vec3::new(-1.0, 1.0, 1.0)] {
        for active_edges_only in [false, true] {
            test_collide_shape(&shape, scale, active_edges_only);
        }
    }
}

fn test_cast_shape(shape: &Shape, scale: Vec3, active_edges_only: bool) {
    let mut settings = ShapeCastSettings::default();
    settings.base.active_edge_mode =
        if active_edges_only { EActiveEdgeMode::CollideOnlyWithActive } else { EActiveEdgeMode::CollideWithAll };
    settings.return_deepest_point = true;
    let capsule = create_probe_capsule();

    let v = Vec3::new;
    let gap = 1.1 * CAPSULE_RADIUS;
    let length = 0.2 * CAPSULE_RADIUS;
    let casts = [
        (v(-4.0, 0.0, 0.0), v(0.5, 0.0, 0.0)),
        (v(4.0, 0.0, 0.0), v(-0.5, 0.0, 0.0)),
        (v(0.0, 0.0, -4.0), v(0.0, 0.0, 0.5)),
        (v(0.0, 0.0, 4.0), v(0.0, 0.0, -0.5)),
        (v(-2.5 - gap, 0.0, 0.0), v(length, 0.0, 0.0)),
        (v(0.0, 0.0, -2.5 - gap), v(0.0, 0.0, length)),
    ];
    for ((start, direction), (_, expected)) in casts.into_iter().zip(edge_cases(active_edges_only)) {
        let mut collector = AllHitCollisionCollector::<ShapeCastResult, _>::default();
        let start = Mat44::translation(start + v(0.0, PROBE_OFFSET, 0.0));
        CollisionDispatch::cast_shape_vs_shape_local_space(
            &ShapeCast::new(&capsule, Vec3::one(), start, direction),
            &settings,
            shape,
            scale,
            ShapeFilterArg::default(),
            &Mat44::identity(),
            SubShapeIDCreator::default(),
            SubShapeIDCreator::default(),
            &mut collector,
        );
        let hits: Vec<_> = collector.hits.iter().map(|h| (h.base.contact_point_on2, h.base.penetration_axis)).collect();
        check_match(&hits, &expected, 1.0e-6);
    }
}

// CPP: ActiveEdgesTests::CastShapeMesh
#[test]
fn cast_shape_mesh() {
    let shape = create_mesh_shape();
    for scale in [Vec3::one(), Vec3::new(-1.0, 1.0, 1.0)] {
        for active_edges_only in [false, true] {
            test_cast_shape(&shape, scale, active_edges_only);
        }
    }
}

// CPP: ActiveEdgesTests::DiscreteCubeSlideMesh
#[test]
fn discrete_cube_slide_mesh() {
    test_discrete_cube_slide(create_mesh_shape());
}

// CPP: ActiveEdgesTests::LinearCastCubeSlideMesh
#[test]
fn linear_cast_cube_slide_mesh() {
    test_linear_cast_cube_slide(create_mesh_shape());
}

// CPP: ActiveEdgesTests::TestNonManifoldMesh
#[test]
fn non_manifold_mesh() {
    // Test 3 triangles in a plane that all share the same edge.
    // Normally the shared edge would not be active, but since the mesh is non-manifold we expect all of them to be active.
    let (z, x) = (Vec3::axis_z(), Vec3::axis_x());
    let triangles = [
        Triangle::new(-z, z, x, 0, 0),
        Triangle::new(z, -z, -x, 0, 0),
        Triangle::new(z, -z, Vec3::new(-0.5, 0.0, 0.0), 0, 0),
    ];
    let shape = MeshShapeSettings::new(&triangles, Vec::new()).create().unwrap();
    let sphere = SphereShape::new(0.1, None).unwrap().into();
    let mut settings = CollideShapeSettings::default();
    settings.base.active_edge_mode = EActiveEdgeMode::CollideOnlyWithActive;

    // Collide a sphere on both sides of the active edge so that a 45 degree normal will be found then the edge is active.
    // An inactive edge will return a normal that is perpendicular to the plane.
    // On the first side we expect one interior hit because the sphere is above the triangle and 2 active edge hits that
    // provide a normal pointing towards the sphere. On the other side there are 2 triangles below the sphere.
    for (offset, expected) in [(0.05, [1, 2]), (-0.05, [2, 1])] {
        let mut collector = AllHitCollisionCollector::<CollideShapeResult, _>::default();
        CollisionDispatch::collide_shape_vs_shape(
            &sphere,
            &shape,
            Vec3::one(),
            Vec3::one(),
            &Mat44::translation(Vec3::new(offset, 0.05, 0.0)),
            &Mat44::identity(),
            SubShapeIDCreator::default(),
            SubShapeIDCreator::default(),
            &settings,
            &mut collector,
            ShapeFilterArg::default(),
        );
        assert_eq!(collector.hits.len(), 3);

        let (mut num_interior, mut num_on_shared_edge) = (0, 0);
        for hit in &collector.hits {
            let axis = hit.penetration_axis.normalized();
            if hit.contact_point_on2.is_close(Vec3::new(offset, 0.0, 0.0), 1.0e-12) {
                assert_approx!(axis, Vec3::new(0.0, -1.0, 0.0));
                num_interior += 1;
            } else if hit.contact_point_on2.is_near_zero(1.0e-12) {
                assert_approx!(axis, Vec3::new(-offset.signum(), -1.0, 0.0).normalized(), 1.0e-5);
                num_on_shared_edge += 1;
            }
        }
        assert_eq!([num_interior, num_on_shared_edge], expected);
    }
}
