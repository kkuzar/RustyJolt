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
