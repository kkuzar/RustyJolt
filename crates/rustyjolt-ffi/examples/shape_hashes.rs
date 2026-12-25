// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! As `scene_hashes`: one body of each shape falls on a mesh, a height field and a plane. Then the queries.

#[path = "scene_hashes.rs"]
#[allow(dead_code)]
mod scene_hashes;

use rustyjolt::core::{JobSystemThreadPool, hash_bytes};
use rustyjolt::geometry::{IndexedTriangle, Plane};
use rustyjolt::math::{Float3, Mat44, Quat, RMat44, RVec3, Real, Vec3};
use rustyjolt::physics::*;
use scene_hashes::{add, world};

const SEED: u64 = 0xcbf2_9ce4_8422_2325;

fn hull() -> Shape {
    let points = [
        [-0.5, 0.0, 0.0],
        [0.5, 0.0, 0.0],
        [0.0, -0.75, 0.0],
        [0.0, 0.75, 0.0],
        [0.0, 0.0, -0.5],
        [0.0, 0.0, 0.5],
        [0.375, 0.375, 0.375],
    ];
    let points = points.map(|[x, y, z]| Vec3::new(x, y, z)).to_vec();
    ConvexHullShapeSettings::new(points, 0.05, None).create().unwrap()
}

fn mesh() -> Shape {
    let (mut vertices, mut triangles) = (Vec::new(), Vec::new());
    for i in 0..17_u16 {
        for j in 0..17_u16 {
            let y = f32::from((7 * i + 5 * j) % 4) * 0.25;
            vertices.push(Float3::new(f32::from(i) * 2.0 - 16.0, y, f32::from(j) * 2.0 - 16.0));
            if i < 16 && j < 16 {
                let a = u32::from(i) * 17 + u32::from(j);
                triangles.push(IndexedTriangle::new(a, a + 1, a + 17, 0, 0));
                triangles.push(IndexedTriangle::new(a + 17, a + 1, a + 18, 0, 0));
            }
        }
    }
    MeshShapeSettings::from_indexed(vertices, triangles, vec![]).create().unwrap()
}

fn height_field() -> Shape {
    let height = |i: u16| match (i % 16, i / 16) {
        (3, 3) => HeightFieldShape::NO_COLLISION_VALUE,
        (x, z) => f32::from((3 * x + 5 * z) % 4) * 0.25,
    };
    let (offset, samples) = (Vec3::new(-8.0, 0.0, -8.0), (0..256).map(height).collect());
    HeightFieldShapeSettings::new(samples, offset, Vec3::one(), 16, vec![], vec![]).create().unwrap()
}

/// All shapes of dynamic bodies.
fn shapes() -> [Shape; 12] {
    let box_shape = |x, y, z| Shape::from(BoxShape::new(Vec3::new(x, y, z), 0.05, None).unwrap());
    let capsule = Shape::from(CapsuleShape::new(0.5, 0.25, None).unwrap());
    let cylinder = Shape::from(CylinderShape::new(0.5, 0.25, 0.05, None).unwrap());
    let mut compound = StaticCompoundShapeSettings::default();
    compound.base.add_shape(Vec3::zero(), Quat::identity(), box_shape(0.5, 0.125, 0.125), 0);
    let sphere = SphereShape::new(0.25, None).unwrap();
    compound.base.add_shape(Vec3::new(0.5, 0.25, 0.0), Quat::identity(), Shape::from(sphere), 0);
    compound.base.add_shape(Vec3::new(-0.5, 0.0, 0.0), Quat::new(0.6, 0.0, 0.0, 0.8), cylinder.clone(), 0);
    let tapered_cylinder = |top| TaperedCylinderShapeSettings::new(0.5, top, 0.5, 0.05, None).create().unwrap();
    let moved = RotatedTranslatedShape::new(Vec3::new(0.25, 0.0, 0.0), Quat::new(0.6, 0.0, 0.0, 0.8), capsule.clone());
    let offset = Vec3::new(0.0, -0.125, 0.0);
    [
        SphereShape::new(0.5, None).unwrap().into(),
        box_shape(0.5, 0.25, 0.375),
        capsule,
        cylinder,
        TaperedCapsuleShapeSettings::new(0.5, 0.25, 0.375, None).create().unwrap(),
        tapered_cylinder(0.25),
        tapered_cylinder(0.0),
        hull(),
        compound.create().unwrap(),
        ScaledShape::new(hull(), Vec3::new(1.0, -1.5, 0.5)).unwrap().into(),
        moved.unwrap().into(),
        OffsetCenterOfMassShape::new(box_shape(0.5, 0.25, 0.375), offset).unwrap().into(),
    ]
}

fn scene() -> PhysicsSystem {
    let system = world(50.0);
    let bodies = system.get_body_interface();
    let ground = |shape: Shape, x: Real| {
        let position = RVec3::new(x, 0.5, 0.0);
        let body = BodyCreationSettings::new(shape, position, Quat::identity(), EMotionType::Static, ObjectLayer(0));
        bodies.create_and_add_body(&body, EActivation::DontActivate).unwrap();
    };
    ground(mesh(), 0.0);
    ground(height_field(), 30.0);
    ground(PlaneShape::new(Plane::new(Vec3::axis_y(), 0.0), None, 12.0).unwrap().into(), -30.0);
    let [v1, v2, v3] = [Vec3::new(-2.0, 0.0, -2.0), Vec3::new(-2.0, 0.0, 2.0), Vec3::new(2.0, 0.0, 0.0)];
    let triangle = TriangleShape::new(v1, v2, v3, 0.0, None).unwrap();
    let position = RVec3::new(0.0, 3.0, 0.0);
    let mut triangle =
        BodyCreationSettings::new(triangle, position, Quat::identity(), EMotionType::Kinematic, ObjectLayer(1));
    // The engine wants a mass, which a triangle does not have
    triangle.override_mass_properties = EOverrideMassProperties::MassAndInertiaProvided;
    triangle.mass_properties_override = MassProperties { mass: 1.0, inertia: Mat44::identity() };
    let triangle = bodies.create_and_add_body(&triangle, EActivation::Activate).unwrap();
    bodies.set_linear_velocity(triangle, Vec3::new(0.25, 0.0, 0.0));

    let shapes = shapes();
    for x in [0.0, 30.0, -30.0] {
        for (i, shape) in shapes.iter().enumerate() {
            let (column, row) = ((i % 4) as f32, (i / 4) as f32);
            let position = Vec3::new(x + column * 3.0 - 4.5, 4.0 + i as f32 * 0.5, row * 3.0 - 3.0);
            add(&system, shape, RVec3::zero() + position);
        }
    }
    system
}

/// The bytes of `World::cast_rays` without the upper half of the IDs, which is the number of a world.
fn rays(system: &PhysicsSystem) -> Vec<u8> {
    let mut bytes = Vec::new();
    for i in 0..1024_u16 {
        let origin = Vec3::new(f32::from(i % 32) * 2.5 - 38.75, 20.0, f32::from(i / 32) * 0.5 - 7.75);
        let ray = RRayCast { origin: RVec3::zero() + origin, direction: Vec3::new(1.0, -30.0, 0.5) };
        let hit = system.get_narrow_phase_query().cast_ray(&ray, 1.0 + f32::EPSILON, &(), &(), &());
        let Some(hit) = hit else {
            bytes.extend([0; 24]);
            continue;
        };
        let lock = system.get_body_lock_interface().read(hit.body_id).unwrap();
        let normal = lock.body().get_world_space_surface_normal(hit.sub_shape_id2, ray.get_point_on_ray(hit.fraction));
        bytes.extend(hit.body_id.get_index_and_sequence_number().to_le_bytes());
        bytes.extend(hit.sub_shape_id2.get_value().to_le_bytes());
        bytes.extend([hit.fraction, normal[0], normal[1], normal[2]].into_iter().flat_map(f32::to_le_bytes));
    }
    bytes
}

/// Adds the hits of a cast or of `collide_shape`, sorted by the fraction, the body and the part.
fn add_hits(bytes: &mut Vec<u8>, offset: RVec3, mut hits: Vec<(f32, f32, CollideShapeResult)>) {
    let key = |(order, _, hit): &(f32, f32, CollideShapeResult)| {
        let id = hit.body_id2.get_index_and_sequence_number();
        (*order, id, hit.sub_shape_id2.get_value(), hit.sub_shape_id1.get_value())
    };
    rustyjolt::core::quick_sort(&mut hits, |a, b| key(a) < key(b));
    for hit in &hits {
        let (_, id, sub_shape, query_sub_shape) = key(hit);
        bytes.extend([id, sub_shape, query_sub_shape].into_iter().flat_map(u32::to_le_bytes));
        bytes.extend([hit.1, hit.2.penetration_depth].into_iter().flat_map(f32::to_le_bytes));
        let point = offset + hit.2.contact_point_on2;
        #[allow(clippy::useless_conversion)] // Not with single precision
        bytes.extend((0..3).flat_map(|i| f64::from(point[i]).to_le_bytes()));
    }
}

/// `cast_shape_all`, `collide_shape` and `collide_point` at 64 places.
fn casts(system: &PhysicsSystem) -> Vec<u8> {
    let (query, all) = (system.get_narrow_phase_query(), ShapeFilterArg::default());
    let shape = &shapes()[8];
    let com = shape.get_center_of_mass();
    let mut bytes = Vec::new();
    for i in 0..64_u16 {
        let place = |y| RVec3::from(Vec3::new(f32::from(i) * 1.25 - 39.375, y, f32::from(i % 8) * 1.5 - 5.25));
        let rotation = Quat::new(0.6, 0.0, 0.0, 0.8);
        let transform = RMat44::rotation_translation(rotation, place(10.0));
        let cast = RShapeCast::from_world_transform(shape, Vec3::one(), transform, Vec3::new(0.0, -12.0, 0.0));
        let offset = cast.center_of_mass_start.get_translation();
        let settings = ShapeCastSettings { return_deepest_point: true, ..Default::default() };
        let mut hits = AllHitCollisionCollector::default();
        query.cast_shape(&cast, &settings, offset, &mut hits, &(), &(), &(), all);
        let hits = hits.hits.into_iter().map(|h| (h.get_early_out_fraction(), h.fraction, h.base)).collect();
        add_hits(&mut bytes, offset, hits);

        let transform = RMat44::rotation_translation(rotation, place(1.0)).pre_translated(com);
        let offset = transform.get_translation();
        let settings = CollideShapeSettings { max_separation_distance: 0.25, ..Default::default() };
        let mut hits = AllHitCollisionCollector::default();
        query.collide_shape(shape, Vec3::one(), transform, &settings, offset, &mut hits, &(), &(), &(), all);
        add_hits(&mut bytes, offset, hits.hits.into_iter().map(|h| (-h.penetration_depth, 0.0, h)).collect());

        let mut hits = AllHitCollisionCollector::default();
        query.collide_point(place(0.875), &mut hits, &(), &(), &(), all);
        let mut hits: Vec<_> = hits.hits.iter().map(|h| (h.body_id, h.sub_shape_id2.get_value())).collect();
        rustyjolt::core::quick_sort(&mut hits, |a, b| a < b);
        for (id, sub_shape) in hits {
            bytes.extend([id.get_index_and_sequence_number(), sub_shape].into_iter().flat_map(u32::to_le_bytes));
        }
    }
    bytes
}

/// The names and the hashes of the state after 600 steps, of the rays and of the other queries.
pub fn hashes(num_threads: usize) -> [(&'static str, u64); 3] {
    let pool = JobSystemThreadPool::new(Some(num_threads - 1)).unwrap();
    let system = scene();
    system.optimize_broad_phase().unwrap();
    for _ in 0..600 {
        assert_eq!(system.update(1.0 / 60.0, 1, &pool.job_system()), EPhysicsUpdateError::NONE);
    }
    let mut state = StateRecorder::default();
    system.save_state(&mut state, EStateRecorderState::ALL, None).unwrap();
    let hash = |bytes: &[u8]| hash_bytes(bytes, SEED);
    [("shapes", hash(state.get_data())), ("rays", hash(&rays(&system))), ("casts", hash(&casts(&system)))]
}

#[allow(dead_code)] // The test also includes this file
fn main() {
    let all = hashes(1);
    assert_eq!(all, hashes(4));
    for (name, hash) in all {
        println!("{name}={hash}");
    }
}
