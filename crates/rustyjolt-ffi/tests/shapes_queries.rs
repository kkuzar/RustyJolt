// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT
//! All shapes, and the queries.

#[path = "../examples/shape_hashes.rs"]
#[allow(dead_code)]
mod shape_hashes;

use rustyjolt::core::hash_bytes;
use rustyjolt_ffi::*;
use std::sync::{Arc, Mutex, Weak};

const ONE: Quat = Quat { x: 0.0, y: 0.0, z: 0.0, w: 1.0 };
const ROTATED: Quat = Quat { x: 0.6, y: 0.0, z: 0.0, w: 0.8 };
const ZERO: Vec3 = Vec3 { x: 0.0, y: 0.0, z: 0.0 };

fn vec3(x: f32, y: f32, z: f32) -> Vec3 {
    Vec3 { x, y, z }
}

fn rvec3(x: f64, y: f64, z: f64) -> RVec3 {
    RVec3 { x, y, z }
}

fn floats(values: &[f32]) -> Vec<u8> {
    values.iter().flat_map(|v| v.to_le_bytes()).collect()
}

fn indices(values: &[u32]) -> Vec<u8> {
    values.iter().flat_map(|v| v.to_le_bytes()).collect()
}

fn empty_world(num_threads: u32) -> World {
    World::new(WorldSettings {
        broad_phase_layers: vec![0, 1],
        colliding_layers: vec![LayerPair { layer1: 0, layer2: 1 }, LayerPair { layer1: 1, layer2: 1 }],
        num_threads,
        max_bodies: 1024,
        max_body_pairs: 4096,
        max_contact_constraints: 4096,
        persisted_events: false,
    })
    .unwrap()
}

fn settings(shape: &Arc<Shape>, motion_type: MotionType, position: RVec3) -> BodySettings {
    BodySettings {
        shape: shape.clone(),
        motion_type,
        object_layer: u16::from(motion_type != MotionType::Static),
        position,
        rotation: ONE,
        linear_velocity: ZERO,
        angular_velocity: ZERO,
        friction: 0.2,
        restitution: 0.0,
        gravity_factor: 1.0,
        is_sensor: false,
        allow_sleeping: true,
        user_data: 0,
        collision_group: None,
        mass: None,
        linear_damping: 0.05,
        angular_damping: 0.05,
        freedom: Freedom::default(),
        linear_cast: false,
        enhanced_internal_edge_removal: false,
    }
}

fn add(world: &World, shape: &Arc<Shape>, motion_type: MotionType, position: RVec3) -> u64 {
    world.create_and_add_bodies(vec![settings(shape, motion_type, position)], true).unwrap()[0]
}

#[track_caller]
fn is_invalid<T>(result: Result<T, JoltError>) {
    assert!(matches!(result, Err(JoltError::InvalidArgument { .. })), "{:?}", result.err());
}

fn cube(half_extent: f32) -> Arc<Shape> {
    Arc::new(Shape::new_box(vec3(half_extent, half_extent, half_extent), 0.0).unwrap())
}

fn hull() -> Arc<Shape> {
    let corners = [-0.5, 0.0, 0.0, 0.5, 0.0, 0.0, 0.0, -0.75, 0.0, 0.0, 0.75, 0.0, 0.0, 0.0, -0.5, 0.0, 0.0, 0.5];
    Arc::new(Shape::convex_hull(&floats(&[&corners[..], &[0.375; 3]].concat()), 0.05).unwrap())
}

fn mesh() -> Arc<Shape> {
    let (mut vertices, mut triangles) = (vec![], vec![]);
    for i in 0..17_u16 {
        for j in 0..17_u16 {
            let y = f32::from((7 * i + 5 * j) % 4) * 0.25;
            vertices.extend([f32::from(i) * 2.0 - 16.0, y, f32::from(j) * 2.0 - 16.0]);
            if i < 16 && j < 16 {
                let a = u32::from(i) * 17 + u32::from(j);
                triangles.extend([a, a + 1, a + 17, a + 17, a + 1, a + 18]);
            }
        }
    }
    Arc::new(Shape::mesh(&floats(&vertices), &indices(&triangles)).unwrap())
}

fn height_field() -> Arc<Shape> {
    let height = |i: u16| match (i % 16, i / 16) {
        (3, 3) => f32::MAX,
        (x, z) => f32::from((3 * x + 5 * z) % 4) * 0.25,
    };
    let samples: Vec<_> = (0..256).map(height).collect();
    Arc::new(Shape::height_field(16, &floats(&samples), vec3(-8.0, 0.0, -8.0), vec3(1.0, 1.0, 1.0)).unwrap())
}

/// The shapes of `shape_hashes`.
fn shapes() -> [Arc<Shape>; 12] {
    let small_box = Arc::new(Shape::new_box(vec3(0.5, 0.25, 0.375), 0.05).unwrap());
    let capsule = Arc::new(Shape::capsule(0.5, 0.25).unwrap());
    let cylinder = Arc::new(Shape::cylinder(0.5, 0.25, 0.05).unwrap());
    let child = |shape, x, y, rotation| ChildShape { shape, position: vec3(x, y, 0.0), rotation };
    let compound = Shape::compound(vec![
        child(Arc::new(Shape::new_box(vec3(0.5, 0.125, 0.125), 0.05).unwrap()), 0.0, 0.0, ONE),
        child(Arc::new(Shape::sphere(0.25).unwrap()), 0.5, 0.25, ONE),
        child(cylinder.clone(), -0.5, 0.0, ROTATED),
    ]);
    [
        Arc::new(Shape::sphere(0.5).unwrap()),
        small_box.clone(),
        capsule.clone(),
        cylinder,
        Arc::new(Shape::tapered_capsule(0.5, 0.25, 0.375).unwrap()),
        Arc::new(Shape::tapered_cylinder(0.5, 0.25, 0.5, 0.05).unwrap()),
        Arc::new(Shape::tapered_cylinder(0.5, 0.0, 0.5, 0.05).unwrap()),
        hull(),
        Arc::new(compound.unwrap()),
        Arc::new(Shape::scaled(hull(), vec3(1.0, -1.5, 0.5)).unwrap()),
        Arc::new(Shape::moved(capsule, vec3(0.25, 0.0, 0.0), Some(ROTATED)).unwrap()),
        Arc::new(Shape::offset_center_of_mass(small_box, vec3(0.0, -0.125, 0.0)).unwrap()),
    ]
}

/// The scene of `shape_hashes` after 600 steps. `change` can replace the shapes.
fn scene(num_threads: u32, change: impl Fn(Arc<Shape>) -> Arc<Shape>) -> World {
    let world = empty_world(num_threads);
    let ground = |shape, x, y| add(&world, &change(shape), MotionType::Static, rvec3(x, y, 0.0));
    ground(Arc::new(Shape::new_box(vec3(50.0, 1.0, 50.0), 0.05).unwrap()), 0.0, -1.0);
    ground(mesh(), 0.0, 0.5);
    ground(height_field(), 30.0, 0.5);
    ground(Arc::new(Shape::plane(vec3(0.0, 1.0, 0.0), 0.0, 12.0).unwrap()), -30.0, 0.5);
    let triangle = Shape::triangle(vec3(-2.0, 0.0, -2.0), vec3(-2.0, 0.0, 2.0), vec3(2.0, 0.0, 0.0), 0.0).unwrap();
    let triangle = add(&world, &change(Arc::new(triangle)), MotionType::Kinematic, rvec3(0.0, 3.0, 0.0));
    world.set_velocity(triangle, vec3(0.25, 0.0, 0.0), ZERO).unwrap();
    let shapes = shapes().map(change);
    for x in [0.0, 30.0, -30.0] {
        for (i, shape) in (0_u8..).zip(&shapes) {
            let (column, row) = (f64::from(i % 4), f64::from(i / 4));
            let position = rvec3(x + column * 3.0 - 4.5, 4.0 + f64::from(i) * 0.5, row * 3.0 - 3.0);
            add(&world, shape, MotionType::Dynamic, position);
        }
    }
    world.optimize_broad_phase().unwrap();
    for _ in 0..600 {
        world.step(1.0 / 60.0, 1).unwrap();
    }
    world
}

/// The bytes for `cast_rays` with these rays.
fn ray_bytes(rays: &[(RVec3, Vec3)]) -> Vec<u8> {
    let mut bytes = Vec::new();
    for (o, d) in rays {
        for x in [o.x, o.y, o.z] {
            if position_size().unwrap() == 4 {
                bytes.extend((x as f32).to_le_bytes());
            } else {
                bytes.extend(x.to_le_bytes());
            }
        }
        bytes.extend(floats(&[d.x, d.y, d.z]));
    }
    bytes
}

fn many_rays() -> Vec<(RVec3, Vec3)> {
    let origin = |i: u16| rvec3(f64::from(i % 32) * 2.5 - 38.75, 20.0, f64::from(i / 32) * 0.5 - 7.75);
    (0..1024).map(|i| (origin(i), vec3(1.0, -30.0, 0.5))).collect()
}

/// `cast_shape_all`, `collide_shape` and `collide_point` of `shape_hashes`.
fn casts(world: &World) -> Vec<u8> {
    let shape = &shapes()[8];
    let mut bytes = Vec::new();
    let add_hits = |bytes: &mut Vec<u8>, hits: Vec<ShapeHit>| {
        for hit in hits {
            bytes.extend(indices(&[hit.id as u32, hit.sub_shape, hit.query_sub_shape]));
            bytes.extend(floats(&[hit.fraction, hit.penetration_depth]));
            bytes.extend([hit.point.x, hit.point.y, hit.point.z].into_iter().flat_map(f64::to_le_bytes));
        }
    };
    for i in 0..64_u16 {
        let place = |y| rvec3(f64::from(i) * 1.25 - 39.375, y, f64::from(i % 8) * 1.5 - 5.25);
        let direction = vec3(0.0, -12.0, 0.0);
        let hits = world.cast_shape_all(shape.clone(), place(10.0), direction, Some(ROTATED), None).unwrap();
        assert_eq!(
            world.cast_shape(shape.clone(), place(10.0), direction, Some(ROTATED), None),
            Ok(hits.first().copied())
        );
        add_hits(&mut bytes, hits);
        add_hits(&mut bytes, world.collide_shape(shape.clone(), place(1.0), Some(ROTATED), 0.25, None).unwrap());
        for PointHit { id, sub_shape } in world.collide_point(place(0.875), None).unwrap() {
            bytes.extend(indices(&[id as u32, sub_shape]));
        }
    }
    bytes
}

/// The simulation and all queries are equal with the engine alone, also with 4 threads and with shapes that were saved.
#[test]
fn same_hashes_as_the_engine() {
    let expected = shape_hashes::hashes(1);
    let hash = |bytes: &[u8]| hash_bytes(bytes, 0xcbf2_9ce4_8422_2325);
    let copy = |shape: Arc<Shape>| Arc::new(Shape::load(&shape.save().unwrap()).unwrap());
    for world in [scene(1, |shape| shape), scene(4, |shape| shape), scene(2, copy)] {
        let rays = many_rays();
        let hits = world.cast_rays(&ray_bytes(&rays), None).unwrap();
        assert_eq!(hits.len(), 1024 * 28);
        let mut without_world = Vec::new();
        let mut num_hits = 0;
        for (entry, &(origin, direction)) in hits.as_chunks::<28>().0.iter().zip(&rays) {
            without_world.extend(entry[..4].iter().chain(&entry[8..]));
            // The same as one ray
            let hit = world.cast_ray(origin, direction, None).unwrap();
            let bytes = hit.map_or(vec![0; 28], |hit| {
                num_hits += 1;
                let numbers = floats(&[hit.fraction, hit.normal.x, hit.normal.y, hit.normal.z]);
                [&hit.id.to_le_bytes()[..], &hit.sub_shape.to_le_bytes(), &numbers].concat()
            });
            assert_eq!(bytes, entry);
            assert_eq!(world.cast_ray_all(origin, direction, None).unwrap().first(), hit.as_ref());
        }
        assert!(num_hits > 900);
        let hashes =
            [("shapes", world.state_hash().unwrap()), ("rays", hash(&without_world)), ("casts", hash(&casts(&world)))];
        assert_eq!(hashes, expected);
    }
}

#[test]
fn wrong_shapes() {
    let bad = [f32::NAN, f32::INFINITY, -1.0, 1.0e-5, 1.1e5];
    for x in bad {
        is_invalid(Shape::cylinder(x, 1.0, 0.0));
        is_invalid(Shape::cylinder(1.0, x, 0.0));
        is_invalid(Shape::tapered_capsule(x, 1.0, 1.0));
        is_invalid(Shape::tapered_capsule(1.0, x, 1.0));
        is_invalid(Shape::tapered_capsule(1.0, 1.0, x));
        is_invalid(Shape::tapered_cylinder(x, 1.0, 1.0, 0.0));
        is_invalid(Shape::tapered_cylinder(1.0, x, 1.0, 0.0));
        is_invalid(Shape::tapered_cylinder(1.0, 1.0, x, 0.0));
        is_invalid(Shape::plane(vec3(0.0, 1.0, 0.0), 0.0, x));
        is_invalid(Shape::scaled(cube(1.0), vec3(1.0, 1.0, if x == -1.0 { 0.0 } else { x })));
        let samples = floats(&[0.0; 16]);
        is_invalid(Shape::height_field(4, &samples, ZERO, vec3(x, 1.0, 1.0)));
        is_invalid(Shape::height_field(4, &samples, ZERO, vec3(1.0, x, 1.0)));
    }
    for x in [f32::NAN, f32::INFINITY, -1.0, 1.1e5] {
        is_invalid(Shape::cylinder(1.0, 1.0, x));
        is_invalid(Shape::tapered_cylinder(1.0, 1.0, 2.0, x));
        is_invalid(Shape::convex_hull(&floats(&[0.0; 12]), x));
        is_invalid(Shape::triangle(ZERO, vec3(1.0, 0.0, 0.0), vec3(0.0, 1.0, 0.0), x));
    }
    for x in [f32::NAN, f32::INFINITY, -1.1e5, 1.1e5] {
        let v = vec3(0.0, x, 0.0);
        is_invalid(Shape::triangle(ZERO, vec3(1.0, 0.0, 0.0), v, 0.0));
        is_invalid(Shape::plane(vec3(0.0, 1.0, 0.0), x, 1.0));
        is_invalid(Shape::plane(v, 0.0, 1.0));
        is_invalid(Shape::moved(cube(1.0), v, None));
        is_invalid(Shape::offset_center_of_mass(cube(1.0), v));
        is_invalid(Shape::compound(vec![ChildShape { shape: cube(1.0), position: v, rotation: ONE }]));
        is_invalid(Shape::convex_hull(&floats(&[0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, x, 0.0, 0.0, 0.0, 1.0]), 0.0));
        is_invalid(Shape::mesh(&floats(&[0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, x, 0.0]), &indices(&[0, 1, 2])));
        is_invalid(Shape::height_field(4, &floats(&[&[0.0; 15][..], &[x]].concat()), ZERO, vec3(1.0, 1.0, 1.0)));
        is_invalid(Shape::height_field(4, &floats(&[0.0; 16]), v, vec3(1.0, 1.0, 1.0)));
    }
    let bad_rotation = Quat { x: 0.0, y: 0.0, z: 0.0, w: 0.9 };
    is_invalid(Shape::moved(cube(1.0), ZERO, Some(bad_rotation)));
    is_invalid(Shape::compound(vec![ChildShape { shape: cube(1.0), position: ZERO, rotation: bad_rotation }]));
    is_invalid(Shape::compound(vec![]));
    is_invalid(Shape::plane(vec3(0.0, 0.9, 0.0), 0.0, 1.0));
    is_invalid(Shape::tapered_cylinder(1.0, 0.0, 0.0, 0.0));
    is_invalid(Shape::triangle(ZERO, ZERO, ZERO, 0.0));
    // A sphere stays a sphere, also in another shape
    let sphere = Arc::new(Shape::sphere(1.0).unwrap());
    is_invalid(Shape::scaled(sphere.clone(), vec3(1.0, 2.0, 1.0)));
    is_invalid(Shape::scaled(Arc::new(Shape::moved(sphere, ZERO, None).unwrap()), vec3(1.0, 2.0, 1.0)));
}

/// Shapes in shapes: the size and the number of levels have a limit.
#[test]
fn nested_shapes() {
    let mut shape = cube(1.0e5);
    assert!(Shape::scaled(shape.clone(), vec3(1.0, 1.0, 1.0)).is_ok());
    is_invalid(Shape::scaled(shape.clone(), vec3(1.0, 1.0, 2.5)));
    is_invalid(
        Shape::offset_center_of_mass(shape, vec3(1.0e5, 0.0, 0.0))
            .and_then(|shape| Shape::offset_center_of_mass(Arc::new(shape), vec3(1.0e5, 0.0, 0.0))),
    );
    let parts = |num| {
        Shape::compound((0..num).map(|_| ChildShape { shape: cube(1.0), position: ZERO, rotation: ONE }).collect())
    };
    assert!(parts(65_536).is_ok());
    is_invalid(parts(65_537));
    for nest in [
        (|shape| Shape::moved(shape, vec3(0.0, 0.001, 0.0), None)) as fn(Arc<Shape>) -> Result<Shape, JoltError>,
        |shape| Shape::offset_center_of_mass(shape, ZERO),
        |shape| Shape::scaled(shape, vec3(1.0, 1.0, 1.0)),
        |shape| {
            let child = ChildShape { shape, position: ZERO, rotation: ONE };
            Shape::compound(vec![child.clone(), child])
        },
    ] {
        shape = cube(1.0);
        let error = (0..1000).find_map(|level| match nest(shape.clone()) {
            Ok(next) => {
                shape = Arc::new(next);
                None
            }
            Err(e) => Some((level, e)),
        });
        let (level, error) = error.expect("no limit");
        assert!((10..=101).contains(&level), "{level}");
        is_invalid::<()>(Err(error));
    }
}

#[test]
fn wrong_arrays() {
    let vertices = floats(&[0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]);
    let triangles = indices(&[0, 1, 2, 0, 2, 3]);
    assert!(Shape::mesh(&vertices, &triangles).is_ok() && Shape::convex_hull(&vertices, 0.0).is_ok());
    for length in 0..vertices.len() {
        if length % 12 != 0 || length == 0 {
            is_invalid(Shape::mesh(&vertices[..length], &triangles));
        }
        // 3 points are a hull without a volume
        if length < 36 {
            is_invalid(Shape::convex_hull(&vertices[..length], 0.0));
        }
    }
    for length in (0..triangles.len()).filter(|length| length % 12 != 0 || *length == 0) {
        is_invalid(Shape::mesh(&vertices, &triangles[..length]));
    }
    is_invalid(Shape::mesh(&vertices, &indices(&[0, 1, 4])));
    is_invalid(Shape::mesh(&vertices, &indices(&[0, 1, u32::MAX])));
    // Only triangles without an area
    is_invalid(Shape::mesh(&vertices, &indices(&[1, 1, 2])));
    // All points at one place or on a line
    is_invalid(Shape::convex_hull(&floats(&[1.0; 30]), 0.0));
    is_invalid(Shape::convex_hull(&floats(&(0..30).map(|i| (i / 3) as f32).collect::<Vec<_>>()), 0.0));

    // The number of samples decides, not the number that somebody writes
    let one = vec3(1.0, 1.0, 1.0);
    for count in [0, 1, 2, 3, 5, 65_536, 0x8000_0000, u32::MAX] {
        is_invalid(Shape::height_field(count, &floats(&[0.0; 16]), ZERO, one));
    }
    is_invalid(Shape::height_field(0, &[], ZERO, one));
    is_invalid(Shape::height_field(4, &floats(&[0.0; 16])[1..], ZERO, one));
    is_invalid(Shape::height_field(4, &floats(&[0.0; 16]), ZERO, vec3(5.0e4, 1.0, 1.0)));

    let world = empty_world(1);
    let good = ray_bytes(&[(rvec3(0.0, 5.0, 0.0), vec3(0.0, -10.0, 0.0))]);
    assert_eq!(world.cast_rays(&good, None), Ok(vec![0; 28]));
    assert_eq!(world.cast_rays(&[], None), Ok(vec![]));
    for length in 1..good.len() {
        is_invalid(world.cast_rays(&good[..length], None));
    }
    for x in [f32::NAN, f32::INFINITY, 1.1e6] {
        is_invalid(
            world.cast_rays(&[good.clone(), ray_bytes(&[(RVec3::default(), vec3(0.0, x, 0.0))])].concat(), None),
        );
    }
    is_invalid(world.cast_rays(&ray_bytes(&[(rvec3(f64::NAN, 0.0, 0.0), ZERO)]), None));
}

/// Each damaged byte and each shorter array gives an error.
#[test]
fn damaged_saved_shapes() {
    for shape in shapes().into_iter().chain([mesh(), height_field()]) {
        let data = shape.save().unwrap();
        assert_eq!(Shape::load(&data).unwrap().save(), Ok(data.clone()));
        let step = data.len() / 300 + 1;
        for i in (0..data.len()).step_by(step) {
            is_invalid(Shape::load(&data[..i]));
            let mut damaged = data.clone();
            damaged[i] ^= 0x40;
            is_invalid(Shape::load(&damaged));
        }
        is_invalid(Shape::load(&[&data[..], &[0]].concat()));
    }
}

/// A shape can be too thin, too heavy or too small for a dynamic body, also when it is in another shape or rotated.
#[test]
fn limits_of_dynamic_bodies() {
    let world = empty_world(1);
    let is_ok = |shape: &Arc<Shape>, motion_type| {
        let result = world.create_body(settings(shape, motion_type, RVec3::default()));
        assert!(matches!(result, Ok(_) | Err(JoltError::InvalidArgument { .. })), "{result:?}");
        result.is_ok()
    };
    let rod = |half_length: f32| {
        let corner = |i: u8| [(1, 0.01), (2, half_length), (4, 0.01)].map(|(bit, x)| if i & bit == 0 { x } else { -x });
        let corners: Vec<_> = (0..8).flat_map(corner).collect();
        Arc::new(Shape::convex_hull(&floats(&corners), 0.0).unwrap())
    };
    let moved = |shape: &Arc<Shape>| Arc::new(Shape::moved(shape.clone(), ZERO, Some(ROTATED)).unwrap());
    let good = [rod(0.9), moved(&rod(0.9)), hull(), Arc::new(Shape::scaled(rod(1.0), vec3(5.0, 0.1, 5.0)).unwrap())];
    assert!(good.iter().all(|shape| is_ok(shape, MotionType::Dynamic)));
    // Along an axis: a box, and a hull with 49 corners, whose inertia has rounding outside of the diagonal
    let thin_box = |length| Arc::new(Shape::new_box(vec3(length, 0.001, 0.001), 0.0).unwrap());
    assert!(is_ok(&thin_box(1.0), MotionType::Dynamic) && !is_ok(&thin_box(1.5), MotionType::Dynamic));
    for (length, is_allowed) in [(0.4, true), (0.7, true), (1.0, false)] {
        let circle = (0..12).map(|i| f32::from(i as u8) / 12.0).flat_map(|t| {
            let (x, y) = ((1.0 - t * t) / (1.0 + t * t), 2.0 * t / (1.0 + t * t));
            [[x, y], [-y, x], [-x, -y], [y, -x]].map(|p| p.map(|v| 0.003 * v))
        });
        let rod = circle.flat_map(|[y, z]| [[-length, y, z], [length, y, z]]);
        let arrow: Vec<_> = rod.chain([[length + 0.02, 0.0, 0.0]]).flatten().collect();
        let arrow = Arc::new(Shape::convex_hull(&floats(&arrow), 0.0).unwrap());
        assert_eq!(is_ok(&arrow, MotionType::Dynamic), is_allowed, "{length}");
    }
    // Turned: 70 and 85 times longer than thick
    let round = |half_height| moved(&Arc::new(Shape::cylinder(half_height, 0.01, 0.0).unwrap()));
    assert!(is_ok(&round(0.7), MotionType::Dynamic) && !is_ok(&round(0.85), MotionType::Dynamic));
    let flat = [0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 0.0, 1.0];
    let bad = [
        rod(30.0),
        moved(&rod(30.0)),
        moved(&rod(3.0)),
        Arc::new(Shape::scaled(cube(1.0), vec3(0.001, 2.0, 0.001)).unwrap()),
        Arc::new(Shape::scaled(cube(1.0e-3), vec3(1.0e-3, 1.0e-3, 1.0e-3)).unwrap()),
        cube(1000.0),
        Arc::new(Shape::convex_hull(&floats(&flat), 0.0).unwrap()),
        Arc::new(Shape::triangle(ZERO, vec3(1.0, 0.0, 0.0), vec3(0.0, 1.0, 0.0), 0.0).unwrap()),
        // Two small balls 100 km apart
        Arc::new(
            Shape::compound(
                vec![1.0e5, -1.0e5]
                    .into_iter()
                    .map(|x| ChildShape {
                        shape: Arc::new(Shape::sphere(0.01).unwrap()),
                        position: vec3(x, x, 0.0),
                        rotation: ONE,
                    })
                    .collect(),
            )
            .unwrap(),
        ),
    ];
    for (i, shape) in bad.iter().enumerate() {
        assert!(!is_ok(shape, MotionType::Dynamic), "{i}");
        assert!(is_ok(shape, MotionType::Static) && is_ok(shape, MotionType::Kinematic), "{i}");
    }

    // Shapes that cannot collide with each other, also in other shapes
    let plane = Arc::new(Shape::plane(vec3(0.0, 1.0, 0.0), 0.0, 10.0).unwrap());
    for ground in [mesh(), height_field(), plane] {
        let child = |shape: Arc<Shape>| ChildShape { shape, position: ZERO, rotation: ONE };
        let compound = Arc::new(Shape::compound(vec![child(cube(1.0)), child(ground.clone())]).unwrap());
        for shape in [ground.clone(), moved(&ground), compound] {
            assert!(!is_ok(&shape, MotionType::Dynamic));
            assert!(is_ok(&shape, MotionType::Static) && is_ok(&shape, MotionType::Kinematic));
            let sensor = BodySettings { is_sensor: true, ..settings(&shape, MotionType::Static, RVec3::default()) };
            is_invalid(world.create_body(sensor));
            is_invalid(world.cast_shape(shape.clone(), RVec3::default(), ZERO, None, None));
            is_invalid(world.cast_shape_all(shape.clone(), RVec3::default(), ZERO, None, None));
            is_invalid(world.collide_shape(shape, RVec3::default(), None, 0.0, None));
        }
    }
}

/// Moving meshes pass through each other, and nothing panics.
#[test]
fn kinematic_meshes() {
    let world = empty_world(2);
    let shapes = [mesh(), height_field(), Arc::new(Shape::plane(vec3(0.0, 1.0, 0.0), 0.0, 10.0).unwrap())];
    for shape in &shapes {
        add(&world, shape, MotionType::Static, RVec3::default());
        let id = add(&world, shape, MotionType::Kinematic, rvec3(0.0, 1.0, 0.0));
        world.set_velocity(id, vec3(0.0, -1.0, 0.0), ZERO).unwrap();
    }
    let sensor = BodySettings { is_sensor: true, ..settings(&cube(1.0), MotionType::Kinematic, RVec3::default()) };
    world.create_and_add_bodies(vec![sensor], true).unwrap();
    for _ in 0..60 {
        world.step(1.0 / 60.0, 1).unwrap();
    }
}

/// Three cubes above each other: a static one at 0 and two dynamic ones at 3 and 6.
fn tower() -> (World, [u64; 3]) {
    let world = empty_world(1);
    let add = |motion_type, y| add(&world, &cube(1.0), motion_type, rvec3(0.0, y, 0.0));
    let ids = [add(MotionType::Static, 0.0), add(MotionType::Dynamic, 3.0), add(MotionType::Dynamic, 6.0)];
    (world, ids)
}

const DOWN: Vec3 = Vec3 { x: 0.0, y: -20.0, z: 0.0 };

#[test]
fn hits_of_queries() {
    let (world, [a, b, c]) = tower();
    let top = rvec3(0.0, 17.0, 0.0);
    let ray = |id, fraction, y| RayHit {
        id,
        sub_shape: u32::MAX,
        fraction,
        point: rvec3(0.0, y, 0.0),
        normal: vec3(0.0, 1.0, 0.0),
    };
    let all = vec![ray(c, 0.5, 7.0), ray(b, 0.65, 4.0), ray(a, 0.8, 1.0)];
    let is_close = |hits: &[RayHit]| {
        assert_eq!(hits.len(), all.len());
        for (hit, expected) in hits.iter().zip(&all) {
            assert!(
                (hit.fraction - expected.fraction).abs() < 1.0e-6 && (hit.point.y - expected.point.y).abs() < 1.0e-5
            );
            assert_eq!((hit.id, hit.sub_shape, hit.normal), (expected.id, expected.sub_shape, expected.normal));
        }
    };
    is_close(&world.cast_ray_all(top, DOWN, None).unwrap());
    assert_eq!(world.cast_ray(top, DOWN, None).unwrap().unwrap().id, c);
    assert_eq!(world.cast_ray(top, vec3(0.0, -9.0, 0.0), None), Ok(None));
    // From the inside, without a direction
    let hit = world.cast_ray(RVec3::default(), ZERO, None).unwrap().unwrap();
    assert_eq!((hit.id, hit.fraction), (a, 0.0));

    let sphere = Arc::new(Shape::sphere(0.5).unwrap());
    let hits = world.cast_shape_all(sphere.clone(), top, DOWN, None, None).unwrap();
    assert_eq!(hits.iter().map(|hit| hit.id).collect::<Vec<_>>(), [c, b, a]);
    for (hit, (fraction, y)) in hits.iter().zip([(0.475, 7.0), (0.625, 4.0), (0.775, 1.0)]) {
        assert!((hit.fraction - fraction).abs() < 1.0e-4 && (hit.point.y - y).abs() < 1.0e-3, "{hit:?}");
        assert!(hit.normal.y > 0.999 && hit.query_sub_shape == u32::MAX, "{hit:?}");
    }
    assert_eq!(world.cast_shape(sphere.clone(), top, DOWN, None, None), Ok(Some(hits[0])));

    // The sphere is 0.3 in the lowest cube and 0.2 above the next one
    let place = rvec3(0.0, 1.2, 0.0);
    let hits = world.collide_shape(sphere.clone(), place, None, 0.0, None).unwrap();
    assert_eq!((hits.len(), hits[0].id, hits[0].fraction), (1, a, 0.0));
    assert!((hits[0].penetration_depth - 0.3).abs() < 1.0e-3 && hits[0].normal.y > 0.999, "{hits:?}");
    let hits = world.collide_shape(sphere.clone(), place, None, 0.4, None).unwrap();
    assert_eq!(hits.iter().map(|hit| hit.id).collect::<Vec<_>>(), [a, b]);
    assert!((hits[1].penetration_depth + 0.3).abs() < 1.0e-3 && hits[1].normal.y < -0.999, "{hits:?}");
    // At the start of a cast the deepest hit is the first, but not when the shape moves out of it
    let hit = world.cast_shape(sphere.clone(), place, vec3(0.0, 1.0, 0.0), None, None).unwrap().unwrap();
    assert_eq!(hit.id, b);
    let hit = world.cast_shape(sphere, place, vec3(0.0, -1.0, 0.0), None, None).unwrap().unwrap();
    assert!(hit.id == a && hit.fraction == 0.0 && (hit.penetration_depth - 0.3).abs() < 1.0e-3, "{hit:?}");

    assert_eq!(world.collide_point(rvec3(0.5, 3.5, 0.5), None), Ok(vec![PointHit { id: b, sub_shape: u32::MAX }]));
    assert_eq!(world.collide_point(rvec3(0.0, 1.5, 0.0), None), Ok(vec![]));
}

/// Two bodies at one place: always in the order of their IDs.
#[test]
fn equal_hits() {
    let world = empty_world(1);
    let ids: Vec<_> = (0..9).map(|_| add(&world, &cube(1.0), MotionType::Static, RVec3::default())).collect();
    let top = rvec3(0.0, 10.0, 0.0);
    let ids_of = |hits: &[RayHit]| hits.iter().map(|hit| hit.id).collect::<Vec<_>>();
    let sphere = Arc::new(Shape::sphere(0.5).unwrap());
    for first in 0..9 {
        assert_eq!(world.cast_ray(top, DOWN, None).unwrap().unwrap().id, ids[first]);
        assert_eq!(world.cast_shape(sphere.clone(), top, DOWN, None, None).unwrap().unwrap().id, ids[first]);
        assert_eq!(ids_of(&world.cast_ray_all(top, DOWN, None).unwrap()), &ids[first..]);
        let points = world.collide_point(RVec3::default(), None).unwrap();
        assert_eq!(points.iter().map(|hit| hit.id).collect::<Vec<_>>(), &ids[first..]);
        // Another tree
        world.remove_body(ids[first]).unwrap();
        world.optimize_broad_phase().unwrap();
    }
}

/// The parts of a compound have the numbers of Jolt: their index in the lowest bits, and all other bits are 1.
#[test]
fn sub_shapes() {
    let world = empty_world(1);
    let child = |x| ChildShape { shape: cube(1.0), position: vec3(x, 0.0, 0.0), rotation: ONE };
    let compound = |xs: [f32; 2]| Arc::new(Shape::compound(xs.map(child).to_vec()).unwrap());
    let parts = [u32::MAX - 1, u32::MAX];
    let id = add(&world, &compound([-2.0, 2.0]), MotionType::Static, RVec3::default());
    let sphere = Arc::new(Shape::sphere(0.5).unwrap());
    for (x, sub_shape) in [(-2.0, parts[0]), (2.0, parts[1])] {
        let (top, inside) = (rvec3(x, 10.0, 0.0), rvec3(x, 0.0, 0.0));
        let hit = world.cast_ray(top, DOWN, None).unwrap().unwrap();
        assert_eq!((hit.id, hit.sub_shape, hit.normal), (id, sub_shape, vec3(0.0, 1.0, 0.0)));
        assert_eq!(world.cast_shape(sphere.clone(), top, DOWN, None, None).unwrap().unwrap().sub_shape, sub_shape);
        assert_eq!(world.collide_shape(sphere.clone(), inside, None, 0.0, None).unwrap()[0].sub_shape, sub_shape);
        assert_eq!(world.collide_point(inside, None), Ok(vec![PointHit { id, sub_shape }]));
    }
    assert_eq!(world.cast_ray(rvec3(0.0, 10.0, 0.0), DOWN, None), Ok(None));

    // Two parts at one place: the first one is the best hit
    let world = empty_world(1);
    let id = add(&world, &compound([0.0, 0.0]), MotionType::Static, RVec3::default());
    let top = rvec3(0.0, 10.0, 0.0);
    let hits = world.cast_ray_all(top, DOWN, None).unwrap();
    assert_eq!(hits.iter().map(|hit| hit.sub_shape).collect::<Vec<_>>(), parts);
    assert_eq!(world.cast_ray(top, DOWN, None).unwrap(), Some(hits[0]));
    let hits = world.cast_shape_all(sphere.clone(), top, DOWN, None, None).unwrap();
    assert_eq!(hits.iter().map(|hit| hit.sub_shape).collect::<Vec<_>>(), parts);
    assert_eq!(world.cast_shape(sphere, top, DOWN, None, None).unwrap(), Some(hits[0]));
    let points = parts.map(|sub_shape| PointHit { id, sub_shape });
    assert_eq!(world.collide_point(RVec3::default(), None).unwrap(), points);
}

/// A floor of two triangles, as it is and mirrored. A mirror in Y turns the front down.
#[test]
fn sides_of_a_mesh() {
    let vertices = floats(&[-5.0, 0.0, -5.0, -5.0, 0.0, 5.0, 5.0, 0.0, 5.0, 5.0, 0.0, -5.0]);
    let floor = Arc::new(Shape::mesh(&vertices, &indices(&[0, 1, 2, 0, 2, 3])).unwrap());
    let sphere = Arc::new(Shape::sphere(0.5).unwrap());
    for (scale, front) in [([1.0, 1.0, 1.0], 1.0), ([-1.0, 1.0, 1.0], 1.0), ([1.0, -1.0, 1.0], -1.0), ([-1.0; 3], -1.0)]
    {
        let world = empty_world(1);
        let [x, y, z] = scale;
        let shape = Arc::new(Shape::scaled(floor.clone(), vec3(x, y, z)).unwrap());
        let id = add(&world, &shape, MotionType::Static, RVec3::default());
        for side in [1.0, -1.0] {
            let (start, direction) = (rvec3(1.0, 10.0 * f64::from(side), 2.0), vec3(0.0, -20.0 * side, 0.0));
            // A ray hits both sides, and the normal is that of the front
            let hit = world.cast_ray(start, direction, None).unwrap().unwrap();
            assert_eq!((hit.id, hit.fraction, hit.normal), (id, 0.5, vec3(0.0, front, 0.0)), "{scale:?} {side}");
            // A shape hits only the front
            let hit = world.cast_shape(sphere.clone(), start, direction, None, None).unwrap();
            assert_eq!(hit.map(|hit| hit.id), (side == front).then_some(id), "{scale:?} {side}");
            let near = rvec3(1.0, 0.25 * f64::from(side), 2.0);
            let hits = world.collide_shape(sphere.clone(), near, None, 0.0, None).unwrap();
            assert_eq!(hits.len(), usize::from(side == front), "{scale:?} {side}");
        }
    }
}

#[test]
fn hole_in_a_height_field() {
    let world = empty_world(1);
    let id = add(&world, &height_field(), MotionType::Static, RVec3::default());
    // Sample (3, 3) at X = Z = -5 is a hole, so its 6 triangles are missing. A square is cut from its lowest X and Z to its
    // highest.
    for x in 0..10_u8 {
        for z in 0..10_u8 {
            let (x, z) = (f64::from(x) * 0.5 - 7.125, f64::from(z) * 0.5 - 7.25);
            let hit = world.cast_ray(rvec3(x, 10.0, z), DOWN, None).unwrap();
            let (dx, dz) = (x + 5.0, z + 5.0);
            let is_open = dx.abs() < 1.0 && dz.abs() < 1.0 && (dx * dz > 0.0 || dx.abs() + dz.abs() < 1.0);
            assert_eq!(hit.map(|hit| hit.id), (!is_open).then_some(id), "{x} {z}");
        }
    }
}

/// A cast that does not move finds what the shape touches.
#[test]
fn cast_without_direction() {
    let (world, [a, ..]) = tower();
    let sphere = Arc::new(Shape::sphere(0.5).unwrap());
    let cast = |y| world.cast_shape(sphere.clone(), rvec3(0.0, y, 0.0), ZERO, None, None).unwrap();
    let hit = cast(1.2).unwrap();
    assert!(hit.id == a && hit.fraction == 0.0 && (hit.penetration_depth - 0.3).abs() < 1.0e-3, "{hit:?}");
    assert_eq!(cast(10.0), None);
}

#[test]
fn filters() {
    let (world, [a, b, c]) = tower();
    let (other, [other_id, ..]) = tower();
    let top = rvec3(0.0, 17.0, 0.0);
    let filter = |object_layers: &[u16], ignored_bodies: &[u64]| {
        Some(QueryFilter { object_layers: object_layers.to_vec(), ignored_bodies: ignored_bodies.to_vec() })
    };
    let sphere = Arc::new(Shape::sphere(0.5).unwrap());
    let large = Arc::new(Shape::sphere(20.0).unwrap());
    for (layers, ignored, expected) in [
        (&[][..], &[][..], &[c, b, a][..]),
        (&[1, 0], &[], &[c, b, a]),
        (&[0], &[], &[a]),
        (&[1], &[c], &[b]),
        (&[], &[b, c], &[a]),
        (&[], &[a, b, c, c], &[]),
    ] {
        let filter = || filter(layers, ignored);
        let first = expected.first().copied();
        let rays = world.cast_ray_all(top, DOWN, filter()).unwrap();
        assert_eq!(rays.iter().map(|hit| hit.id).collect::<Vec<_>>(), expected);
        assert_eq!(world.cast_ray(top, DOWN, filter()).unwrap().map(|hit| hit.id), first);
        let bytes = world.cast_rays(&ray_bytes(&[(top, DOWN)]), filter()).unwrap();
        assert_eq!(bytes[..8], first.unwrap_or(0).to_le_bytes());
        let casts = world.cast_shape_all(sphere.clone(), top, DOWN, None, filter()).unwrap();
        assert_eq!(casts.iter().map(|hit| hit.id).collect::<Vec<_>>(), expected);
        assert_eq!(world.cast_shape(sphere.clone(), top, DOWN, None, filter()).unwrap().map(|hit| hit.id), first);
        assert_eq!(world.collide_shape(large.clone(), top, None, 0.0, filter()).unwrap().len(), expected.len());
        let points = world.collide_point(rvec3(0.0, 6.0, 0.0), filter()).unwrap();
        assert_eq!(!points.is_empty(), expected.contains(&c));
    }

    is_invalid(world.cast_ray(top, DOWN, filter(&[2], &[])));
    let no_body = Err(JoltError::NoSuchBody);
    assert_eq!(world.cast_ray(top, DOWN, filter(&[], &[other_id])), no_body);
    assert_eq!(world.cast_ray(top, DOWN, filter(&[], &[0])), no_body);
    // A body that is gone is no error: the one that shoots can be destroyed
    world.remove_body(c).unwrap();
    assert_eq!(world.cast_ray(top, DOWN, filter(&[], &[c])).unwrap().unwrap().id, b);
    world.destroy_body(c).unwrap();
    assert_eq!(world.cast_ray(top, DOWN, filter(&[], &[c])).unwrap().unwrap().id, b);
    drop(other);
}

#[test]
fn wrong_numbers_in_queries() {
    let (world, _) = tower();
    let sphere = Arc::new(Shape::sphere(0.5).unwrap());
    for x in [f64::NAN, f64::INFINITY, -1.1e12] {
        let bad = rvec3(0.0, x, 0.0);
        is_invalid(world.cast_ray(bad, DOWN, None));
        is_invalid(world.cast_ray_all(bad, DOWN, None));
        is_invalid(world.cast_shape(sphere.clone(), bad, DOWN, None, None));
        is_invalid(world.cast_shape_all(sphere.clone(), bad, DOWN, None, None));
        is_invalid(world.collide_shape(sphere.clone(), bad, None, 0.0, None));
        is_invalid(world.collide_point(bad, None));
    }
    let zero = RVec3::default();
    for x in [f32::NAN, f32::INFINITY, -1.1e6] {
        let bad = vec3(0.0, x, 0.0);
        is_invalid(world.cast_ray(zero, bad, None));
        is_invalid(world.cast_ray_all(zero, bad, None));
        is_invalid(world.cast_shape(sphere.clone(), zero, bad, None, None));
        is_invalid(world.collide_shape(sphere.clone(), zero, None, x, None));
        let rotation = Some(Quat { x, y: 0.0, z: 0.0, w: 1.0 });
        is_invalid(world.cast_shape(sphere.clone(), zero, DOWN, rotation, None));
        is_invalid(world.collide_shape(sphere.clone(), zero, rotation, 0.0, None));
    }
    is_invalid(world.collide_shape(sphere.clone(), zero, None, -1.0, None));
    // The largest numbers work
    let far = rvec3(1.0e12, -1.0e12, 1.0e12);
    let long = vec3(1.0e6, -1.0e6, 1.0e6);
    assert_eq!(world.cast_ray(far, long, None), Ok(None));
    assert_eq!(world.cast_shape(sphere.clone(), far, long, None, None), Ok(None));
    assert_eq!(world.collide_shape(sphere, far, None, 1.0e5, None), Ok(vec![]));
    assert_eq!(world.collide_point(far, None), Ok(vec![]));
}

struct Queries(Weak<World>, Arc<Shape>, Mutex<Vec<bool>>);

impl ContactListener for Queries {
    fn validate(&self, contact: Contact) -> Result<bool, JoltError> {
        let world = self.0.upgrade().unwrap();
        let (zero, shape) = (RVec3::default(), || self.1.clone());
        let filter = Some(QueryFilter { object_layers: vec![], ignored_bodies: vec![contact.body1] });
        let is_busy = [
            world.cast_ray(zero, DOWN, None).err(),
            world.cast_ray(zero, DOWN, filter.clone()).err(),
            world.cast_ray_all(zero, DOWN, filter.clone()).err(),
            world.cast_rays(&ray_bytes(&[(zero, DOWN)]), filter.clone()).err(),
            world.cast_rays(&[], None).err(),
            world.cast_shape(shape(), zero, DOWN, None, filter.clone()).err(),
            world.cast_shape_all(shape(), zero, DOWN, None, None).err(),
            world.collide_shape(shape(), zero, None, 0.0, filter).err(),
            world.collide_point(zero, None).err(),
        ]
        .map(|error| error == Some(JoltError::Busy));
        self.2.lock().unwrap().extend(is_busy);
        // A shape does not need the world
        Shape::load(&self.1.save()?).map(|_| true)
    }

    fn adjust(&self, _: Contact, settings: ContactSettings) -> Result<ContactSettings, JoltError> {
        Ok(settings)
    }
}

/// `Busy` in a contact listener, and other threads wait for the step.
#[test]
fn queries_during_a_step() {
    let world = Arc::new(empty_world(4));
    add(&world, &mesh(), MotionType::Static, RVec3::default());
    let shapes = shapes();
    for (i, shape) in (0_u8..).zip(&shapes) {
        add(&world, shape, MotionType::Dynamic, rvec3(f64::from(i) - 6.0, 1.5, 0.0));
    }
    let listener = Arc::new(Queries(Arc::downgrade(&world), shapes[8].clone(), Mutex::default()));
    world.set_contact_listener(Some(listener.clone()), vec![1]).unwrap();
    std::thread::scope(|scope| {
        for _ in 0..3 {
            scope.spawn(|| {
                for _ in 0..100 {
                    assert!(world.cast_ray(rvec3(0.0, 9.0, 0.0), DOWN, None).unwrap().is_some());
                    world.collide_shape(shapes[8].clone(), rvec3(0.0, 0.5, 0.0), None, 0.0, None).unwrap();
                }
            });
        }
        for _ in 0..60 {
            world.step(1.0 / 60.0, 1).unwrap();
        }
    });
    world.set_contact_listener(None, vec![]).unwrap();
    let results = listener.2.lock().unwrap();
    assert!(!results.is_empty() && results.iter().all(|&is_busy| is_busy), "{results:?}");
}
