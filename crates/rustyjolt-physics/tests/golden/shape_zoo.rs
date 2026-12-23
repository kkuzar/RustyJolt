// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! See `oracle/src/PhysShapeZoo.cpp`.

use rustyjolt_core::{HASH_SEED, hash_bytes};
use rustyjolt_geometry::{IndexedTriangle, Plane};
use rustyjolt_math::*;
use rustyjolt_physics::*;
use rustyjolt_testkit::{Golden, Random};

struct Draw(Random);

impl Draw {
    fn int(&mut self, count: u32) -> u32 {
        self.0.bits() % count
    }

    /// True in 1 of `count` calls.
    fn one_in(&mut self, count: u32) -> bool {
        self.int(count) == 0
    }

    fn f(&mut self, min: f32, max: f32) -> f32 {
        self.0.range(min, max)
    }

    fn v(&mut self, min: f32, max: f32) -> Vec3 {
        let [x, y, z] = std::array::from_fn(|_| self.f(min, max));
        Vec3::new(x, y, z)
    }

    fn rot(&mut self) -> Quat {
        if self.one_in(8) {
            return Quat::identity();
        }
        if self.one_in(4) {
            let axis = self.int(3);
            let v = if self.one_in(2) { -std::f32::consts::FRAC_1_SQRT_2 } else { std::f32::consts::FRAC_1_SQRT_2 };
            let [x, y, z] = std::array::from_fn(|i| if i as u32 == axis { v } else { 0.0 });
            return Quat::new(x, y, z, std::f32::consts::FRAC_1_SQRT_2);
        }
        loop {
            let [x, y, z, w] = std::array::from_fn(|_| self.f(-1.0, 1.0));
            let q = Quat::new(x, y, z, w);
            if q.length_sq() > 0.01 {
                return q.normalized();
            }
        }
    }

    fn transform(&mut self, range: f32) -> Mat44 {
        let rotation = self.rot();
        Mat44::rotation_translation(rotation, self.v(-range, range))
    }
}

fn hull(r: &mut Draw) -> Shape {
    let points = (0..8).map(|n| {
        let mut point = Vec3::zero();
        point.set_component(n % 6 / 2, [-1.0, 1.0][n % 2]);
        point + r.v(-0.4, 0.4)
    });
    ConvexHullShapeSettings::new(points.collect(), DEFAULT_CONVEX_RADIUS, None).create().unwrap()
}

/// 8 triangles
fn mesh(r: &mut Draw) -> Shape {
    let vertex = |v: u8| Float3::new(1.5 * (f32::from(v % 3) - 1.0), r.f(-0.5, 0.5), 1.5 * (f32::from(v / 3) - 1.0));
    let vertices = (0..9).map(vertex).collect();
    let triangle = |a, b, c| IndexedTriangle::new(a, b, c, 0, 0);
    let square = |v| [triangle(v, v + 3, v + 4), triangle(v, v + 4, v + 1)];
    let triangles = [0, 1, 3, 4].into_iter().flat_map(square).collect();
    MeshShapeSettings::from_indexed(vertices, triangles, Vec::new()).create().unwrap()
}

fn compound(r: &mut Draw, child: Shape) -> Shape {
    let mut settings = StaticCompoundShapeSettings::default();
    let position1 = r.v(-1.0, 1.0);
    let rotation1 = r.rot();
    settings.base.add_shape(position1, rotation1, child, 0);
    let position2 = r.v(-1.5, 1.5);
    let sphere = SphereShape::new(r.f(0.2, 0.6), None).unwrap();
    settings.base.add_shape(position2, Quat::identity(), Shape::from(sphere), 0);
    settings.create().unwrap()
}

/// 8 x 8 heights with holes, from -2 to 2 in X and Z
fn height_field(r: &mut Draw) -> Shape {
    let mut sample = || if r.one_in(16) { HeightFieldShape::NO_COLLISION_VALUE } else { r.f(-0.5, 0.5) };
    let samples = (0..64).map(|_| sample()).collect();
    let (offset, scale) = (Vec3::new(-2.0, 0.0, -2.0), Vec3::new(4.0 / 7.0, 1.0, 4.0 / 7.0));
    HeightFieldShapeSettings::new(samples, offset, scale, 8, Vec::new(), Vec::new()).create().unwrap()
}

fn mutable_compound(r: &mut Draw) -> Shape {
    let mut settings = MutableCompoundShapeSettings::default();
    let position1 = r.v(-1.0, 1.0);
    let rotation1 = r.rot();
    let cube = BoxShape::new(r.v(0.2, 1.0), DEFAULT_CONVEX_RADIUS, None).unwrap();
    settings.base.add_shape(position1, rotation1, Shape::from(cube), 0);
    let position2 = r.v(-1.5, 1.5);
    let sphere = SphereShape::new(r.f(0.2, 0.6), None).unwrap();
    settings.base.add_shape(position2, Quat::identity(), Shape::from(sphere), 0);
    settings.create().unwrap()
}

/// A kind of shape. Two shapes that are not convex (`is_static`) have no functions against each other.
struct Kind {
    name: &'static str,
    is_static: bool,
    make: fn(&mut Draw) -> Shape,
}

const fn kind(name: &'static str, make: fn(&mut Draw) -> Shape) -> Kind {
    Kind { name, is_static: false, make }
}

const fn static_kind(name: &'static str, make: fn(&mut Draw) -> Shape) -> Kind {
    Kind { name, is_static: true, make }
}

// One line for each kind, in the order of `cKinds` in C++
const KINDS: &[Kind] = &[
    kind("sphere", |r| SphereShape::new(r.f(0.2, 1.5), None).unwrap().into()),
    kind("box", |r| BoxShape::new(r.v(0.2, 1.5), DEFAULT_CONVEX_RADIUS, None).unwrap().into()),
    kind("triangle", |r| {
        let [a, b, c] = std::array::from_fn(|_| r.v(-2.0, 2.0));
        let radius = if r.one_in(2) { 0.0 } else { 0.05 };
        TriangleShape::new(a, b, c, radius, None).unwrap().into()
    }),
    kind("capsule", |r| {
        let half_height = r.f(0.2, 1.5);
        CapsuleShape::new(half_height, r.f(0.2, 1.0), None).unwrap().into()
    }),
    kind("tapered_capsule", |r| {
        let (half_height, top, bottom) = (r.f(0.5, 1.5), r.f(0.2, 0.8), r.f(0.2, 0.8));
        TaperedCapsuleShapeSettings::new(half_height, top, bottom, None).create().unwrap()
    }),
    kind("cylinder", |r| {
        let half_height = r.f(0.2, 1.5);
        CylinderShape::new(half_height, r.f(0.2, 1.0), DEFAULT_CONVEX_RADIUS, None).unwrap().into()
    }),
    kind("tapered_cylinder", |r| {
        let (half_height, top, bottom) = (r.f(0.2, 1.5), r.f(0.2, 1.0), r.f(0.2, 1.0));
        TaperedCylinderShapeSettings::new(half_height, top, bottom, DEFAULT_CONVEX_RADIUS, None).create().unwrap()
    }),
    kind("hull", hull),
    static_kind("mesh", mesh),
    static_kind("plane", |r| {
        let (normal, constant, half_extent) = (r.v(-1.0, 1.0), r.f(-1.0, 1.0), r.f(1.0, 5.0));
        let plane = Plane::new(normal.normalized_or(Vec3::axis_y()), constant);
        PlaneShape::new(plane, None, half_extent).unwrap().into()
    }),
    kind("empty", |r| EmptyShape::new(r.v(-2.0, 2.0)).unwrap().into()),
    kind("compound", |r| {
        let half_extent = r.v(0.2, 1.0);
        let child = BoxShape::new(half_extent, DEFAULT_CONVEX_RADIUS, None).unwrap();
        compound(r, child.into())
    }),
    kind("mutable_compound", mutable_compound),
    static_kind("height_field", height_field),
];

/// A scale that the shape can have.
fn scale(r: &mut Draw, shape: &Shape) -> Vec3 {
    let [x, y, z] = std::array::from_fn(|_| if r.one_in(3) { -1.0 } else { 1.0 });
    let mut scale = r.f(0.5, 2.0) * Vec3::new(x, y, z);
    if r.one_in(2) {
        scale *= r.v(0.5, 2.0);
    }
    scale = shape.make_scale_valid(scale);
    if r.one_in(4) || !shape.is_valid_scale(scale) {
        scale = Vec3::one();
    }
    scale
}

/// The shape of a kind, one in two in a decorator or a compound.
fn shape(r: &mut Draw, kind: &Kind) -> Shape {
    let shape = (kind.make)(r);
    match r.int(8) {
        0 => {
            let scale = scale(r, &shape);
            ScaledShape::new(shape, scale).unwrap().into()
        }
        1 => {
            let position = r.v(-1.0, 1.0);
            RotatedTranslatedShape::new(position, r.rot(), shape).unwrap().into()
        }
        2 => OffsetCenterOfMassShape::new(shape, r.v(-1.0, 1.0)).unwrap().into(),
        3 => compound(r, shape),
        _ => shape,
    }
}

/// The words of one hash.
#[derive(Default)]
struct Words(Vec<u32>);

impl Words {
    fn u32(&mut self, v: u32) {
        self.0.push(v);
    }

    fn f32(&mut self, v: f32) {
        self.0.push(if v.is_nan() { 0x7fc0_0000 } else { v.to_bits() });
    }

    fn vec3(&mut self, v: Vec3) {
        [v.get_x(), v.get_y(), v.get_z()].into_iter().for_each(|v| self.f32(v));
    }

    fn face(&mut self, face: &Face) {
        self.u32(face.len() as u32);
        face.iter().for_each(|&v| self.vec3(v));
    }

    fn collide_hit(&mut self, h: &CollideShapeResult) {
        [h.contact_point_on1, h.contact_point_on2, h.penetration_axis].into_iter().for_each(|v| self.vec3(v));
        self.f32(h.penetration_depth);
        self.u32(h.sub_shape_id1.get_value());
        self.u32(h.sub_shape_id2.get_value());
        self.face(&h.shape1_face);
        self.face(&h.shape2_face);
    }

    fn hash(&self) -> u64 {
        let bytes: Vec<u8> = self.0.iter().flat_map(|w| w.to_le_bytes()).collect();
        hash_bytes(&bytes, HASH_SEED)
    }
}

/// Rejects about 1 in 8 of the shapes and pairs, by their types, paths and a salt; without a salt none.
struct Filter(u32);

impl Filter {
    fn accept(&self, value: u32) -> bool {
        self.0 == 0 || (self.0 ^ value).wrapping_mul(0x9e37_79b1) >> 29 != 0
    }
}

/// The type and the path of a shape as one number.
fn key(shape: &Shape, id: SubShapeID) -> u32 {
    id.get_value().wrapping_add(shape.get_sub_type() as u32)
}

impl ShapeFilter for Filter {
    fn should_collide(&self, shape2: &Shape, id2: SubShapeID, _: BodyID) -> bool {
        self.accept(key(shape2, id2))
    }

    fn should_collide_pair(&self, s1: &Shape, id1: SubShapeID, s2: &Shape, id2: SubShapeID, _: BodyID) -> bool {
        self.accept(key(s1, id1).wrapping_add(key(s2, id2).wrapping_mul(3)))
    }
}

/// Runs a query with a collector of all hits, of the closest or of any hit, and writes the hits.
fn query<R: CollisionResult + Clone, T: CollisionCollectorTraits>(
    r: &mut Draw,
    words: &mut Words,
    run: impl FnOnce(&mut dyn CollisionCollector<R, T>),
    write: fn(&mut Words, &R),
) {
    let hits = match r.int(4) {
        0 => {
            let mut closest = ClosestHitCollisionCollector::<R, T>::default();
            run(&mut closest);
            closest.hit.into_iter().collect()
        }
        1 => {
            let mut any = AnyHitCollisionCollector::<R, T>::default();
            run(&mut any);
            any.hit.into_iter().collect()
        }
        _ => {
            let mut all = AllHitCollisionCollector::<R, T>::default();
            run(&mut all);
            all.hits
        }
    };
    words.u32(hits.len() as u32);
    hits.iter().for_each(|hit| write(words, hit));
}

fn settings(r: &mut Draw, settings: &mut CollideSettingsBase) {
    settings.active_edge_mode =
        if r.one_in(2) { EActiveEdgeMode::CollideOnlyWithActive } else { EActiveEdgeMode::CollideWithAll };
    settings.collect_faces_mode =
        if r.one_in(2) { ECollectFacesMode::CollectFaces } else { ECollectFacesMode::NoFaces };
    if r.one_in(2) {
        settings.active_edge_movement_direction = r.v(-1.0, 1.0);
    }
    if r.one_in(4) {
        settings.collision_tolerance = 1.0e-3;
        settings.penetration_tolerance = 1.0e-2;
    }
}

fn back_faces(r: &mut Draw) -> EBackFaceMode {
    if r.one_in(2) { EBackFaceMode::IgnoreBackFaces } else { EBackFaceMode::CollideWithBackFaces }
}

fn id(r: &mut Draw) -> SubShapeIDCreator {
    SubShapeIDCreator::default().push_id(r.int(16), 4)
}

/// The hashes of: collide, cast, and rays and points against the second shape.
fn pair(kind1: &Kind, kind2: &Kind, seed: u32) -> [u64; 3] {
    let r = &mut Draw(Random::new(seed));
    let shape1 = shape(r, kind1);
    let shape2 = shape(r, kind2);
    let scale1 = scale(r, &shape1);
    let scale2 = scale(r, &shape2);
    let transform1 = r.transform(1.0);
    let transform2 = r.transform(1.0);
    let supported = !kind1.is_static || !kind2.is_static;
    let filter = Filter(if r.one_in(3) { r.0.bits() | 1 } else { 0 });
    let filter = ShapeFilterArg::new(&filter);

    let mut collide = Words::default();
    {
        let mut s = CollideShapeSettings::default();
        settings(r, &mut s.base);
        s.max_separation_distance = if r.one_in(2) { r.f(0.0, 0.5) } else { 0.0 };
        s.back_face_mode = back_faces(r);
        let id1 = id(r);
        let id2 = id(r);
        if supported {
            query(
                r,
                &mut collide,
                |collector| {
                    CollisionDispatch::collide_shape_vs_shape(
                        &shape1,
                        &shape2,
                        scale1,
                        scale2,
                        &transform1,
                        &transform2,
                        id1,
                        id2,
                        &s,
                        collector,
                        filter,
                    );
                },
                Words::collide_hit,
            );
        }
    }

    let mut cast = Words::default();
    {
        let mut s = ShapeCastSettings::default();
        settings(r, &mut s.base);
        s.back_face_mode_triangles = back_faces(r);
        s.back_face_mode_convex = back_faces(r);
        s.use_shrunken_shape_and_convex_radius = r.one_in(2);
        s.return_deepest_point = r.one_in(2);
        s.extra_convex_radius = if r.one_in(4) { r.f(0.0, 0.3) } else { 0.0 };
        let rotation = r.rot();
        let start = r.v(-4.0, 4.0);
        let direction = r.v(-1.5, 1.5) - 1.5 * start;
        let id1 = id(r);
        let id2 = id(r);
        if supported {
            let transform = Mat44::rotation_translation(rotation, start);
            let shape_cast = ShapeCast::new(&shape1, scale1, transform, direction);
            query(
                r,
                &mut cast,
                |collector| {
                    CollisionDispatch::cast_shape_vs_shape_local_space(
                        &shape_cast,
                        &s,
                        &shape2,
                        scale2,
                        filter,
                        &transform2,
                        id1,
                        id2,
                        collector,
                    );
                },
                |words, h: &ShapeCastResult| {
                    words.collide_hit(&h.base);
                    words.f32(h.fraction);
                    words.u32(h.is_back_face_hit.into());
                },
            );
        }
    }

    let mut rays = Words::default();
    for _ in 0..4 {
        let origin = r.v(-4.0, 4.0);
        let ray = RayCast { origin, direction: r.v(-3.0, 3.0) - 1.5 * origin };
        let id = id(r);
        let mut hit = RayCastResult { fraction: r.f(0.5, 1.5), ..Default::default() };
        rays.u32(shape2.cast_ray(&ray, id, &mut hit).into());
        rays.f32(hit.fraction);
        rays.u32(hit.sub_shape_id2.get_value());

        // The order of the fields is the order of the draws
        let s = RayCastSettings {
            back_face_mode_triangles: back_faces(r),
            back_face_mode_convex: back_faces(r),
            treat_convex_as_solid: r.one_in(2),
        };
        let mut all = AllHitCollisionCollector::default();
        shape2.cast_ray_all(&ray, &s, id, &mut all, filter);
        rays.u32(all.hits.len() as u32);
        for h in &all.hits {
            rays.f32(h.fraction);
            rays.u32(h.sub_shape_id2.get_value());
        }

        let mut points = AllHitCollisionCollector::default();
        let point = r.v(-1.5, 1.5);
        shape2.collide_point(point, id, &mut points, filter);
        rays.u32(points.hits.len() as u32);
        points.hits.iter().for_each(|h| rays.u32(h.sub_shape_id2.get_value()));
    }

    [collide.hash(), cast.hash(), rays.hash()]
}

#[test]
fn shape_zoo() {
    let golden = Golden::load("phys.shape_zoo");
    for kind1 in KINDS {
        for kind2 in KINDS {
            golden.check(&format!("{}_{}", kind1.name, kind2.name), |i, o| {
                pair(kind1, kind2, i.u32()).into_iter().for_each(|hash| o.u64(hash));
            });
        }
    }
}
