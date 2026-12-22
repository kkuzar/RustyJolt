// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Queries in a small world, with all calls of collectors and filters. See `oracle/src/PhysNarrowPhase.cpp`.
#![cfg_attr(not(feature = "double-precision"), expect(clippy::useless_conversion))] // `RVec3` to `Vec3`

use super::transformed_shape::{put_r, put4};
use super::{put, put_result};
use rustyjolt_geometry::AABox;
use rustyjolt_math::*;
use rustyjolt_physics::*;
use rustyjolt_testkit::{Golden, In, Out, Random};
use std::cell::RefCell;
use std::sync::Arc;

struct Layers;

impl BroadPhaseLayerInterface for Layers {
    fn get_num_broad_phase_layers(&self) -> u32 {
        2
    }

    fn get_broad_phase_layer(&self, layer: ObjectLayer) -> BroadPhaseLayer {
        BroadPhaseLayer(layer.0 as u8 & 1)
    }
}

fn range(random: &mut Random, min: f32, max: f32) -> f32 {
    min + (max - min) * ((random.bits() >> 8) as f32 / 16_777_216.0)
}

fn range3(random: &mut Random, min: f32, max: f32) -> Vec3 {
    let [x, y, z] = [(); 3].map(|()| range(random, min, max));
    Vec3::new(x, y, z)
}

fn random_rotation(random: &mut Random) -> Quat {
    let v = range3(random, -1.0, 1.0);
    Quat::new(v[0], v[1], v[2], 1.0).normalized()
}

/// The list of shapes. Add new ones at the end, also in `PhysNarrowPhase.cpp`.
fn random_shape(random: &mut Random) -> Shape {
    match random.bits() % 2 {
        0 => SphereShape::new(range(random, 0.4, 1.2), None).unwrap().into(),
        _ => BoxShape::new(range3(random, 0.3, 1.5), DEFAULT_CONVEX_RADIUS, None).unwrap().into(),
    }
}

/// All filters in one, with a log of the calls. A number selects what does not collide.
struct Filter<'a> {
    log: &'a RefCell<&'a mut Out>,
    excluded: u32,
}

impl BroadPhaseLayerFilter for Filter<'_> {
    fn should_collide(&self, layer: BroadPhaseLayer) -> bool {
        u32::from(layer.0) != self.excluded % 8
    }
}

impl ObjectLayerFilter for Filter<'_> {
    fn should_collide(&self, layer: ObjectLayer) -> bool {
        u32::from(layer.0) != (self.excluded >> 3) % 8
    }
}

impl BodyFilter for Filter<'_> {
    fn should_collide(&self, id: BodyID) -> bool {
        self.log.borrow_mut().u32s(&[1, id.get_index()]);
        id.get_index() % 8 != (self.excluded >> 6) % 16
    }

    fn should_collide_locked(&self, body: BodyRef) -> bool {
        self.log.borrow_mut().u32s(&[2, body.get_id().get_index()]);
        body.get_id().get_index() % 8 != (self.excluded >> 10) % 16
    }
}

impl ShapeFilter for Filter<'_> {
    fn should_collide(&self, shape2: &Shape, id2: SubShapeID, body_id2: BodyID) -> bool {
        let index = body_id2.get_index();
        self.log.borrow_mut().u32s(&[3, shape2.get_sub_type() as u32, id2.get_value(), index]);
        index % 8 != (self.excluded >> 14) % 16
    }

    fn should_collide_pair(
        &self,
        shape1: &Shape,
        id1: SubShapeID,
        shape2: &Shape,
        id2: SubShapeID,
        body_id2: BodyID,
    ) -> bool {
        self.log.borrow_mut().u32s(&[4, shape1.get_sub_type() as u32, id1.get_value()]);
        ShapeFilter::should_collide(self, shape2, id2, body_id2)
    }
}

/// A hit that can be written. Returns its early out fraction.
trait Hit {
    fn put(&self, o: &mut Out) -> f32;
}

impl Hit for RayCastResult {
    fn put(&self, o: &mut Out) -> f32 {
        o.u32(self.body_id.get_index());
        o.f32(self.fraction);
        o.u32(self.sub_shape_id2.get_value());
        self.get_early_out_fraction()
    }
}

impl Hit for CollidePointResult {
    fn put(&self, o: &mut Out) -> f32 {
        o.u32s(&[self.body_id.get_index(), self.sub_shape_id2.get_value()]);
        0.0
    }
}

impl Hit for TransformedShape {
    fn put(&self, o: &mut Out) -> f32 {
        put_r(o, self.shape_position_com);
        put4(o, self.shape_rotation.get_xyzw());
        put(o, self.get_shape_scale());
        let shape = self.shape.as_ref().unwrap();
        let id = self.sub_shape_id_creator.get_id().get_value();
        o.u32s(&[self.body_id.get_index(), id, shape.get_sub_type() as u32]);
        0.0
    }
}

impl Hit for CollideShapeResult {
    fn put(&self, o: &mut Out) -> f32 {
        put_result(o, self);
        self.get_early_out_fraction()
    }
}

impl Hit for ShapeCastResult {
    fn put(&self, o: &mut Out) -> f32 {
        o.f32(self.fraction);
        o.bool(self.is_back_face_hit);
        put_result(o, &self.base);
        self.get_early_out_fraction()
    }
}

/// Writes all calls. The mode is: 0 all hits, 1 the closest hit, 2 any hit, 3 the closest hit of each body.
struct Log<'a> {
    log: &'a RefCell<&'a mut Out>,
    mode: u32,
    early_out_fraction: f32,
    previous_fraction: f32,
    context: Option<TransformedShape>,
}

impl<R: Hit, T: CollisionCollectorTraits> CollisionCollector<R, T> for Log<'_> {
    fn get_early_out_fraction(&self) -> f32 {
        self.early_out_fraction
    }

    fn reset_early_out_fraction(&mut self, fraction: f32) {
        self.early_out_fraction = fraction;
    }

    fn set_context(&mut self, context: Option<&TransformedShape>) {
        self.context = context.cloned();
    }

    fn get_context(&self) -> Option<&TransformedShape> {
        self.context.as_ref()
    }

    fn on_body(&mut self, body: BodyRef) {
        self.log.borrow_mut().u32s(&[5, body.get_id().get_index()]);
        self.previous_fraction = self.early_out_fraction;
    }

    fn on_body_end(&mut self) {
        self.log.borrow_mut().u32(6);
        if self.mode == 3 {
            self.early_out_fraction = self.previous_fraction;
        }
    }

    fn add_hit(&mut self, hit: &R) {
        let mut o = self.log.borrow_mut();
        o.u32s(&[7, TransformedShape::get_body_id(self.context.as_ref()).get_index()]);
        let fraction = hit.put(&mut o);
        match self.mode {
            0 => {}
            2 => self.early_out_fraction = T::SHOULD_EARLY_OUT_FRACTION,
            _ => self.early_out_fraction = std_min(self.early_out_fraction, fraction),
        }
    }
}

/// 24 bodies that overlap, and the arguments of the queries.
struct World<'a> {
    log: &'a RefCell<&'a mut Out>,
    filter: Filter<'a>,
    system: PhysicsSystem,
    base_offset: RVec3,
    position: RVec3,
    mode: u32,
    flags: u32,
    reset: bool,
    collect_faces_mode: ECollectFacesMode,
    back_face_mode: EBackFaceMode,
    shape: Shape,
    scale: Vec3,
    direction: Vec3,
    transform: RMat44,
}

impl<'a> World<'a> {
    fn new(i: &mut In, log: &'a RefCell<&'a mut Out>) -> Self {
        let mut random = Random::new(i.u32());
        let filter = Filter { log, excluded: random.bits() };
        let settings = PhysicsSystemSettings {
            max_bodies: 32,
            num_body_mutexes: 0,
            max_body_pairs: 64,
            max_contact_constraints: 64,
            broad_phase_layer_interface: Arc::new(Layers),
            object_vs_broad_phase_layer_filter: Arc::new(()),
            object_layer_pair_filter: Arc::new(()),
        };
        let system = PhysicsSystem::new(settings).unwrap();
        let bodies = system.get_body_interface();
        let r = random.bits();
        let base = if r.is_multiple_of(4) { RVec3::new(1000.0, 0.0, -1000.0) } else { RVec3::zero() };
        for _ in 0..24 {
            let s = random.bits();
            let shape = random_shape(&mut random);
            let position = base + range3(&mut random, -4.0, 4.0);
            let rotation = random_rotation(&mut random);
            let motion_type = [EMotionType::Static, EMotionType::Kinematic, EMotionType::Dynamic][s as usize % 3];
            let layer = ObjectLayer(((s >> 2) % 6) as u16);
            let settings = BodyCreationSettings::new(shape, position, rotation, motion_type, layer);
            let id = bodies.create_body(&settings).unwrap();
            if !(s >> 5).is_multiple_of(8) {
                bodies.add_body(id, EActivation::DontActivate).unwrap();
            }
        }
        if !(r >> 2).is_multiple_of(2) {
            system.optimize_broad_phase().unwrap();
        }
        let shape = random_shape(&mut random);
        let scale = shape.make_scale_valid(range3(&mut random, 0.5, 2.0));
        let position = base + range3(&mut random, -4.0, 4.0);
        let transform = RMat44::rotation_translation(random_rotation(&mut random), position);
        let bit = |shift: u32| (r >> shift) & 1 != 0;
        Self {
            log,
            filter,
            system,
            base_offset: if bit(5) { base } else { RVec3::zero() },
            position,
            mode: (r >> 3) % 4,
            flags: r >> 10,
            reset: (r >> 6).is_multiple_of(4),
            collect_faces_mode: if bit(8) { ECollectFacesMode::CollectFaces } else { ECollectFacesMode::NoFaces },
            back_face_mode: if bit(9) { EBackFaceMode::CollideWithBackFaces } else { EBackFaceMode::IgnoreBackFaces },
            shape,
            scale,
            direction: range3(&mut random, -12.0, 12.0),
            transform,
        }
    }

    fn collector<T: CollisionCollectorTraits>(&self, _: T, fraction: f32) -> Log<'a> {
        Log {
            log: self.log,
            mode: self.mode,
            early_out_fraction: if self.reset { fraction } else { T::INITIAL_EARLY_OUT_FRACTION },
            previous_fraction: 0.0,
            context: None,
        }
    }

    fn ray(&self) -> RRayCast {
        RRayCast { origin: self.position, direction: self.direction }
    }
}

#[test]
fn narrow_phase() {
    let g = Golden::load("phys.narrow_phase");
    let check = |function: &str, query: &dyn Fn(&World, NarrowPhaseQuery, &Filter, ShapeFilterArg)| {
        g.check(function, |i, o| {
            let log = RefCell::new(o);
            let w = World::new(i, &log);
            query(&w, w.system.get_narrow_phase_query(), &w.filter, ShapeFilterArg::new(&w.filter));
        });
    };
    check("cast_ray", &|w, query, f, _| {
        let max_fraction = if w.reset { 0.3 } else { 1.0 + f32::EPSILON };
        let hit = query.cast_ray(&w.ray(), max_fraction, f, f, f);
        let mut o = w.log.borrow_mut();
        o.bool(hit.is_some());
        hit.iter().for_each(|hit| {
            hit.put(&mut o);
        });
    });
    check("cast_ray_all", &|w, query, f, shape_filter| {
        let mut settings = RayCastSettings { treat_convex_as_solid: w.flags & 1 != 0, ..Default::default() };
        settings.set_back_face_mode(w.back_face_mode);
        let mut log = w.collector(CollisionCollectorTraitsCastRay, 0.3);
        query.cast_ray_all(&w.ray(), &settings, &mut log, f, f, f, shape_filter);
    });
    check("collide_point", &|w, query, f, shape_filter| {
        let mut log = w.collector(CollisionCollectorTraitsCollideShape, f32::MAX);
        query.collide_point(w.position, &mut log, f, f, f, shape_filter);
    });
    let collide_shape = |w: &World, query: NarrowPhaseQuery, shape_filter: ShapeFilterArg, remove_edges: bool| {
        let base = CollideSettingsBase { collect_faces_mode: w.collect_faces_mode, ..Default::default() };
        let settings = CollideShapeSettings {
            base,
            back_face_mode: w.back_face_mode,
            max_separation_distance: if w.flags & 1 != 0 { 0.5 } else { 0.0 },
            ..Default::default()
        };
        let mut log = w.collector(CollisionCollectorTraitsCollideShape, -0.1);
        let (f, offset) = (&w.filter, w.base_offset);
        if remove_edges {
            query.collide_shape_with_internal_edge_removal(
                &w.shape,
                w.scale,
                w.transform,
                &settings,
                offset,
                &mut log,
                f,
                f,
                f,
                shape_filter,
            );
        } else {
            query.collide_shape(&w.shape, w.scale, w.transform, &settings, offset, &mut log, f, f, f, shape_filter);
        }
    };
    check("collide_shape", &|w, query, _, shape_filter| collide_shape(w, query, shape_filter, false));
    check("collide_shape_with_internal_edge_removal", &|w, query, _, shape_filter| {
        collide_shape(w, query, shape_filter, true);
    });
    check("cast_shape", &|w, query, f, shape_filter| {
        let mut settings = ShapeCastSettings {
            extra_convex_radius: if w.flags & 1 == 0 { 1.0 } else { 0.0 },
            use_shrunken_shape_and_convex_radius: w.flags & 4 != 0,
            return_deepest_point: w.flags & 8 != 0,
            ..Default::default()
        };
        settings.base.collect_faces_mode = w.collect_faces_mode;
        settings.set_back_face_mode(w.back_face_mode);
        let mut log = w.collector(CollisionCollectorTraitsCastShape, 0.3);
        let cast = RShapeCast::new(&w.shape, w.scale, w.transform, w.direction);
        query.cast_shape(&cast, &settings, w.base_offset, &mut log, f, f, f, shape_filter);
    });
    check("collect_transformed_shapes", &|w, query, f, shape_filter| {
        let mut log = w.collector(CollisionCollectorTraitsCollideShape, f32::MAX);
        let bounds = AABox::from_center_and_radius(w.position.into(), 1.5);
        query.collect_transformed_shapes(&bounds, &mut log, f, f, f, shape_filter);
    });
}
