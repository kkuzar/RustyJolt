// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The contacts of `CharacterVirtual`: collectors, queries, sweeps and the callbacks. See
//! `oracle/src/PhysCharacterContacts.cpp`.

use super::put;
use super::transformed_shape::put_r;
use rustyjolt_geometry::{AABox, ray_aabox_hits_direction};
use rustyjolt_math::*;
use rustyjolt_physics::*;
use rustyjolt_testkit::{Golden, In, Out};
use std::sync::{Arc, Mutex};

/// The numbers of the C++ `Script`.
struct Script(u32);

impl Script {
    fn u(&mut self, max: u32) -> u32 {
        self.0 = self.0.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
        (self.0 >> 8) % max
    }

    fn f(&mut self, min: f32, max: f32) -> f32 {
        min + (max - min) * (self.u(1 << 24) as f32 / 16_777_216.0)
    }

    fn v(&mut self, min: f32, max: f32) -> Vec3 {
        Vec3::new(self.f(min, max), self.f(min, max), self.f(min, max))
    }

    fn rot(&mut self) -> Quat {
        let (x, y, z, w) = (self.f(-1.0, 1.0), self.f(-1.0, 1.0), self.f(-1.0, 1.0), self.f(0.1, 1.0));
        Quat::new(x, y, z, w).normalized()
    }
}

fn shape(s: &mut Script, kind: u32) -> Shape {
    match kind {
        0 => SphereShape::new(s.f(0.3, 1.0), None).unwrap().into(),
        1 => {
            let half_extent = s.v(0.2, 1.0);
            BoxShape::new(half_extent, if s.u(2) == 0 { 0.05 } else { 0.0 }, None).unwrap().into()
        }
        2 => {
            let mut points = vec![
                Vec3::new(-1.0, -0.5, -1.0),
                Vec3::new(1.0, -0.5, -1.0),
                Vec3::new(0.0, -0.5, 1.0),
                Vec3::new(0.0, 1.0, 0.0),
            ];
            points.extend((0..3).map(|_| s.v(-1.0, 1.0)));
            ConvexHullShapeSettings::new(points, 0.05, None).create().unwrap()
        }
        3 => {
            let (position, rotation) = (s.v(-0.3, 0.3), s.rot());
            RotatedTranslatedShape::new(position, rotation, shape(s, 1)).unwrap().into()
        }
        4 => {
            let inner = shape(s, 1);
            ScaledShape::new(inner, s.v(0.5, 1.5)).unwrap().into()
        }
        5 => {
            let inner = shape(s, 0);
            OffsetCenterOfMassShape::new(inner, s.v(-0.2, 0.2)).unwrap().into()
        }
        7 => {
            let (v1, v2, v3) = (s.v(-2.0, 2.0), s.v(-2.0, 2.0), s.v(-2.0, 2.0));
            TriangleShape::new(v1, v2, v3, 0.0, None).unwrap().into()
        }
        8 => {
            let inner = shape(s, 1);
            let rotation = Quat::rotation(Vec3::axis_z(), 0.5 * std::f32::consts::PI);
            let rotated = RotatedTranslatedShape::new(Vec3::zero(), rotation, inner).unwrap();
            ScaledShape::new(rotated.into(), s.v(0.5, 1.5)).unwrap().into()
        }
        _ => {
            let (position, rotation, inner) = (s.v(-0.3, 0.3), s.rot(), shape(s, 2));
            let scaled = ScaledShape::new(inner, Vec3::replicate(s.f(0.5, 1.5))).unwrap();
            RotatedTranslatedShape::new(position, rotation, scaled.into()).unwrap().into()
        }
    }
}

#[derive(Default)]
struct Listener(Mutex<Vec<u32>>);

impl Listener {
    fn log(&self, kind: u32, a: u32, b: u32) {
        self.0.lock().unwrap().extend([kind, a, b]);
    }

    fn contact(&self, kind: u32, c: &CharacterContact) {
        let id = c.key.character_id_b;
        let other = if id.is_invalid() { c.key.body_b.get_index_and_sequence_number() } else { id.get_value() };
        self.log(kind, other, c.key.sub_shape_id_b.get_value());
    }

    fn added(&self, kind: u32, c: &CharacterContact, settings: &mut CharacterContactSettings) {
        self.contact(kind, c);
        settings.can_push_character = c.user_data & 8 != 0;
        settings.can_receive_impulses = c.user_data & 16 != 0;
    }

    fn persisted(&self, kind: u32, c: &CharacterContact, settings: &mut CharacterContactSettings) {
        self.contact(kind, c);
        settings.can_push_character = c.user_data & 8 == 0;
    }

    fn write(&self, o: &mut Out) {
        let log = std::mem::take(&mut *self.0.lock().unwrap());
        o.u32(log.len() as u32);
        o.u32s(&log);
    }
}

impl CharacterContactListener for Listener {
    fn on_adjust_body_velocity(&self, _: &CharacterVirtual, body: BodyRef, linear: &mut Vec3, angular: &mut Vec3) {
        self.log(1, body.get_id().get_index_and_sequence_number(), 0);
        if body.get_user_data() & 1 != 0 {
            *linear += Vec3::new(0.5, 0.0, 0.0);
        }
        if body.get_user_data() & 2 != 0 {
            *angular += Vec3::new(0.0, 1.0, 0.0);
        }
    }

    fn on_contact_validate(&self, _: &CharacterVirtual, c: &CharacterContact) -> bool {
        self.contact(2, c);
        !c.user_data.is_multiple_of(5)
    }

    fn on_character_contact_validate(&self, _: &CharacterVirtual, c: &CharacterContact) -> bool {
        self.contact(3, c);
        !c.user_data.is_multiple_of(5)
    }

    fn on_contact_added(&self, _: &CharacterVirtual, c: &CharacterContact, s: &mut CharacterContactSettings) {
        self.added(4, c, s);
    }

    fn on_contact_persisted(&self, _: &CharacterVirtual, c: &CharacterContact, s: &mut CharacterContactSettings) {
        self.persisted(5, c, s);
    }

    fn on_character_contact_added(&self, _: &CharacterVirtual, c: &CharacterContact, s: &mut CharacterContactSettings) {
        self.added(6, c, s);
    }

    fn on_character_contact_persisted(
        &self,
        _: &CharacterVirtual,
        c: &CharacterContact,
        s: &mut CharacterContactSettings,
    ) {
        self.persisted(7, c, s);
    }

    fn on_contact_removed(&self, _: &CharacterVirtual, body: BodyID, sub_shape: SubShapeID) {
        self.log(8, body.get_index_and_sequence_number(), sub_shape.get_value());
    }

    fn on_character_contact_removed(&self, _: &CharacterVirtual, other: CharacterID, sub_shape: SubShapeID) {
        self.log(9, other.get_value(), sub_shape.get_value());
    }
}

/// A hit that no shape gives, so that all rules of the collectors are reached.
struct Hit {
    /// A dummy character (0, 1) or a body (2 + index).
    target: u32,
    result: CollideShapeResult,
    fraction: f32,
    sub_shape: u32,
}

/// `CharacterVsCharacterCollisionSimple` of C++ without the character that asks, then the made up hits.
struct List {
    others: Vec<Arc<CharacterHandle>>,
    hits: Vec<Hit>,
    dummies: Vec<CharacterVirtual>,
    /// The first bodies, as they are during all queries.
    bodies: Vec<(BodyID, TransformedShape)>,
    listener: Arc<Listener>,
}

impl List {
    /// The result of a made up hit, with the character and the shape that the collector needs for it.
    fn target<'a>(
        &'a self,
        hit: &Hit,
    ) -> (CollideShapeResult, Option<&'a Arc<CharacterHandle>>, Option<&'a TransformedShape>) {
        let mut result = hit.result.clone();
        if let Some(dummy) = self.dummies.get(hit.target as usize) {
            result.sub_shape_id2 = SubShapeID::from_value(hit.sub_shape);
            return (result, Some(dummy.get_handle()), None);
        }
        let (id, shape) = &self.bodies[hit.target as usize - 2];
        result.body_id2 = *id;
        (result, None, Some(shape))
    }
}

impl CharacterVsCharacterCollision for List {
    fn collide_character(
        &self,
        character: &CharacterVirtual,
        center_of_mass_transform: RMat44,
        settings: &CollideShapeSettings,
        base_offset: RVec3,
        collector: &mut dyn CharacterCollideShapeCollector,
    ) {
        let transform1 = center_of_mass_transform.post_translated(-base_offset).to_mat44();
        let shape1 = character.get_shape();
        let bounds1 = shape1.get_world_space_bounds(transform1, Vec3::one());
        let mut own = *settings;
        for other in &self.others {
            if collector.should_early_out() {
                break;
            }
            let state = other.get_state();
            let transform2 = state.get_center_of_mass_transform().post_translated(-base_offset).to_mat44();
            own.max_separation_distance = settings.max_separation_distance + state.character_padding;
            let mut bounds2: AABox = state.shape.get_world_space_bounds(transform2, Vec3::one());
            bounds2.expand_by(Vec3::replicate(own.max_separation_distance));
            if !bounds1.overlaps(&bounds2) {
                continue;
            }
            collector.set_other_character(Some(other));
            CollisionDispatch::collide_shape_vs_shape(
                shape1,
                &state.shape,
                Vec3::one(),
                Vec3::one(),
                &transform1,
                &transform2,
                SubShapeIDCreator::default(),
                SubShapeIDCreator::default(),
                &own,
                collector,
                ShapeFilterArg::default(),
            );
        }
        for hit in &self.hits {
            if collector.should_early_out() {
                break;
            }
            let (result, other, shape) = self.target(hit);
            collector.set_context(shape);
            collector.set_other_character(other);
            collector.add_hit(&result);
        }
        collector.set_other_character(None);
        collector.set_context(None);
    }

    fn cast_character(
        &self,
        character: &CharacterVirtual,
        center_of_mass_transform: RMat44,
        direction: Vec3,
        settings: &ShapeCastSettings,
        base_offset: RVec3,
        collector: &mut dyn CharacterCastShapeCollector,
    ) {
        let transform1 = center_of_mass_transform.post_translated(-base_offset).to_mat44();
        let cast = ShapeCast::new(character.get_shape(), Vec3::one(), transform1, direction);
        let origin = cast.shape_world_bounds.get_center();
        let extents = cast.shape_world_bounds.get_extent() + Vec3::replicate(settings.extra_convex_radius);
        let mut own = *settings;
        self.listener.log(10, collector.get_early_out_fraction().to_bits(), 0);
        for other in &self.others {
            if collector.should_early_out() {
                break;
            }
            let state = other.get_state();
            let transform2 = state.get_center_of_mass_transform().post_translated(-base_offset).to_mat44();
            own.extra_convex_radius = settings.extra_convex_radius + state.character_padding;
            let mut bounds2 = state.shape.get_world_space_bounds(transform2, Vec3::one());
            bounds2.expand_by(extents + Vec3::replicate(state.character_padding));
            if !ray_aabox_hits_direction(origin, direction, &bounds2) {
                continue;
            }
            collector.set_other_character(Some(other));
            CollisionDispatch::cast_shape_vs_shape_world_space(
                &cast,
                &own,
                &state.shape,
                Vec3::one(),
                ShapeFilterArg::default(),
                &transform2,
                SubShapeIDCreator::default(),
                SubShapeIDCreator::default(),
                collector,
            );
        }
        for hit in &self.hits {
            if collector.should_early_out() {
                break;
            }
            let (base, other, shape) = self.target(hit);
            collector.set_context(shape);
            collector.set_other_character(other);
            collector.add_hit(&ShapeCastResult { base, fraction: hit.fraction, is_back_face_hit: false });
            self.listener.log(11, collector.get_early_out_fraction().to_bits(), 0);
        }
        collector.set_other_character(None);
        collector.set_context(None);
    }
}

/// Records each hit with the character that the collector was told about.
struct Recorder {
    other: u32,
    hits: Vec<u32>,
    early_out: f32,
    context: Option<TransformedShape>,
}

impl CollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape> for Recorder {
    fn get_early_out_fraction(&self) -> f32 {
        self.early_out
    }

    fn reset_early_out_fraction(&mut self, fraction: f32) {
        self.early_out = fraction;
    }

    fn set_context(&mut self, context: Option<&TransformedShape>) {
        self.context = context.cloned();
    }

    fn get_context(&self) -> Option<&TransformedShape> {
        self.context.as_ref()
    }

    fn set_user_data(&mut self, user_data: u64) {
        self.other = user_data as u32;
    }

    fn add_hit(&mut self, r: &CollideShapeResult) {
        let body = r.body_id2.get_index_and_sequence_number();
        self.hits.extend([body, r.sub_shape_id2.get_value(), self.other, r.penetration_depth.to_bits()]);
    }
}

/// A world with a character, others and filters.
struct World {
    s: Script,
    system: PhysicsSystem,
    listener: Arc<Listener>,
    character: CharacterVirtual,
    _others: Vec<CharacterVirtual>,
    ignored: IgnoreSingleBodyFilter,
}

impl World {
    fn new(seed: u32) -> Self {
        let mut s = Script(seed);
        let system = PhysicsSystem::new(PhysicsSystemSettings {
            max_bodies: 64,
            num_body_mutexes: 0,
            max_body_pairs: 64,
            max_contact_constraints: 64,
            broad_phase_layer_interface: Arc::new(BroadPhaseLayerInterfaceTable::new(1, 1)),
            object_vs_broad_phase_layer_filter: Arc::new(()),
            object_layer_pair_filter: Arc::new(()),
        })
        .unwrap();
        let bi = system.get_body_interface();

        let origin = if s.u(2) == 0 { 10000.0 } else { 0.0 };
        let origin = RVec3::new(origin, 0.0, -origin);

        let bodies: Vec<BodyID> = (0..3 + s.u(8))
            .map(|_| {
                let kind = s.u(8);
                let shape = shape(&mut s, kind);
                let position = origin + s.v(-2.0, 2.0);
                let rotation = s.rot();
                let motion_type = [EMotionType::Static, EMotionType::Kinematic, EMotionType::Dynamic][s.u(3) as usize];
                let motion_type = if kind == 7 { EMotionType::Static } else { motion_type };
                let mut body = BodyCreationSettings::new(shape, position, rotation, motion_type, ObjectLayer(0));
                body.is_sensor = s.u(6) == 0;
                body.user_data = s.u(1000).into();
                body.linear_velocity = s.v(-2.0, 2.0);
                body.angular_velocity = s.v(-2.0, 2.0);
                let id = bi.create_body(&body).unwrap();
                bi.add_body(id, EActivation::Activate).unwrap();
                id
            })
            .collect();

        let kind = s.u(8);
        let mut settings = CharacterVirtualSettings { id: CharacterID::new(77), ..Default::default() };
        settings.base.shape = Some(shape(&mut s, if kind == 7 { 8 } else { kind }));
        let position = origin + s.v(-1.0, 1.0);
        let rotation = if s.u(2) == 0 { Quat::identity() } else { s.rot() };
        settings.base.up = if s.u(3) == 0 { s.v(-1.0, 1.0).normalized_or(Vec3::axis_y()) } else { Vec3::axis_y() };
        settings.character_padding = match s.u(3) {
            0 => 0.02,
            1 => 0.0,
            _ => s.f(0.0, 0.1),
        };
        settings.shape_offset = if s.u(2) == 0 { Vec3::zero() } else { s.v(-0.3, 0.3) };
        settings.back_face_mode =
            [EBackFaceMode::IgnoreBackFaces, EBackFaceMode::CollideWithBackFaces][s.u(2) as usize];
        settings.predictive_contact_distance = s.f(0.0, 0.5);
        settings.collision_tolerance = if s.u(2) == 0 { 1.0e-3 } else { s.f(0.0, 0.1) };
        settings.max_num_hits = if s.u(2) == 0 { 256 } else { 1 + s.u(5) };
        settings.hit_reduction_cos_max_angle = [-1.0, -0.5, 0.5, 0.999][s.u(4) as usize];
        settings.base.enhanced_internal_edge_removal = s.u(3) == 0;
        if s.u(3) == 0 {
            settings.inner_body_shape = Some(SphereShape::new(0.5, None).unwrap().into());
        }
        let mut character = CharacterVirtual::new(&settings, position, rotation, 5, &system).unwrap();
        let listener = Arc::new(Listener::default());
        if s.u(4) != 0 {
            character.set_listener(Some(listener.clone()));
        }

        let others: Vec<CharacterVirtual> = (0..s.u(3))
            .map(|i| {
                let mut other = CharacterVirtualSettings { id: CharacterID::new(100 + i), ..Default::default() };
                let kind = s.u(3);
                other.base.shape = Some(shape(&mut s, kind));
                let position = origin + s.v(-2.0, 2.0);
                let rotation = s.rot();
                other.character_padding = s.f(0.0, 0.1);
                let user_data = s.u(1000).into();
                let mut other = CharacterVirtual::new(&other, position, rotation, user_data, &system).unwrap();
                other.set_linear_velocity(s.v(-2.0, 2.0));
                other
            })
            .collect();
        let mut list = List {
            others: others.iter().map(|c| c.get_handle().clone()).collect(),
            hits: Vec::new(),
            dummies: Vec::new(),
            bodies: bodies.iter().take(2).map(|&id| (id, bi.get_transformed_shape(id))).collect(),
            listener: listener.clone(),
        };
        let synthetic = s.u(2) == 0;
        if synthetic {
            for i in 0..2 {
                let mut dummy = CharacterVirtualSettings { id: CharacterID::new(300 + i), ..Default::default() };
                dummy.base.shape = Some(SphereShape::new(0.5, None).unwrap().into());
                let position = origin + s.v(-2.0, 2.0);
                dummy.character_padding = s.f(0.0, 0.1);
                let user_data = s.u(1000).into();
                let mut dummy = CharacterVirtual::new(&dummy, position, Quat::identity(), user_data, &system).unwrap();
                dummy.set_linear_velocity(s.v(-2.0, 2.0));
                list.dummies.push(dummy);
            }
            let p = settings.character_padding;
            let axes = [Vec3::axis_x(), -Vec3::axis_x(), Vec3::axis_y(), -Vec3::axis_y()];
            let depths = [-0.01, 0.0, 0.1 * p, 0.25 * p, 0.3 * p, 0.1, 0.1, 0.5];
            let fractions = [0.0, 0.001, 0.5, 0.5, 1.0, 1.001];
            // Many similar contacts of one character, so that the order of the hit reduction shows
            let similar = s.u(2) == 0;
            if similar {
                // Low enough that the reduction runs, high enough that the bodies leave room
                character.set_max_num_hits(3 + s.u(10));
                character.set_hit_reduction_cos_max_angle(if s.u(2) == 0 { 0.5 } else { 0.999 });
            }
            for _ in 0..1 + s.u(16) {
                let target = s.u(3);
                let target = if target < 2 { target } else { 2 + s.u(list.bodies.len() as u32) };
                let point = s.v(-1.0, 1.0);
                let axis = s.u(6) as usize;
                let axis = if axis < 4 { axes[axis] } else { s.v(-1.0, 1.0) };
                let depth = s.u(9) as usize;
                let depth = if depth < 8 { depths[depth] } else { s.f(-0.1, 0.2) };
                let fraction = s.u(7) as usize;
                let fraction = if fraction < 6 { fractions[fraction] } else { s.f(0.0, 1.2) };
                let sub_shape = s.u(3);
                let (target, axis, depth) = if similar {
                    let axis = Vec3::new(1.0, 0.6 * s.u(4) as f32 - 0.9, 0.0);
                    (0, axis, if s.u(2) == 0 { 0.1 } else { 0.2 })
                } else {
                    (target, axis, depth)
                };
                let result = CollideShapeResult {
                    contact_point_on2: point,
                    penetration_axis: axis,
                    penetration_depth: depth,
                    ..Default::default()
                };
                list.hits.push(Hit { target, result, fraction, sub_shape });
            }
        }
        if !others.is_empty() || synthetic {
            character.set_character_vs_character_collision(Some(Arc::new(list)));
        }

        let ignored = s.u(bodies.len() as u32 + 3) as usize;
        let ignored = IgnoreSingleBodyFilter(bodies.get(ignored).copied().unwrap_or(BodyID::INVALID));
        Self { s, system, listener, character, _others: others, ignored }
    }
}

/// A scaled compound of boxes and a compound of boxes. One of them can be mutable.
fn compound(s: &mut Script) -> Shape {
    // Any rotation only allows a uniform scale
    let uniform = s.u(2) == 0;
    let add = |s: &mut Script, settings: &mut CompoundShapeSettings, axis: Vec3, child: Shape| {
        let position = s.v(-0.8, 0.8);
        let rotation = if uniform {
            s.rot()
        } else if s.u(2) == 0 {
            Quat::identity()
        } else {
            Quat::rotation(axis, 0.5 * std::f32::consts::PI)
        };
        settings.add_shape(position, rotation, child, 0);
    };
    let kind = s.u(3);
    let create = |base, mutable| -> Shape {
        if mutable {
            MutableCompoundShapeSettings { base }.create().unwrap()
        } else {
            StaticCompoundShapeSettings { base }.create().unwrap()
        }
    };
    let (mut inner, mut outer) = (CompoundShapeSettings::default(), CompoundShapeSettings::default());
    for _ in 0..2 {
        let child = shape(s, 1);
        add(s, &mut inner, Vec3::axis_z(), child);
    }
    add(s, &mut outer, Vec3::axis_y(), create(inner, kind == 1));
    let child = shape(s, 1);
    add(s, &mut outer, Vec3::axis_x(), child);
    let scale = if uniform { Vec3::replicate(s.f(0.5, 1.5)) } else { s.v(0.5, 1.5) };
    ScaledShape::new(create(outer, kind == 2), scale).unwrap().into()
}

fn put_contact(o: &mut Out, c: &CharacterContact) {
    o.u32s(&[
        c.key.body_b.get_index_and_sequence_number(),
        c.key.character_id_b.get_value(),
        c.key.sub_shape_id_b.get_value(),
    ]);
    put_r(o, c.position);
    [c.linear_velocity, c.contact_normal, c.surface_normal].into_iter().for_each(|v| put(o, v));
    o.f32s(&[c.distance, c.fraction]);
    o.u32(c.motion_type_b as u32);
    o.bool(c.is_sensor_b);
    o.u64(c.user_data);
    o.bool(c.is_back_facing_contact);
    o.bool(c.character_b.is_some());
}

fn contacts(i: &mut In, o: &mut Out) {
    let World { mut s, system, listener, mut character, _others, ignored } = World::new(i.u32());
    let filters = CharacterFilters { body: &ignored, ..Default::default() };
    for _ in 0..3 {
        let position = character.get_position() + s.v(-0.3, 0.3);
        let movement = if s.u(2) == 0 { Vec3::zero() } else { s.v(-1.0, 1.0) };
        let shape = character.get_shape().clone();
        let mut contacts = Vec::new();
        character.get_contacts_at_position(&system, position, movement, &shape, &mut contacts, &filters);
        o.u32(contacts.len() as u32);
        o.bool(character.get_max_hits_exceeded());
        contacts.iter().for_each(|c| put_contact(o, c));

        let mut removed = Vec::new();
        character.remove_conflicting_contacts(&mut contacts, &mut removed);
        o.u32(contacts.len() as u32);
        for c in &contacts {
            o.u32(c.key.body_b.get_index_and_sequence_number());
            o.f32(c.distance);
        }
        o.u32(removed.len() as u32);
        for key in &removed {
            o.u32s(&[
                key.body_b.get_index_and_sequence_number(),
                key.character_id_b.get_value(),
                key.sub_shape_id_b.get_value(),
            ]);
        }

        let rotation = s.rot();
        let base_offset = character.get_position() + s.v(-1.0, 1.0);
        let max_separation = s.f(0.0, 0.3);
        let mut recorder = Recorder { other: 0, hits: Vec::new(), early_out: f32::MAX, context: None };
        character.check_collision(
            &system,
            position,
            rotation,
            movement,
            max_separation,
            &shape,
            base_offset,
            &mut recorder,
            &filters,
        );
        o.u32(recorder.hits.len() as u32);
        o.u32s(&recorder.hits);
    }
    listener.write(o);
}

fn sweep(i: &mut In, o: &mut Out) {
    let World { mut s, system, listener, mut character, _others, ignored } = World::new(i.u32());
    let filters = CharacterFilters { body: &ignored, ..Default::default() };
    // To cast each child for the character padding
    if s.u(2) == 0 {
        let shape = compound(&mut s);
        assert!(character.set_shape(&system, &shape, f32::MAX, &filters));
    }
    let shape = character.get_shape().clone();
    let mut contacts = Vec::new();
    let position = character.get_position();
    character.get_contacts_at_position(&system, position, Vec3::zero(), &shape, &mut contacts, &filters);

    for _ in 0..8 {
        let ignored: Vec<ContactKey> = contacts.iter().filter(|_| s.u(4) == 0).map(|c| c.key).collect();
        let position = character.get_position() + s.v(-1.0, 1.0);
        let displacement = if s.u(8) == 0 { s.v(-1.0e-4, 1.0e-4) } else { s.v(-4.0, 4.0) };
        let first = character.get_first_contact_for_sweep(&system, position, displacement, &ignored, &filters);
        let valid = character.validate_movement(&system, position, displacement, &ignored, &filters);
        for contact in [first, valid] {
            o.bool(contact.is_some());
            contact.iter().for_each(|c| put_contact(o, c));
        }
    }
    listener.write(o);
}

fn tracking(i: &mut In, o: &mut Out) {
    let World { mut s, system, listener, mut character, _others, ignored: _ } = World::new(i.u32());
    let mut settings = CharacterVirtualSettings { id: CharacterID::new(200), ..Default::default() };
    settings.base.shape = Some(SphereShape::new(1.0, None).unwrap().into());
    let dummy = CharacterVirtual::new(&settings, RVec3::zero(), Quat::identity(), 0, &system).unwrap();

    let pool: Vec<CharacterContact> = (0..40)
        .map(|_| {
            let mut contact = CharacterContact::default();
            let (id, sub_shape) = (s.u(8), s.u(4));
            if s.u(3) == 0 {
                contact.key.character_id_b = CharacterID::new(id);
                contact.character_b = Some(dummy.get_handle().clone());
            } else {
                contact.key.body_b = BodyID::new(id);
            }
            contact.key.sub_shape_id_b = SubShapeID::from_value(sub_shape);
            contact.user_data = s.u(1000).into();
            contact
        })
        .collect();

    let mut depth = 0;
    for _ in 0..80 {
        match s.u(10) {
            0 => {
                character.start_tracking_contact_changes();
                depth += 1;
            }
            1 | 2 => {
                if depth > 0 {
                    character.finish_tracking_contact_changes();
                    depth -= 1;
                }
            }
            3 => o.bool(character.validate_contact(&pool[s.u(40) as usize])),
            4 => {
                if s.u(4) == 0 {
                    let new = character.get_listener().is_none().then(|| listener.clone() as _);
                    character.set_listener(new);
                }
            }
            _ => {
                let contact = &pool[s.u(40) as usize];
                let (can_push_character, can_receive_impulses) = (s.u(2) == 0, s.u(2) == 0);
                let mut settings = CharacterContactSettings { can_push_character, can_receive_impulses };
                character.contact_added(contact, &mut settings);
                o.bool(settings.can_push_character);
                o.bool(settings.can_receive_impulses);
            }
        }
    }
    (0..depth).for_each(|_| character.finish_tracking_contact_changes());
    listener.write(o);
}

#[test]
fn character_contacts() {
    Golden::load("phys.character_contacts").check("contacts", contacts);
    Golden::load("phys.character_sweep").check("sweep", sweep);
    Golden::load("phys.character_tracking").check("tracking", tracking);
}
