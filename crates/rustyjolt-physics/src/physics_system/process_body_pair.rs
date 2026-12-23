// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::step_world::StepWorld;
use crate::*;
use rustyjolt_math::{Mat44, Vec3, std_max};

/// Finds the contacts of two bodies with the narrow phase. C++ calls it `PhysicsSystem::ProcessBodyPair`.
pub fn process_body_pair(world: &StepWorld, writer: &mut ContactWriter, manifolds: &mut Manifolds, pair: BodyPair) {
    let bodies = world.bodies();
    let (mut body1, mut body2) = (bodies.get(pair.body_a.get_index()), bodies.get(pair.body_b.get_index()));
    debug_assert!(body1.is_active());
    body2.validate_motion();

    if body2.is_soft_body() {
        // The jobs for soft bodies do the rest
        if !body2.is_active() {
            world.active_bodies().activate(bodies, &[pair.body_b]);
        }
        return;
    }

    // The collision is calculated in the space of body 1: that of a small body that moves is more accurate than that of
    // a large static one
    let (motion1, motion2) = (body1.get_motion_type(), body2.get_motion_type());
    if motion1 < motion2 || motion1 == motion2 && pair.body_b < pair.body_a {
        std::mem::swap(&mut body1, &mut body2);
    }

    let settings = &world.options.settings;
    if settings.use_body_pair_contact_cache
        && !(body1.is_collision_cache_invalid() || body2.is_collision_cache_invalid())
        && writer.get_contacts_from_cache(body1, body2)
    {
        return;
    }
    // Also without a contact: the next step uses that too
    if !writer.add_body_pair(body1, body2) {
        return; // The cache is full
    }

    let is_sensor = body1.is_sensor() || body2.is_sensor();
    let mut collide_settings = CollideShapeSettings {
        max_separation_distance: if is_sensor { 0.0 } else { settings.speculative_contact_distance },
        internal_edge_removal_vertex_tolerance_sq: settings.internal_edge_removal_vertex_tolerance_sq,
        ..Default::default()
    };
    let base = &mut collide_settings.base;
    base.collect_faces_mode = ECollectFacesMode::CollectFaces;
    if !settings.check_active_edges {
        base.active_edge_mode = EActiveEdgeMode::CollideWithAll;
    }
    base.active_edge_movement_direction = body1.get_linear_velocity() - body2.get_linear_velocity();

    let filter = world.options.sim_shape_filter.as_deref();
    let filter = filter.map(|filter| SimShapeFilterWrapper { filter, body1, body2 });
    let filter = filter.as_ref().map_or(ShapeFilterArg::default(), |filter| ShapeFilterArg::new(filter));

    let transform1 = Mat44::rotation(body1.get_rotation());
    let offset = body1.get_center_of_mass_position();
    let transform2 = body2.get_center_of_mass_transform().post_translated(-offset).to_mat44();

    manifolds.len = 0;
    let reduce = settings.use_manifold_reduction && body1.get_use_manifold_reduction_with_body(body2);
    let mut collector = ContactCollector {
        world,
        body1,
        body2,
        reduce,
        validate: true,
        link_and_activate_bodies: true,
        early_out_fraction: CollisionCollectorTraitsCollideShape::INITIAL_EARLY_OUT_FRACTION,
        manifolds,
        writer,
    };
    let collide = &world.options.sim_collide_body_vs_body;
    collide(body1, body2, transform1, transform2, &mut collide_settings, &mut collector, filter);
    if reduce {
        collector.add_manifolds();
    }
}

/// See [`PhysicsSystem::default_sim_collide_body_vs_body`].
pub fn default_sim_collide_body_vs_body(
    body1: BodyRef,
    body2: BodyRef,
    center_of_mass_transforms: [Mat44; 2],
    settings: &mut CollideShapeSettings,
    collector: &mut CollideShapeCollector,
    shape_filter: ShapeFilterArg,
) {
    let collide = if body1.get_enhanced_internal_edge_removal_with_body(body2) {
        settings.base.active_edge_mode = EActiveEdgeMode::CollideWithAll;
        InternalEdgeRemovingCollector::collide_shape_vs_shape
    } else {
        CollisionDispatch::collide_shape_vs_shape
    };
    let ([transform1, transform2], id) = (&center_of_mass_transforms, SubShapeIDCreator::default());
    let (shape1, shape2, scale) = (body1.get_shape(), body2.get_shape(), Vec3::one());
    collide(shape1, shape2, scale, scale, transform1, transform2, id, id, settings, collector, shape_filter);
}

/// The most manifolds of a pair of bodies with reduction. Then the one with the least penetration is replaced.
const MAX_MANIFOLDS: usize = 32;

/// The manifolds of a pair of bodies. A job uses the memory again for the next pair, because a manifold is large.
#[derive(Default)]
pub struct Manifolds {
    /// Each with the normal of its first hit.
    manifolds: Vec<(ContactManifold, Vec3)>,
    len: usize,
}

impl Manifolds {
    /// Starts a manifold without points at place `i`, which is at most the length.
    fn start(&mut self, i: usize, body1: BodyRef, normal: Vec3, result: &CollideShapeResult) {
        if i == self.manifolds.len() {
            self.manifolds.push(Default::default());
        }
        self.len = self.len.max(i + 1);
        let (m, first_normal) = &mut self.manifolds[i];
        *first_normal = normal;
        m.base_offset = body1.get_center_of_mass_position();
        m.world_space_normal = normal;
        m.penetration_depth = result.penetration_depth;
        (m.sub_shape_id1, m.sub_shape_id2) = (result.sub_shape_id1, result.sub_shape_id2);
        m.relative_contact_points_on1.clear();
        m.relative_contact_points_on2.clear();
    }

    /// The place of the manifold for a hit: one with a similar normal or a new one. `None` when the hit is not
    /// important.
    fn find_or_start(
        &mut self,
        body1: BodyRef,
        normal: Vec3,
        result: &CollideShapeResult,
        cos_max_delta_rotation: f32,
    ) -> Option<usize> {
        let manifolds = &mut self.manifolds[..self.len];
        let similar = manifolds.iter().position(|(_, first)| normal.dot(*first) >= cos_max_delta_rotation);
        if let Some(i) = similar {
            let m = &mut manifolds[i].0;
            m.world_space_normal += normal;
            m.penetration_depth = std_max(m.penetration_depth, result.penetration_depth);
            return Some(i);
        }
        let mut i = self.len;
        if i == MAX_MANIFOLDS {
            let depth = |i: usize| manifolds[i].0.penetration_depth;
            i = (1..MAX_MANIFOLDS).fold(0, |least, i| if depth(i) < depth(least) { i } else { least });
            if result.penetration_depth < depth(i) {
                return None;
            }
        }
        self.start(i, body1, normal, result);
        Some(i)
    }
}

/// Makes contacts of the hits: with `reduce` one for all hits with a similar normal, after the last hit; else one for
/// each hit.
struct ContactCollector<'a, 'b> {
    world: &'a StepWorld,
    body1: BodyRef<'a>,
    body2: BodyRef<'a>,
    reduce: bool,
    /// If the listener still decides about each hit.
    validate: bool,
    link_and_activate_bodies: bool,
    early_out_fraction: f32,
    manifolds: &'a mut Manifolds,
    writer: &'a mut ContactWriter<'b>,
}

impl ContactCollector<'_, '_> {
    /// Asks the listener about a hit.
    fn accept(&mut self, result: &CollideShapeResult) -> bool {
        if !self.validate {
            return true;
        }
        let (body1, body2, context) = (self.body1, self.body2, self.world.context());
        let base_offset = body1.get_center_of_mass_position();
        match self.world.callbacks.validate_contact_point(context, body1, body2, base_offset, result) {
            ValidateResult::AcceptContact => true,
            ValidateResult::AcceptAllContactsForThisBodyPair => {
                self.validate = false;
                true
            }
            ValidateResult::RejectContact => false,
            ValidateResult::RejectAllContactsForThisBodyPair => {
                self.force_early_out();
                false
            }
        }
    }

    /// Adds manifold `i` to the constraints with at most 4 points.
    fn add_contact(&mut self, i: usize) {
        let m = &mut self.manifolds.manifolds[i].0;
        if m.relative_contact_points_on1.len() > 4 {
            let (on1, on2) = (&mut m.relative_contact_points_on1, &mut m.relative_contact_points_on2);
            prune_contact_points_drawn(
                m.world_space_normal,
                on1,
                on2,
                #[cfg(feature = "debug-renderer")]
                self.world.options.debug_draw.as_deref().map(|draw| (draw, m.base_offset)),
            );
        }
        self.writer.add_contact_constraint(&mut self.link_and_activate_bodies, self.body1, self.body2, m);
    }

    /// Adds the manifolds with the average of their normals.
    fn add_manifolds(&mut self) {
        for i in 0..self.manifolds.len {
            let normal = &mut self.manifolds.manifolds[i].0.world_space_normal;
            *normal = normal.normalized();
            self.add_contact(i);
        }
    }
}

impl CollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape> for ContactCollector<'_, '_> {
    fn get_early_out_fraction(&self) -> f32 {
        self.early_out_fraction
    }

    fn reset_early_out_fraction(&mut self, fraction: f32) {
        self.early_out_fraction = fraction;
    }

    fn set_context(&mut self, _: Option<&TransformedShape>) {
        {}
    }

    fn get_context(&self) -> Option<&TransformedShape> {
        None
    }

    /// C++ asserts here that no hit comes after an early out. That is not true for the hits that
    /// [`InternalEdgeRemovingCollector`] kept back. They ask the listener again, as in a release build of C++.
    fn add_hit(&mut self, result: &CollideShapeResult) {
        debug_assert!(self.body1.get_motion_type() >= self.body2.get_motion_type());
        if !self.accept(result) {
            return;
        }
        let settings = &self.world.options.settings;
        let normal = result.penetration_axis.normalized();
        let i = if self.reduce {
            let cos_max_delta_rotation = settings.contact_normal_cos_max_delta_rotation;
            match self.manifolds.find_or_start(self.body1, normal, result, cos_max_delta_rotation) {
                Some(i) => i,
                None => return,
            }
        } else {
            self.manifolds.start(0, self.body1, normal, result);
            0
        };

        let (m, first_normal) = &mut self.manifolds.manifolds[i];
        let (on1, on2) = (&mut m.relative_contact_points_on1, &mut m.relative_contact_points_on2);
        manifold_between_two_faces_drawn(
            result.contact_point_on1,
            result.contact_point_on2,
            result.penetration_axis,
            settings.speculative_contact_distance + settings.manifold_tolerance,
            &result.shape1_face,
            &result.shape2_face,
            on1,
            on2,
            #[cfg(feature = "debug-renderer")]
            self.world.options.debug_draw.as_deref().map(|draw| (draw, m.base_offset)),
        );
        if !self.reduce {
            self.add_contact(i);
        } else if on1.len() > 32 {
            // The next hit can add 32 points
            prune_contact_points_drawn(
                *first_normal,
                on1,
                on2,
                #[cfg(feature = "debug-renderer")]
                self.world.options.debug_draw.as_deref().map(|draw| (draw, m.base_offset)),
            );
        }
    }
}
