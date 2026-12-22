// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::*;
use rustyjolt_core::quick_sort;
use rustyjolt_math::{Mat44, Vec3, square};
use std::cell::Cell;
use std::mem::take;

/// C++ has a place for 128 vertices and 32 hits on the stack, and more on the heap. Here a collector takes these lists
/// from its thread, because to allocate them takes longer than to handle a few hits.
#[derive(Default)]
struct Lists {
    /// The vertices of the faces of shape 2 that were handled, each with the sub shape of shape 1. That is because shape
    /// 1 can be a compound, and its parts do not void the features for each other.
    voided_features: Vec<(SubShapeID, Vec3)>,
    delayed_results: Vec<CollideShapeResult>,
    sorted_indices: Vec<usize>,
}

thread_local! {
    static LISTS: Cell<Lists> = Cell::default();
}

/// Gives the lists back to the thread, but not when they became very large.
struct Memory(Lists);

impl Drop for Memory {
    fn drop(&mut self) {
        if self.0.delayed_results.capacity() <= 64 && self.0.voided_features.capacity() <= 256 {
            self.0.voided_features.clear();
            self.0.delayed_results.clear();
            // An error means that the thread ends
            let _ = LISTS.try_with(|lists| lists.set(take(&mut self.0)));
        }
    }
}

/// Removes the hits with internal edges, which give ghost collisions, and passes the others to another collector.
///
/// Based on: Contact generation for meshes - Pierre Terdiman (<https://www.codercorner.com/MeshContacts.pdf>)
///
/// The query needs [`EActiveEdgeMode::CollideWithAll`] and [`ECollectFacesMode::CollectFaces`].
pub struct InternalEdgeRemovingCollector<'a, 'b> {
    chained: &'a mut CollideShapeCollector<'b>,
    early_out_fraction: f32,
    memory: Memory,
    vertex_tolerance_sq: f32,
}

impl<'a, 'b> InternalEdgeRemovingCollector<'a, 'b> {
    /// Passes the hits to `chained`. For the tolerance see
    /// [`CollideShapeSettings::internal_edge_removal_vertex_tolerance_sq`].
    pub fn new(chained: &'a mut CollideShapeCollector<'b>, vertex_tolerance_sq: f32) -> Self {
        Self {
            early_out_fraction: chained.get_early_out_fraction(),
            chained,
            memory: Memory(LISTS.take()),
            vertex_tolerance_sq,
        }
    }

    /// If a face with this vertex was handled before.
    fn is_voided(&self, id: SubShapeID, v: Vec3) -> bool {
        self.memory
            .0
            .voided_features
            .iter()
            .any(|&(i, feature)| i == id && v.is_close(feature, self.vertex_tolerance_sq))
    }

    fn void_features(&mut self, result: &CollideShapeResult) {
        for &v in result.shape2_face.iter() {
            if !self.is_voided(result.sub_shape_id1, v) {
                self.memory.0.voided_features.push((result.sub_shape_id1, v));
            }
        }
    }

    /// Passes a hit on. The context needs no copy, because both collectors have the same one.
    fn chain(&mut self, result: &CollideShapeResult) {
        self.chained.add_hit(result);
        self.update_early_out_fraction(self.chained.get_early_out_fraction());
    }

    /// Handles the hits that had to wait for the others. Call it after the query, or let `on_body_end` do it.
    pub fn flush(&mut self) {
        if self.memory.0.delayed_results.is_empty() {
            self.memory.0.voided_features.clear();
            return;
        }
        let mut results = take(&mut self.memory.0.delayed_results);
        let mut sorted_indices = take(&mut self.memory.0.sorted_indices);

        // The deepest hits first
        sorted_indices.clear();
        sorted_indices.extend(0..results.len());
        quick_sort(&mut sorted_indices, |&a, &b| results[a].penetration_depth > results[b].penetration_depth);

        for &i in &sorted_indices {
            let r = &results[i];
            let (v1, v2) = closest_feature(&r.shape2_face, r.contact_point_on2);
            if !(self.is_voided(r.sub_shape_id1, v1) && self.is_voided(r.sub_shape_id1, v2)) {
                self.chain(r);
            }
            self.void_features(r);
        }

        self.memory.0.voided_features.clear();
        results.clear();
        self.memory.0.delayed_results = results;
        self.memory.0.sorted_indices = sorted_indices;
    }

    /// As [`CollisionDispatch::collide_shape_vs_shape`], without the internal edges.
    pub fn collide_shape_vs_shape(
        shape1: &Shape,
        shape2: &Shape,
        scale1: Vec3,
        scale2: Vec3,
        center_of_mass_transform1: &Mat44,
        center_of_mass_transform2: &Mat44,
        id1: SubShapeIDCreator,
        id2: SubShapeIDCreator,
        settings: &CollideShapeSettings,
        collector: &mut CollideShapeCollector,
        filter: ShapeFilterArg,
    ) {
        debug_assert!(settings.base.active_edge_mode == EActiveEdgeMode::CollideWithAll);
        debug_assert!(settings.base.collect_faces_mode == ECollectFacesMode::CollectFaces);

        let mut wrapper =
            InternalEdgeRemovingCollector::new(collector, settings.internal_edge_removal_vertex_tolerance_sq);
        CollisionDispatch::collide_shape_vs_shape(
            shape1,
            shape2,
            scale1,
            scale2,
            center_of_mass_transform1,
            center_of_mass_transform2,
            id1,
            id2,
            settings,
            &mut wrapper,
            filter,
        );
        wrapper.flush();
    }
}

/// The edge of the face that is closest to `point`, or twice the same vertex when a vertex is closest.
fn closest_feature(face: &[Vec3], point: Vec3) -> (Vec3, Vec3) {
    let mut best_dist_sq = f32::MAX;
    let mut best = (0, 0);
    let mut i1 = face.len() - 1;
    let mut v1 = face[i1] - point;
    for i2 in 0..face.len() {
        let v2 = face[i2] - point;
        let v1_v2 = v2 - v1;
        let denominator = v1_v2.length_sq();
        // When v2 is closest, a later edge finds it. For an edge without length use v1.
        let fraction = if denominator < square(f32::EPSILON) { 0.0 } else { -v1.dot(v1_v2) / denominator };
        let closest = if fraction < 1.0e-6 {
            Some((v1, (i1, i1)))
        } else if fraction < 1.0 - 1.0e-6 {
            Some((v1 + fraction * v1_v2, (i1, i2)))
        } else {
            None
        };
        if let Some((v, feature)) = closest {
            let dist_sq = v.length_sq();
            if dist_sq < best_dist_sq {
                best_dist_sq = dist_sq;
                best = feature;
            }
        }
        i1 = i2;
        v1 = v2;
    }
    (face[best.0], face[best.1])
}

impl CollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape>
    for InternalEdgeRemovingCollector<'_, '_>
{
    fn get_early_out_fraction(&self) -> f32 {
        self.early_out_fraction
    }

    fn reset_early_out_fraction(&mut self, fraction: f32) {
        self.early_out_fraction = fraction;
    }

    fn set_context(&mut self, context: Option<&TransformedShape>) {
        self.chained.set_context(context);
    }

    fn get_context(&self) -> Option<&TransformedShape> {
        self.chained.get_context()
    }

    fn reset(&mut self) {
        self.early_out_fraction = CollisionCollectorTraitsCollideShape::INITIAL_EARLY_OUT_FRACTION;
        self.chained.reset();
        self.memory.0.voided_features.clear();
        self.memory.0.delayed_results.clear();
    }

    fn on_body(&mut self, body: BodyRef) {
        self.chained.on_body(body);
    }

    fn add_hit(&mut self, result: &CollideShapeResult) {
        // Hits with the front of a face, less than 1 degree from its normal, need not wait. Without a normal there is
        // nothing to compare with.
        if let [v0, v1, v2, ..] = result.shape2_face[..] {
            let triangle_normal = (v1 - v0).cross(v2 - v0);
            let triangle_normal_len = triangle_normal.length();
            let is_degenerate = triangle_normal_len < 1.0e-6;
            let contact_normal_len = result.penetration_axis.length();
            let cos = triangle_normal.dot(-result.penetration_axis);
            let is_face_contact = cos > 0.999848 * contact_normal_len * triangle_normal_len;
            if !is_degenerate && !is_face_contact {
                self.memory.0.delayed_results.push(result.clone());
                return;
            }
        }
        self.chain(result);
        self.void_features(result);
    }

    fn on_body_end(&mut self) {
        self.flush();
        self.chained.on_body_end();
    }
}
