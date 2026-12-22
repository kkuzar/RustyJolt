// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![expect(unused_variables)] // Step 0: remove it with the last `todo!()` of this file

use crate::*;
use rustyjolt_math::{Mat44, Vec3};

/// Removes the hits with internal edges, which give ghost collisions, and passes the others to another collector.
///
/// Based on: Contact generation for meshes - Pierre Terdiman (<https://www.codercorner.com/MeshContacts.pdf>)
///
/// The query needs [`EActiveEdgeMode::CollideWithAll`] and [`ECollectFacesMode::CollectFaces`].
pub struct InternalEdgeRemovingCollector<'a, 'b> {
    chained: &'a mut CollideShapeCollector<'b>,
    early_out_fraction: f32,
}

impl<'a, 'b> InternalEdgeRemovingCollector<'a, 'b> {
    /// Passes the hits to `chained`. For the tolerance see
    /// [`CollideShapeSettings::internal_edge_removal_vertex_tolerance_sq`].
    pub fn new(chained: &'a mut CollideShapeCollector<'b>, vertex_tolerance_sq: f32) -> Self {
        todo!()
    }

    /// Handles the hits that had to wait for the others. Call it after the query, or let `on_body_end` do it.
    pub fn flush(&mut self) {
        todo!()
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
        todo!()
    }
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
        todo!()
    }

    fn on_body(&mut self, body: BodyRef) {
        self.chained.on_body(body);
    }

    fn add_hit(&mut self, result: &CollideShapeResult) {
        todo!()
    }

    fn on_body_end(&mut self) {
        self.flush();
        self.chained.on_body_end();
    }
}
