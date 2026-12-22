// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{BodyID, BodyRef, Shape, ShapeFilter, SubShapeID};

/// Decides during a step which shapes collide. The user implements it. Several threads call it at the same time.
pub trait SimShapeFilter: Send + Sync {
    /// If the two shapes collide. It is called for each level of the shapes: twice for a compound with a box, but not
    /// for
    /// each triangle of a mesh. The IDs are the paths from the shape of the body to the shape.
    fn should_collide(
        &self,
        body1: BodyRef,
        shape1: &Shape,
        id1: SubShapeID,
        body2: BodyRef,
        shape2: &Shape,
        id2: SubShapeID,
    ) -> bool;
}

/// Passes a [`SimShapeFilter`] to a query. Without a filter use `ShapeFilterArg::default()`.
#[derive(Clone, Copy)]
#[allow(missing_docs)]
pub struct SimShapeFilterWrapper<'a> {
    pub filter: &'a dyn SimShapeFilter,
    pub body1: BodyRef<'a>,
    pub body2: BodyRef<'a>,
}

impl ShapeFilter for SimShapeFilterWrapper<'_> {
    fn should_collide(&self, shape2: &Shape, id2: SubShapeID, _: BodyID) -> bool {
        let shape1 = self.body1.get_shape();
        self.filter.should_collide(self.body1, shape1, SubShapeID::default(), self.body2, shape2, id2)
    }

    fn should_collide_pair(&self, shape1: &Shape, id1: SubShapeID, shape2: &Shape, id2: SubShapeID, _: BodyID) -> bool {
        self.filter.should_collide(self.body1, shape1, id1, self.body2, shape2, id2)
    }
}
