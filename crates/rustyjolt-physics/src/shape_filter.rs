// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{BodyID, Shape, SubShapeID};

/// Decides which shapes collide. The user implements it.
///
/// `id1` and `id2` are the paths from the root shape to the shape, and `body_id2` is the body of shape 2. That is
/// `mBodyID2` in C++; it is invalid for a query that is not for a body.
pub trait ShapeFilter {
    /// For queries without a shape 1, such as a ray. C++ calls it `ShouldCollide`.
    fn should_collide(&self, _shape2: &Shape, _id2: SubShapeID, _body_id2: BodyID) -> bool {
        true
    }

    /// For a shape against a shape. It is called for each level of the shapes: twice for a compound with a box, but not
    /// for each triangle of a mesh. C++ calls it `ShouldCollide`.
    fn should_collide_pair(
        &self,
        _shape1: &Shape,
        _id1: SubShapeID,
        _shape2: &Shape,
        _id2: SubShapeID,
        _body_id2: BodyID,
    ) -> bool {
        true
    }
}

/// How the queries pass a [`ShapeFilter`]. The default lets everything collide.
#[derive(Clone, Copy, Default)]
pub struct ShapeFilterArg<'a> {
    filter: Option<&'a dyn ShapeFilter>,
    body_id2: BodyID,
    reversed: bool,
}

impl<'a> ShapeFilterArg<'a> {
    /// Passes a filter.
    pub fn new(filter: &'a dyn ShapeFilter) -> Self {
        Self { filter: Some(filter), ..Self::default() }
    }

    /// Sets the body of shape 2.
    #[must_use]
    pub fn with_body_id2(self, body_id2: BodyID) -> Self {
        Self { body_id2, ..self }
    }

    /// For a function that exchanges shape 1 and 2: the filter gets them in the original order. C++:
    /// `ReversedShapeFilter`.
    #[must_use]
    pub fn reversed(self) -> Self {
        Self { reversed: !self.reversed, ..self }
    }

    /// Calls [`ShapeFilter::should_collide`].
    pub fn should_collide(&self, shape2: &Shape, id2: SubShapeID) -> bool {
        self.filter.is_none_or(|f| f.should_collide(shape2, id2, self.body_id2))
    }

    /// Calls [`ShapeFilter::should_collide_pair`].
    pub fn should_collide_pair(&self, shape1: &Shape, id1: SubShapeID, shape2: &Shape, id2: SubShapeID) -> bool {
        self.filter.is_none_or(|f| {
            if self.reversed {
                f.should_collide_pair(shape2, id2, shape1, id1, self.body_id2)
            } else {
                f.should_collide_pair(shape1, id1, shape2, id2, self.body_id2)
            }
        })
    }
}
