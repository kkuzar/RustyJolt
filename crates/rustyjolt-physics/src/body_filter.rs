// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{BodyID, BodyRef};

/// Selects the bodies of a query. The user implements it, and `()` selects all.
pub trait BodyFilter {
    /// If the query must test this body.
    fn should_collide(&self, _id: BodyID) -> bool {
        true
    }

    /// As [`should_collide`](Self::should_collide), after the body is locked.
    fn should_collide_locked(&self, _body: BodyRef) -> bool {
        true
    }
}

impl BodyFilter for () {}

/// Selects all bodies but one.
#[derive(Clone, Copy, Debug)]
pub struct IgnoreSingleBodyFilter(pub BodyID);

impl BodyFilter for IgnoreSingleBodyFilter {
    fn should_collide(&self, id: BodyID) -> bool {
        self.0 != id
    }
}

/// Selects all bodies but these.
/// C++: `IgnoreMultipleBodiesFilter::IgnoreBody`, `IgnoreMultipleBodiesFilter::Clear` and
/// `IgnoreMultipleBodiesFilter::Reserve` are functions of the `Vec`.
#[derive(Clone, Debug, Default)]
pub struct IgnoreMultipleBodiesFilter(pub Vec<BodyID>);

impl BodyFilter for IgnoreMultipleBodiesFilter {
    fn should_collide(&self, id: BodyID) -> bool {
        !self.0.contains(&id)
    }
}

/// Selects the bodies of another filter but one.
#[derive(Clone, Copy)]
#[allow(missing_docs)]
pub struct IgnoreSingleBodyFilterChained<'a> {
    pub body_id: BodyID,
    pub filter: &'a dyn BodyFilter,
}

impl BodyFilter for IgnoreSingleBodyFilterChained<'_> {
    fn should_collide(&self, id: BodyID) -> bool {
        self.body_id != id && self.filter.should_collide(id)
    }

    fn should_collide_locked(&self, body: BodyRef) -> bool {
        self.filter.should_collide_locked(body)
    }
}
