// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `LoggingContactListener.h` of the C++ tests.

use rustyjolt_math::RVec3;
use rustyjolt_physics::*;
use std::sync::Mutex;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EType {
    Validate,
    Add,
    Persist,
    Remove,
}

#[derive(Clone, Debug)]
pub struct LogEntry {
    pub kind: EType,
    pub body1: BodyID,
    pub body2: BodyID,
    /// For `Remove` only the sub shape IDs are set.
    pub manifold: Option<ContactManifold>,
}

/// Records the calls.
#[derive(Default)]
pub struct LoggingContactListener {
    log: Mutex<Vec<LogEntry>>,
    /// The contacts that are there now.
    existing_contacts: Mutex<Vec<SubShapeIDPair>>,
}

fn pair(body1: BodyRef, body2: BodyRef, m: &ContactManifold) -> SubShapeIDPair {
    assert!(body1.get_id() < body2.get_id());
    SubShapeIDPair {
        body1_id: body1.get_id(),
        sub_shape_id1: m.sub_shape_id1,
        body2_id: body2.get_id(),
        sub_shape_id2: m.sub_shape_id2,
    }
}

impl LoggingContactListener {
    fn add(&self, kind: EType, body1: BodyID, body2: BodyID, manifold: Option<&ContactManifold>) {
        self.log.lock().unwrap().push(LogEntry { kind, body1, body2, manifold: manifold.cloned() });
    }

    /// The calls since the last `take`. C++ uses `GetEntry` and `Clear`.
    pub fn take(&self) -> Vec<LogEntry> {
        std::mem::take(&mut self.log.lock().unwrap())
    }
}

/// If there is a call of this kind for the two bodies, in any order.
pub fn contains(log: &[LogEntry], kind: EType, id1: BodyID, id2: BodyID) -> bool {
    log.iter().any(|e| e.kind == kind && ([e.body1, e.body2] == [id1, id2] || [e.body1, e.body2] == [id2, id1]))
}

impl ContactListener for LoggingContactListener {
    fn on_contact_validate(
        &self,
        _: StepContext,
        body1: BodyRef,
        body2: BodyRef,
        _: RVec3,
        _: &CollideShapeResult,
    ) -> ValidateResult {
        let (motion1, motion2) = (body1.get_motion_type(), body2.get_motion_type());
        assert!(motion1 >= motion2 || motion1 == motion2 && body1.get_id() < body2.get_id());
        self.add(EType::Validate, body1.get_id(), body2.get_id(), None);
        ValidateResult::AcceptContact
    }

    fn on_contact_added(
        &self,
        _: StepContext,
        body1: BodyRef,
        body2: BodyRef,
        manifold: &ContactManifold,
        _: &mut ContactSettings,
    ) {
        let (mut existing, pair) = (self.existing_contacts.lock().unwrap(), pair(body1, body2, manifold));
        assert!(!existing.contains(&pair));
        existing.push(pair);
        self.add(EType::Add, body1.get_id(), body2.get_id(), Some(manifold));
    }

    fn on_contact_persisted(
        &self,
        _: StepContext,
        body1: BodyRef,
        body2: BodyRef,
        manifold: &ContactManifold,
        _: &mut ContactSettings,
    ) {
        assert!(self.existing_contacts.lock().unwrap().contains(&pair(body1, body2, manifold)));
        self.add(EType::Persist, body1.get_id(), body2.get_id(), Some(manifold));
    }

    fn on_contact_removed(&self, _: StepContext, pair: &SubShapeIDPair) {
        assert!(pair.body1_id < pair.body2_id);
        let mut existing = self.existing_contacts.lock().unwrap();
        let place = existing.iter().position(|p| p == pair).expect("the contact was added");
        existing.swap_remove(place);
        let mut manifold = ContactManifold::default();
        (manifold.sub_shape_id1, manifold.sub_shape_id2) = (pair.sub_shape_id1, pair.sub_shape_id2);
        self.add(EType::Remove, pair.body1_id, pair.body2_id, Some(&manifold));
    }
}
