// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![cfg_attr(not(feature = "double-precision"), expect(clippy::useless_conversion))] // `RVec3` to `Vec3`

use crate::*;
use rustyjolt_math::{Mat44, RVec3, Real, Vec3};

/// The two bodies and the position on each relative to its center of mass. For the point, fixed, distance
/// and cone constraint.
#[derive(Clone)]
pub(super) struct Anchors {
    pub(super) body1: BodyID,
    pub(super) body2: BodyID,
    pub(super) point1: Vec3,
    pub(super) point2: Vec3,
    /// For the velocity phase.
    pub(super) solver_bodies: SolverBodies,
}

/// The point relative to the center of mass of the body.
pub(super) fn local_point(space: EConstraintSpace, point: RVec3, body: BodyRef) -> Vec3 {
    match space {
        EConstraintSpace::WorldSpace => body.get_inverse_center_of_mass_transform() * point,
        EConstraintSpace::LocalToBodyCOM => point,
    }
    .into()
}

impl Anchors {
    pub(super) fn new(body1: BodyRef, body2: BodyRef, space: EConstraintSpace, points: [RVec3; 2]) -> Self {
        Self {
            body1: body1.get_id(),
            body2: body2.get_id(),
            point1: local_point(space, points[0], body1),
            point2: local_point(space, points[1], body2),
            solver_bodies: SolverBodies::default(),
        }
    }

    /// For [`Constraint::setup_velocity_constraint`]: finds the bodies and reads what does not change during a step.
    #[inline(always)]
    pub(super) fn setup<'a>(&mut self, bodies: Bodies<'a>) -> [BodyStep<'a>; 2] {
        let bodies = two_bodies([self.body1, self.body2], bodies);
        self.solver_bodies = SolverBodies::new(&bodies);
        bodies
    }

    /// For [`Constraint::notify_shape_changed`]. The world has an invalid ID, and its shape never changes.
    pub(super) fn notify_shape_changed(&mut self, id: BodyID, delta_com: Vec3) {
        if id.is_invalid() {
            return;
        }
        if id == self.body1 {
            self.point1 -= delta_com;
        } else if id == self.body2 {
            self.point2 -= delta_com;
        }
    }
}

pub(super) fn rotations(bodies: &[BodyStep; 2]) -> [Mat44; 2] {
    bodies.map(|body| Mat44::rotation(body.get_rotation()))
}

/// The body that can move, or the point between both that is closer to the lightest.
pub(super) fn detect_point(body1: BodyRef, body2: BodyRef) -> RVec3 {
    let (position1, position2) = (body1.get_center_of_mass_position(), body2.get_center_of_mass_position());
    if !body1.can_be_kinematic_or_dynamic() {
        return position2;
    }
    if !body2.can_be_kinematic_or_dynamic() {
        return position1;
    }
    let [inv_m1, inv_m2] = [body1, body2].map(|body| Real::from(body.get_inverse_mass_unchecked()));
    let total_inv_mass = inv_m1 + inv_m2;
    if total_inv_mass != 0.0 { (inv_m1 * position1 + inv_m2 * position2) / total_inv_mass } else { position1 }
}
