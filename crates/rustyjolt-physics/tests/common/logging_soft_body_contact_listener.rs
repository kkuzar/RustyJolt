// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The listener of the scenes with `soft_listener`, which logs as `CallbackLog` in `Trace.cpp`.

use super::{CallbackLog, push_vec3};
use rustyjolt_physics::soft_body::*;
use rustyjolt_physics::*;
use std::sync::Arc;

pub struct LoggingSoftBodyContactListener {
    pub log: Arc<CallbackLog>,
    /// Soft body, other body and the mode.
    pub modes: Vec<(BodyID, BodyID, u32)>,
}

impl SoftBodyContactListener for LoggingSoftBodyContactListener {
    fn on_soft_body_contact_validate(
        &self,
        _: Option<StepContext>,
        soft_body: BodyRef,
        other_body: BodyRef,
        s: &mut SoftBodyContactSettings,
    ) -> SoftBodyValidateResult {
        let ids = (soft_body.get_id(), other_body.get_id());
        self.log.add(vec![7, ids.0.get_index_and_sequence_number(), ids.1.get_index_and_sequence_number()]);
        // The cases of `SoftBodyContactListenerTest`
        let mode = self.modes.iter().find(|(a, b, _)| (*a, *b) == ids).map_or(0, |&(_, _, mode)| mode);
        match mode {
            1 => (s.inv_mass_scale2, s.inv_inertia_scale2) = (0.1, 0.1),
            2 => s.inv_mass_scale1 = 0.1,
            3 => (s.inv_mass_scale2, s.inv_inertia_scale2) = (0.0, 0.0),
            4 | 8 => s.inv_mass_scale1 = 0.0,
            5 | 9 => s.is_sensor = true,
            0 | 7 => {}
            _ => return SoftBodyValidateResult::RejectContact,
        }
        SoftBodyValidateResult::AcceptContact
    }

    fn on_soft_body_contact_added(&self, _: Option<StepContext>, soft_body: BodyRef, manifold: &SoftBodyManifold) {
        let mut o = vec![8, soft_body.get_id().get_index_and_sequence_number()];
        for (i, vertex) in (0..).zip(manifold.get_vertices()) {
            if manifold.has_contact(vertex) {
                o.extend([i, manifold.get_contact_body_id(vertex).get_index_and_sequence_number()]);
                push_vec3(&mut o, manifold.get_local_contact_point(vertex));
                push_vec3(&mut o, manifold.get_contact_normal(vertex));
            }
        }
        let sensors = 0..manifold.get_num_sensor_contacts();
        o.extend(sensors.map(|i| manifold.get_sensor_contact_body_id(i).get_index_and_sequence_number()));
        self.log.add(o);
    }
}
