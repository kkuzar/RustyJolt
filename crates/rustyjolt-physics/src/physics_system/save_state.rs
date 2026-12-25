// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::bits::invalid;
use crate::*;
use rustyjolt_stream::*;
use std::io::Result;

impl PhysicsSystem {
    /// Saves the state of the simulation, to return to it later in the same world. No update runs until it ends.
    pub fn save_state(
        &self,
        stream: &mut StateRecorder,
        state: EStateRecorderState,
        filter: Option<&dyn StateRecorderFilter>,
    ) -> Result<()> {
        profile!("PhysicsSystem::SaveState");
        let shared = &self.shared;
        let context = shared.bodies.lock_context();
        let _update = self.lock_update("PhysicsSystem::save_state");
        state.0.save_binary_state(stream)?;
        let has = |part| (state & part).0 != 0;
        if has(EStateRecorderState::GLOBAL) {
            let options = self.options();
            options.previous_step_delta_time.save_binary_state(stream)?;
            options.gravity.save_binary_state(stream)?;
        }
        if has(EStateRecorderState::BODIES) {
            let bodies = shared.bodies.lock_all_bodies();
            let _step_scope = context.enter_step(); // The filter must not lock
            shared.bodies.save_state(bodies.bodies(), stream, filter)?;
        }
        if has(EStateRecorderState::CONTACTS) {
            let _step_scope = context.enter_step();
            shared.contacts.save_state(stream, filter)?;
        }
        if has(EStateRecorderState::CONSTRAINTS) {
            shared.constraints.save_state(stream, filter)?;
        }
        Ok(())
    }

    /// Restores what [`save_state`](Self::save_state) saved. Bodies and constraints must be the same. After an error
    /// the world is partly restored.
    ///
    /// The values are not checked, as in C++: a debug assertion can stop on a damaged number. Check data from
    /// strangers yourself.
    pub fn restore_state(&self, stream: &mut StateRecorder, filter: Option<&dyn StateRecorderFilter>) -> Result<()> {
        profile!("PhysicsSystem::RestoreState");
        let shared = &self.shared;
        let context = shared.bodies.lock_context();
        let _update = self.lock_update("PhysicsSystem::restore_state");
        // The current values are for the validation, which needs all parts
        let mut state = EStateRecorderState::ALL;
        state.0.restore_binary_state(&mut StreamIn::without_factory(stream))?;
        let has = |part| (state & part).0 != 0;
        if has(EStateRecorderState::GLOBAL) {
            let (mut delta_time, mut gravity) = {
                let options = self.options();
                (options.previous_step_delta_time, options.gravity)
            };
            delta_time.restore_binary_state(&mut StreamIn::without_factory(stream))?;
            gravity.restore_binary_state(&mut StreamIn::without_factory(stream))?;
            self.change_options(|options| {
                options.previous_step_delta_time = delta_time;
                options.gravity = gravity;
            });
        }
        if has(EStateRecorderState::BODIES) {
            let mut bodies = shared.bodies.lock_all_bodies();
            let result = shared.bodies.restore_state(&mut bodies, stream);
            // Also after an error, because some bodies have moved
            if stream.is_last_part || result.is_err() {
                let mut ids = shared.bodies_in_broad_phase(bodies.bodies());
                shared.broad_phase.notify_bodies_aabb_changed(&mut ids, true);
            }
            result?;
        }
        if has(EStateRecorderState::CONTACTS) {
            let _step_scope = context.enter_step();
            shared.contacts.restore_state(stream, filter)?;
        }
        if has(EStateRecorderState::CONSTRAINTS) {
            shared.constraints.restore_state(stream)?;
        }
        Ok(())
    }

    /// Saves one body. `Err` when it does not exist.
    pub fn save_body_state(&self, id: BodyID, stream: &mut StateRecorder) -> Result<()> {
        self.shared.bodies.lock_context().check("PhysicsSystem::save_body_state");
        let lock = self.get_body_lock_interface().read(id).ok_or_else(|| invalid(NO_BODY))?;
        self.shared.bodies.save_body_state(lock.body(), stream)
    }

    /// Restores one body, also in the broad phase.
    pub fn restore_body_state(&self, id: BodyID, stream: &mut StateRecorder) -> Result<()> {
        self.shared.bodies.lock_context().check("PhysicsSystem::restore_body_state");
        let mut lock = self.get_body_lock_interface().write(id).ok_or_else(|| invalid(NO_BODY))?;
        let mut body = lock.body();
        let result = self.shared.bodies.restore_body_state(&mut body, stream);
        if body.as_ref().is_in_broad_phase() {
            self.shared.broad_phase.notify_bodies_aabb_changed(&mut [id], true);
        }
        result
    }
}

const NO_BODY: &str = "The body does not exist";
