// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::ListenerContactValue;
use crate::*;
use rustyjolt_math::Vec3;
use std::panic::{AssertUnwindSafe, catch_unwind, resume_unwind};

impl CharacterVirtual {
    /// Asks the listener if the character can touch this.
    #[doc(hidden)]
    pub fn validate_contact(&self, contact: &CharacterContact) -> bool {
        let Some(listener) = &self.listener else { return true };
        if contact.character_b.is_some() {
            listener.on_character_contact_validate(self, contact)
        } else {
            listener.on_contact_validate(self, contact)
        }
    }

    /// Calls "added" or "persisted", or gives the settings of the call before.
    #[doc(hidden)]
    pub fn contact_added(&mut self, contact: &CharacterContact, settings: &mut CharacterContactSettings) {
        let Some(listener) = &self.listener else { return };
        if let Some(value) = self.listener_contacts.find_mut(&contact.key) {
            value.count += 1;
            // At most 1 "persisted" for a contact
            if value.count > 1 {
                *settings = value.settings;
                return;
            }
            if contact.character_b.is_some() {
                listener.on_character_contact_persisted(self, contact, settings);
            } else {
                listener.on_contact_persisted(self, contact, settings);
            }
            if let Some(value) = self.listener_contacts.find_mut(&contact.key) {
                value.settings = *settings;
            }
        } else {
            if contact.character_b.is_some() {
                listener.on_character_contact_added(self, contact, settings);
            } else {
                listener.on_contact_added(self, contact, settings);
            }
            // With a count of 0, so the next call is "persisted", as in C++
            self.listener_contacts.try_emplace(contact.key, ListenerContactValue { settings: *settings, count: 0 });
        }
    }

    /// From here to [`finish_tracking_contact_changes`](Self::finish_tracking_contact_changes) each contact gets one
    /// callback. The calls can be nested.
    pub fn start_tracking_contact_changes(&mut self) {
        self.tracking_contact_changes += 1;
        if self.tracking_contact_changes > 1 || self.listener.is_none() {
            return;
        }
        // Marks all contacts as not seen
        self.listener_contacts.reserve(self.active_contacts.len());
        for c in self.active_contacts.iter().filter(|c| c.had_collision) {
            self.listener_contacts.try_emplace(c.key, ListenerContactValue::default());
        }
    }

    /// Runs `f` between start and finish. After a panic of a callback or a filter the tracking is as before the call,
    /// else no contact would get a callback any more.
    pub(super) fn tracked<R>(&mut self, f: impl FnOnce(&mut Self) -> R) -> R {
        let count = self.tracking_contact_changes;
        let result = catch_unwind(AssertUnwindSafe(|| {
            self.start_tracking_contact_changes();
            let result = f(self);
            self.finish_tracking_contact_changes();
            result
        }));
        result.unwrap_or_else(|panic| {
            self.tracking_contact_changes.clone_from(&count); // Not `=`: rustc 1.93 warns about it
            if count == 0 {
                self.listener_contacts.clear_and_keep_memory();
            }
            resume_unwind(panic)
        })
    }

    /// Calls "removed" for the contacts that are gone.
    pub fn finish_tracking_contact_changes(&mut self) {
        self.tracking_contact_changes -= 1;
        let count = self.tracking_contact_changes;
        debug_assert!(count >= 0, "finish without start");
        if count > 0 || self.listener.is_none() {
            return;
        }
        // The list of the listener can have contacts that are not active any more, for example after `update` and then
        // `walk_stairs`
        for (_, value) in self.listener_contacts.iter_mut() {
            value.count = 0;
        }
        for c in self.active_contacts.iter().filter(|c| c.had_collision) {
            // Missing when the listener was set after the start: C++ writes through `end()`
            if let Some(value) = self.listener_contacts.find_mut(&c.key) {
                value.count = 1;
            }
        }
        if let Some(listener) = &self.listener {
            for (c, _) in self.listener_contacts.iter().filter(|(_, value)| value.count == 0) {
                if c.character_id_b.is_invalid() {
                    listener.on_contact_removed(self, c.body_b, c.sub_shape_id_b);
                } else {
                    listener.on_character_contact_removed(self, c.character_id_b, c.sub_shape_id_b);
                }
            }
        }
        self.listener_contacts.clear_and_keep_memory();
    }

    /// The linear and angular velocity of a body as the listener wants the character to see it.
    #[doc(hidden)]
    pub fn get_adjusted_body_velocity(&self, body: BodyRef) -> (Vec3, Vec3) {
        // Both are 0 for a static body
        let (mut linear, mut angular) = (body.get_linear_velocity(), body.get_angular_velocity());
        if let Some(listener) = &self.listener {
            listener.on_adjust_body_velocity(self, body, &mut linear, &mut angular);
        }
        (linear, angular)
    }
}

/// The goldens cannot set the active contacts; `update` does that.
#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::{Arc, Mutex};

    #[derive(Default)]
    struct Removed(Mutex<Vec<BodyID>>);

    impl CharacterContactListener for Removed {
        fn on_contact_removed(&self, _: &CharacterVirtual, body: BodyID, _: SubShapeID) {
            self.0.lock().unwrap().push(body);
        }
    }

    fn contact(body: u32, had_collision: bool) -> CharacterContact {
        let key = ContactKey::body(BodyID::new(body), SubShapeID::default());
        CharacterContact { key, had_collision, ..Default::default() }
    }

    #[test]
    fn active_contacts_are_not_removed() {
        let system = PhysicsSystem::new(PhysicsSystemSettings {
            max_bodies: 1,
            num_body_mutexes: 0,
            max_body_pairs: 0,
            max_contact_constraints: 0,
            broad_phase_layer_interface: Arc::new(BroadPhaseLayerInterfaceTable::new(1, 1)),
            object_vs_broad_phase_layer_filter: Arc::new(()),
            object_layer_pair_filter: Arc::new(()),
        })
        .unwrap();
        let mut settings = CharacterVirtualSettings::default();
        settings.base.shape = Some(SphereShape::new(0.5, None).unwrap().into());
        let mut c = CharacterVirtual::new(&settings, Default::default(), Default::default(), 0, &system).unwrap();
        let removed = Arc::new(Removed::default());
        let take = || std::mem::take(&mut *removed.0.lock().unwrap());

        // A listener that is set after the start knows no contact. C++ writes through `end()` here
        c.active_contacts = vec![contact(1, true)];
        c.start_tracking_contact_changes();
        c.set_listener(Some(removed.clone()));
        c.finish_tracking_contact_changes();
        assert!(take().is_empty());

        // A contact with a collision stays, one that is gone or had none is removed, at the outer end
        c.active_contacts = vec![contact(1, true), contact(2, true), contact(3, false)];
        c.start_tracking_contact_changes();
        c.active_contacts.push(contact(4, true)); // A nested start takes nothing
        c.start_tracking_contact_changes();
        for body in 1..=3 {
            c.contact_added(&contact(body, true), &mut CharacterContactSettings::default());
        }
        c.active_contacts = vec![contact(2, true), contact(3, false)];
        c.finish_tracking_contact_changes();
        assert!(take().is_empty());
        c.finish_tracking_contact_changes();
        let mut gone = take();
        rustyjolt_core::quick_sort(&mut gone, |a, b| a < b);
        assert_eq!(gone, [BodyID::new(1), BodyID::new(3)]);

        // The start takes only the contacts with a collision
        c.active_contacts = vec![contact(1, false), contact(2, true)];
        c.start_tracking_contact_changes();
        c.active_contacts.clear();
        c.finish_tracking_contact_changes();
        assert_eq!(take(), [BodyID::new(2)]);
    }
}
