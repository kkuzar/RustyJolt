// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `LoggingCharacterContactListener`.

use rustyjolt_physics::*;
use std::sync::Mutex;

/// Contact callback type.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EType {
    ValidateBody,
    ValidateCharacter,
    AddBody,
    PersistBody,
    RemoveBody,
    AddCharacter,
    PersistCharacter,
    RemoveCharacter,
}

/// Entry written when a contact callback happens.
#[derive(Clone, Copy, Debug)]
struct LogEntry {
    event: EType,
    character: CharacterID,
    body2: BodyID,
}

/// Logs the calls made to it. C++ can also search for characters and sub shapes, which no test does.
#[derive(Default)]
pub struct LoggingCharacterContactListener {
    log: Mutex<Vec<LogEntry>>,
}

impl LoggingCharacterContactListener {
    fn add(&self, event: EType, character: &CharacterVirtual, body2: BodyID) {
        self.log.lock().unwrap().push(LogEntry { event, character: character.get_id(), body2 });
    }

    pub fn clear(&self) {
        self.log.lock().unwrap().clear();
    }

    pub fn get_entry_count(&self) -> usize {
        self.log.lock().unwrap().len()
    }

    /// If there is an event of this type with this character and body.
    pub fn contains(&self, event: EType, character: CharacterID, body2: BodyID) -> bool {
        let log = self.log.lock().unwrap();
        log.iter().any(|e| e.event == event && e.character == character && e.body2 == body2)
    }
}

impl CharacterContactListener for LoggingCharacterContactListener {
    fn on_contact_validate(&self, character: &CharacterVirtual, contact: &CharacterContact) -> bool {
        self.add(EType::ValidateBody, character, contact.key.body_b);
        true
    }

    fn on_character_contact_validate(&self, character: &CharacterVirtual, _: &CharacterContact) -> bool {
        self.add(EType::ValidateCharacter, character, BodyID::INVALID);
        true
    }

    fn on_contact_added(&self, character: &CharacterVirtual, c: &CharacterContact, _: &mut CharacterContactSettings) {
        self.add(EType::AddBody, character, c.key.body_b);
    }

    fn on_contact_persisted(
        &self,
        character: &CharacterVirtual,
        c: &CharacterContact,
        _: &mut CharacterContactSettings,
    ) {
        self.add(EType::PersistBody, character, c.key.body_b);
    }

    fn on_contact_removed(&self, character: &CharacterVirtual, body2: BodyID, _: SubShapeID) {
        self.add(EType::RemoveBody, character, body2);
    }

    fn on_character_contact_added(
        &self,
        character: &CharacterVirtual,
        _: &CharacterContact,
        _: &mut CharacterContactSettings,
    ) {
        self.add(EType::AddCharacter, character, BodyID::INVALID);
    }

    fn on_character_contact_persisted(
        &self,
        character: &CharacterVirtual,
        _: &CharacterContact,
        _: &mut CharacterContactSettings,
    ) {
        self.add(EType::PersistCharacter, character, BodyID::INVALID);
    }

    fn on_character_contact_removed(&self, character: &CharacterVirtual, _: CharacterID, _: SubShapeID) {
        self.add(EType::RemoveCharacter, character, BodyID::INVALID);
    }
}
