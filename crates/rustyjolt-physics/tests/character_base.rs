// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `CharacterID`. The counter is global, so only this test of this program takes IDs.

use rustyjolt_physics::CharacterID;

#[test]
fn character_ids() {
    CharacterID::set_next_character_id(u32::MAX - 1);
    assert_eq!(CharacterID::next_character_id(), CharacterID::new(u32::MAX - 1));
    // The invalid ID is skipped, and the counter starts again
    assert_eq!(CharacterID::next_character_id(), CharacterID::new(0));
    CharacterID::set_next_character_id(1);
    let [a, b] = [(); 2].map(|()| CharacterID::next_character_id());
    assert!(a < b && a.get_value() == 1 && !a.is_invalid());
    assert!(CharacterID::default().is_invalid() && b < CharacterID::INVALID);
}
