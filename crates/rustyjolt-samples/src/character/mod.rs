// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The samples of the menu "Character".

mod character_base_test;
mod character_gathering_test;
mod character_planet_test;
mod character_space_ship_test;
mod character_test;
mod character_virtual_test;

use crate::registry::{Entry, Port};

pub(crate) const SAMPLES: &[Entry] = &[
    Entry::new(
        "CharacterTest",
        "Character",
        Port::Equal(|| Box::<character_test::CharacterTest>::default()),
        "Shows the Character class. Move around with the arrow keys, Shift for crouch and Ctrl for jump.\nNote that most games should use CharacterVirtual instead of the Character class.",
    ),
    Entry::new(
        "CharacterVirtualTest",
        "Character Virtual",
        Port::State(
            || Box::<character_virtual_test::CharacterVirtualTest>::default(),
            "it draws the shape of the character with `Shape::Draw`, which is not there yet",
        ),
        "Shows the CharacterVirtual class. Move around with the arrow keys, Shift for crouch and Ctrl for jump.",
    ),
    Entry::new(
        "CharacterSpaceShipTest",
        "Character Virtual vs Space Ship",
        Port::State(
            || Box::<character_space_ship_test::CharacterSpaceShipTest>::default(),
            "it draws the shape of the character with `Shape::Draw`, which is not there yet",
        ),
        "Demonstrates how a character may walk around a fast moving/accelerating sci-fi space ship that is equipped with inertial dampeners.\nNote that this is 'game physics' and not real physics, inertial dampeners only exist in the movies.\nYou can walk off the ship and remain attached to the ship. A proper implementation would detect this and detach the character.",
    ),
    Entry::new(
        "CharacterPlanetTest",
        "Character Virtual vs Planet",
        Port::State(
            || Box::<character_planet_test::CharacterPlanetTest>::default(),
            "it draws the shape of the character with `Shape::Draw`, which is not there yet",
        ),
        "Demonstrates how to do custom gravity to simulate a character walking on a planet.",
    ),
    Entry::new(
        "CharacterGatheringTest",
        "Character Gathering",
        Port::Equal(|| Box::<character_gathering_test::CharacterGatheringTest>::default()),
        "Creates a lot of Characters that will start moving towards the origin as a stress test",
    ),
];
