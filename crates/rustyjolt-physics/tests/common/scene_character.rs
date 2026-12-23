// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The scene commands of `Character`, as `oracle/src/SceneCharacter.h`.

use super::{Line, MOVING, SceneGroup, shape_settings};
use rustyjolt_core::hash_bytes;
use rustyjolt_geometry::Plane;
use rustyjolt_math::Vec3;
use rustyjolt_physics::*;

struct Walker {
    character: Character,
    separation: f32,
    /// The velocity along X and Z that it wants.
    walk: Option<[f32; 2]>,
}

#[derive(Default)]
pub struct Group(Vec<Walker>);

impl SceneGroup for Group {
    fn execute(&mut self, command: &str, system: &PhysicsSystem, bodies: &mut Vec<BodyID>, line: &mut Line) -> bool {
        match command {
            "character" => self.add(system, bodies, line),
            "character_velocity" | "character_walk" | "character_shape" => {
                let walker = &mut self.0[line.get::<usize>()];
                match command {
                    "character_velocity" => walker.character.set_linear_velocity(system, line.vec3()),
                    "character_walk" => walker.walk = Some([line.get(), line.get()]),
                    _ => {
                        let max_penetration = line.get();
                        let shape = shape_settings(line).create().unwrap();
                        walker.character.set_shape(system, shape, max_penetration);
                    }
                }
            }
            _ => return false,
        }
        true
    }

    fn before_update(&mut self, system: &PhysicsSystem, _delta_time: f32) {
        for walker in &self.0 {
            let c = &walker.character;
            if let Some([x, z]) = walker.walk
                && c.is_supported()
            {
                let (velocity, ground) = (c.get_linear_velocity(system), c.get_ground_velocity());
                c.set_linear_velocity(system, Vec3::new(x + ground[0], velocity[1], z + ground[2]));
            }
        }
    }

    fn after_update(&mut self, system: &PhysicsSystem) {
        self.0.iter_mut().for_each(|walker| walker.character.post_simulation(system, walker.separation));
    }

    fn hash(&self, mut hash: u64) -> u64 {
        for Walker { character, .. } in &self.0 {
            let mut state = StateRecorder::default();
            character.base().save_state(&mut state).unwrap();
            hash = hash_bytes(state.get_data(), hash);
            hash = hash_bytes(&character.get_ground_user_data().to_le_bytes(), hash);
        }
        hash
    }
}

impl Group {
    fn add(&mut self, system: &PhysicsSystem, bodies: &mut Vec<BodyID>, line: &mut Line) {
        let shape = shape_settings(line).create().unwrap();
        let position = line.rvec3();
        let mut rotation = rustyjolt_math::Quat::identity();
        let mut settings = CharacterSettings { layer: MOVING, ..Default::default() };
        settings.base.shape = Some(shape);
        let mut separation = 0.05;
        while let Some(word) = line.0.next() {
            match word.as_str() {
                "rotation" => rotation = line.quat(),
                "slope" => settings.base.max_slope_angle = line.get(),
                "supporting" => settings.base.supporting_volume = Plane::new(line.vec3(), line.get()),
                "enhanced" => settings.base.enhanced_internal_edge_removal = true,
                "mass" => settings.mass = line.get(),
                "friction" => settings.friction = line.get(),
                "gravity_factor" => settings.gravity_factor = line.get(),
                "separation" => separation = line.get(),
                _ => panic!("unknown option {word}"),
            }
        }
        let character = Character::new(&settings, position, rotation, bodies.len() as u64, system).unwrap();
        character.add_to_physics_system(system, EActivation::Activate).unwrap();
        bodies.push(character.get_body_id());
        self.0.push(Walker { character, separation, walk: None });
    }
}
