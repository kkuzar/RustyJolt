// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2025 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `CharacterVirtualScene`: 100 virtual characters that walk over a terrain with stairs, pillars and boxes.

use super::{MOVING, NON_MOVING, SceneFile, Start, World, box_shape, grid_mesh, shape, system};
use rustyjolt_core::{HASH_SEED, Hash, hash_combine};
use rustyjolt_geometry::Plane;
use rustyjolt_math::{Quat, RVec3, Real, Vec3};
use rustyjolt_physics::*;
use std::sync::{Arc, Mutex};

const NUM_CHARACTERS_X: u32 = 10;
const NUM_CHARACTERS_Y: u32 = 10;

/// The hash of all contact callbacks.
#[derive(Default)]
struct Listener(Mutex<u64>);

impl Listener {
    fn add(&self, kind: i32, character: &CharacterVirtual, f: impl FnOnce(&mut u64)) {
        let mut hash = self.0.lock().unwrap();
        hash_combine(&mut hash, &kind);
        hash_combine(&mut hash, &character.get_id());
        f(&mut hash);
    }

    fn contact(&self, kind: i32, character: &CharacterVirtual, contact: &CharacterContact, other: &dyn Hash) {
        self.add(kind, character, |hash| {
            hash_combine(hash, other);
            hash_combine(hash, &contact.key.sub_shape_id_b.get_value());
            hash_combine(hash, &contact.position);
            hash_combine(hash, &contact.contact_normal);
        });
    }
}

impl CharacterContactListener for Listener {
    fn on_contact_added(&self, ch: &CharacterVirtual, c: &CharacterContact, _: &mut CharacterContactSettings) {
        self.contact(1, ch, c, &c.key.body_b);
    }

    fn on_contact_persisted(&self, ch: &CharacterVirtual, c: &CharacterContact, _: &mut CharacterContactSettings) {
        self.contact(2, ch, c, &c.key.body_b);
    }

    fn on_contact_removed(&self, ch: &CharacterVirtual, body: BodyID, sub_shape: SubShapeID) {
        self.add(3, ch, |hash| {
            hash_combine(hash, &body);
            hash_combine(hash, &sub_shape.get_value());
        });
    }

    fn on_character_contact_added(
        &self,
        ch: &CharacterVirtual,
        c: &CharacterContact,
        _: &mut CharacterContactSettings,
    ) {
        self.contact(4, ch, c, &c.key.character_id_b);
    }

    fn on_character_contact_persisted(
        &self,
        ch: &CharacterVirtual,
        c: &CharacterContact,
        _: &mut CharacterContactSettings,
    ) {
        self.contact(5, ch, c, &c.key.character_id_b);
    }

    fn on_character_contact_removed(&self, ch: &CharacterVirtual, other: CharacterID, sub_shape: SubShapeID) {
        self.add(6, ch, |hash| {
            hash_combine(hash, &other);
            hash_combine(hash, &sub_shape.get_value());
        });
    }
}

/// The characters of a world (`UpdateTest` and `UpdateHash`).
pub struct Characters {
    characters: Vec<CharacterVirtual>,
    listener: Arc<Listener>,
    time: f32,
}

impl Characters {
    pub fn update(&mut self, system: &PhysicsSystem, delta_time: f32) {
        // Change direction every 2 seconds
        self.time += delta_time;
        let first = (self.time / 2.0) as u64 * u64::from(NUM_CHARACTERS_X) * u64::from(NUM_CHARACTERS_Y);

        let broad_phase_layer = system.get_default_broad_phase_layer_filter(MOVING);
        let object_layer = system.get_default_layer_filter(MOVING);
        let filters = CharacterFilters {
            broad_phase_layer: &broad_phase_layer,
            object_layer: &object_layer,
            ..Default::default()
        };
        let gravity = system.get_gravity();
        for (count, character) in (first..).zip(&mut self.characters) {
            // The new vertical velocity: zero on the ground and not moving away from it
            let mut velocity = if character.get_ground_state() == EGroundState::OnGround
                && character.get_linear_velocity().get_y() < 0.1
            {
                Vec3::zero()
            } else {
                character.get_linear_velocity() * Vec3::new(0.0, 1.0, 0.0)
            };
            velocity += gravity * delta_time;

            // Deterministic random input
            let hash = count.get_hash();
            let (x, y, speed) = (hash % 10, (hash / 10) % 10, (hash / 100) % 10);
            let target = RVec3::new(4.0 * x as Real - 20.0, 5.0, 4.0 * y as Real - 20.0);
            #[allow(clippy::useless_conversion)] // RVec3 is Vec3 in single precision
            let to_target = Vec3::from(target - character.get_position());
            let mut direction = to_target.normalized_or(Vec3::zero());
            direction.set_y(0.0);
            velocity += (5.0 + 0.5 * speed as f32) * direction;
            character.set_linear_velocity(velocity);

            let settings = ExtendedUpdateSettings::default();
            character.extended_update(system, delta_time, gravity, &settings, &filters);
        }
    }

    pub fn update_hash(&self, hash: &mut u64) {
        hash_combine(hash, &*self.listener.0.lock().unwrap());
        self.characters.iter().for_each(|character| hash_combine(hash, &character.get_position()));
    }
}

pub fn load() -> Start {
    const HEIGHT_STANDING: f32 = 1.35;
    const RADIUS_STANDING: f32 = 0.3;
    const INNER_SHAPE_FRACTION: f32 = 0.9;
    const STAIRS_STEP_HEIGHT: f32 = 0.3;

    let mut world = Vec::new();
    let add = |world: &mut Vec<_>, shape: Shape, position, motion_type| {
        let layer = if motion_type == EMotionType::Static { NON_MOVING } else { MOVING };
        world.push(BodyCreationSettings::new(shape, position, Quat::identity(), motion_type, layer));
    };

    let (mesh, center) = grid_mesh(100, 0.5, 20.0, |sin, cos| 2.0 * (sin * cos));
    let position = RVec3::new(-center as Real, 0.0, -center as Real);
    add(&mut world, shape(&mesh), position, EMotionType::Static);

    // Pyramid stairs
    for i in 0..10 {
        let width = 4.0 - 0.4 * i as f32;
        let position = RVec3::new(-4.0, -1.0 + (i as f32 * STAIRS_STEP_HEIGHT) as Real, 0.0);
        add(&mut world, box_shape(width, 0.5 * STAIRS_STEP_HEIGHT, width), position, EMotionType::Static);
    }

    // A wall of pillars
    let wall = shape(&BoxShapeSettings::new(Vec3::new(0.1, 2.5, 0.1), 0.0, None));
    for z in 0..10 {
        add(&mut world, wall.clone(), RVec3::new(2.0, 1.0, 2.0 + 0.2 * z as Real), EMotionType::Static);
    }

    // Dynamic boxes
    let cube = box_shape(0.25, 0.25, 0.25);
    for x in 0..10 {
        for z in 0..10 {
            let position = RVec3::new(4.0 * x as Real - 20.0, 5.0, 4.0 * z as Real - 20.0);
            add(&mut world, cube.clone(), position, EMotionType::Dynamic);
        }
    }
    for settings in world.iter_mut().filter(|settings| settings.motion_type == EMotionType::Dynamic) {
        settings.override_mass_properties = EOverrideMassProperties::CalculateInertia;
        settings.mass_properties_override.mass = 1.0;
    }

    Box::new(move |quality| {
        let system = system();
        let interface = system.get_body_interface();
        for settings in &world {
            let mut settings = settings.clone();
            let mut activation = EActivation::DontActivate;
            if settings.motion_type == EMotionType::Dynamic {
                (settings.motion_quality, activation) = (quality, EActivation::Activate);
            }
            interface.create_and_add_body(&settings, activation).expect("the scene fits in the world");
        }

        CharacterID::set_next_character_id(1);
        let offset = Vec3::new(0.0, 0.5 * HEIGHT_STANDING + RADIUS_STANDING, 0.0);
        let capsule = |half_height, radius| {
            let capsule = shape(&CapsuleShapeSettings::new(half_height, radius, None));
            shape(&RotatedTranslatedShapeSettings::new(offset, Quat::identity(), capsule))
        };
        let standing = capsule(0.5 * HEIGHT_STANDING, RADIUS_STANDING);
        let inner = capsule(0.5 * INNER_SHAPE_FRACTION * HEIGHT_STANDING, INNER_SHAPE_FRACTION * RADIUS_STANDING);

        let listener = Arc::new(Listener(Mutex::new(HASH_SEED)));
        let others = Arc::new(CharacterVsCharacterCollisionSimple::default());
        let mut characters = Vec::new();
        for y in 0..NUM_CHARACTERS_Y {
            for x in 0..NUM_CHARACTERS_X {
                let mut settings = CharacterVirtualSettings::default();
                settings.base.shape = Some(standing.clone());
                // Contacts that touch the lower sphere of the capsule support the character
                settings.base.supporting_volume = Plane::new(Vec3::axis_y(), -RADIUS_STANDING);
                settings.inner_body_shape = Some(inner.clone());
                settings.inner_body_layer = MOVING;
                let position = RVec3::new(4.0 * x as Real - 20.0, 2.0, 4.0 * y as Real - 20.0);
                let mut character = CharacterVirtual::new(&settings, position, Quat::identity(), 0, &system)
                    .expect("the inner body fits in the world");
                character.set_character_vs_character_collision(Some(others.clone()));
                character.set_listener(Some(listener.clone()));
                others.add(character.get_handle().clone());
                characters.push(character);
            }
        }
        World {
            scene: SceneFile::new(system),
            characters: Some(Characters { characters, listener: listener.clone(), time: 0.0 }),
        }
    })
}
