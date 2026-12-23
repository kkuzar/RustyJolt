// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The scene commands of `CharacterVirtual`, as `oracle/src/SceneCharacterVirtual.h`.
//!
//! - `character_virtual id x y z shape options`: a character, `id` is its `CharacterID` and the next commands name it by
//!   its number from 0. Options: `rotation q`, `up v`, `shape_offset v`, `padding f`, `mass f`, `strength f`, `inner`
//!   (an inner body with the same shape), `max_hits n`, `hit_reduction f`, `recovery f`, `max_slope radians`,
//!   `volume constant`, `ignore_back_faces`, `edge_removal`, `predictive f`, `tolerance f`, `min_time f`,
//!   `iterations collision constraint`, `alone` (not in the list of characters).
//! - `cv_velocity i x y z`: the desired velocity from now on. `cv_jump i speed`: once.
//! - `cv_update i step_down step_up min_step_forward forward_test step_down_extra`: the settings, along up.
//! - `cv_listener i bits`: 1 adds the z axis to velocities of bodies with an even number, 2 rejects bodies and characters
//!   with number % 5 == 3, 4 stops pushes by parity, 8 does not slide when there is no velocity.
//! - `cv_shape i max_penetration shape`, `cv_position i x y z`, `cv_rotation i q`, `cv_refresh i`, `cv_remove i`
//! - `cv_save i`, `cv_restore i`
//!
//! After each physics step the characters update in order, as `Character::Step` of the C++ tests.

use super::{Line, MOVING, SceneGroup, push, push_rvec3, push_vec3, shape_settings};
use rustyjolt_core::hash_bytes;
use rustyjolt_geometry::Plane;
use rustyjolt_math::{Quat, RVec3, Vec3};
use rustyjolt_physics::*;
use rustyjolt_stream::BinaryState;
use std::sync::atomic::{AtomicU32, Ordering::Relaxed};
use std::sync::{Arc, Mutex};

/// The words of all callbacks since the last hash, and the options of one character.
#[derive(Default)]
struct Listener {
    log: Arc<Mutex<Vec<u32>>>,
    bits: AtomicU32,
}

impl Listener {
    fn add(&self, kind: u32, character: &CharacterVirtual, words: impl IntoIterator<Item = u32>) {
        let mut log = self.log.lock().unwrap();
        log.extend([kind, character.get_id().get_value()]);
        log.extend(words);
    }

    fn has(&self, bit: u32) -> bool {
        self.bits.load(Relaxed) & bit != 0
    }

    fn contact(&self, kind: u32, character: &CharacterVirtual, c: &CharacterContact) {
        let mut o = key(&c.key);
        push_rvec3(&mut o, c.position);
        for v in [c.linear_velocity, c.contact_normal, c.surface_normal] {
            push_vec3(&mut o, v);
        }
        push(&mut o, c.distance);
        push(&mut o, c.fraction);
        o.extend([c.motion_type_b as u32, c.is_sensor_b.into(), c.is_back_facing_contact.into(), c.user_data as u32]);
        self.add(kind, character, o);
    }

    fn validate(&self, kind: u32, character: &CharacterVirtual, c: &CharacterContact) -> bool {
        self.contact(kind, character, c);
        !(self.has(2) && c.user_data % 5 == 3)
    }

    fn added(&self, kind: u32, ch: &CharacterVirtual, c: &CharacterContact, s: &mut CharacterContactSettings) {
        if self.has(4) {
            s.can_push_character = c.user_data % 2 == 0;
            s.can_receive_impulses = c.user_data % 3 != 0;
        }
        self.contact(kind, ch, c);
    }

    #[allow(clippy::too_many_arguments)]
    fn solve(
        &self,
        kind: u32,
        character: &CharacterVirtual,
        other: u32,
        sub_shape: SubShapeID,
        position: RVec3,
        vectors: [Vec3; 3],
        new_velocity: &mut Vec3,
    ) {
        let [normal, contact_velocity, velocity] = vectors;
        if self.has(8)
            && velocity.is_near_zero(1.0)
            && contact_velocity.is_near_zero(1.0e-12)
            && !character.is_slope_too_steep(normal)
        {
            *new_velocity = Vec3::zero();
        }
        let mut o = vec![other, sub_shape.get_value()];
        push_rvec3(&mut o, position);
        for v in [normal, contact_velocity, velocity, *new_velocity] {
            push_vec3(&mut o, v);
        }
        self.add(kind, character, o);
    }
}

fn key(key: &ContactKey) -> Vec<u32> {
    let body = key.body_b.get_index_and_sequence_number();
    vec![body, key.character_id_b.get_value(), key.sub_shape_id_b.get_value()]
}

impl CharacterContactListener for Listener {
    fn on_adjust_body_velocity(&self, ch: &CharacterVirtual, body: BodyRef, linear: &mut Vec3, angular: &mut Vec3) {
        if self.has(1) && body.get_user_data() % 2 == 0 {
            *linear += Vec3::axis_z();
        }
        let mut o = vec![body.get_id().get_index_and_sequence_number()];
        push_vec3(&mut o, *linear);
        push_vec3(&mut o, *angular);
        self.add(1, ch, o);
    }

    fn on_contact_validate(&self, ch: &CharacterVirtual, c: &CharacterContact) -> bool {
        self.validate(2, ch, c)
    }

    fn on_character_contact_validate(&self, ch: &CharacterVirtual, c: &CharacterContact) -> bool {
        self.validate(3, ch, c)
    }

    fn on_contact_added(&self, ch: &CharacterVirtual, c: &CharacterContact, s: &mut CharacterContactSettings) {
        self.added(4, ch, c, s);
    }

    fn on_contact_persisted(&self, ch: &CharacterVirtual, c: &CharacterContact, s: &mut CharacterContactSettings) {
        self.added(5, ch, c, s);
    }

    fn on_contact_removed(&self, ch: &CharacterVirtual, body: BodyID, sub_shape: SubShapeID) {
        self.add(6, ch, [body.get_index_and_sequence_number(), sub_shape.get_value()]);
    }

    fn on_character_contact_added(
        &self,
        ch: &CharacterVirtual,
        c: &CharacterContact,
        s: &mut CharacterContactSettings,
    ) {
        self.added(7, ch, c, s);
    }

    fn on_character_contact_persisted(
        &self,
        ch: &CharacterVirtual,
        c: &CharacterContact,
        s: &mut CharacterContactSettings,
    ) {
        self.added(8, ch, c, s);
    }

    fn on_character_contact_removed(&self, ch: &CharacterVirtual, other: CharacterID, sub_shape: SubShapeID) {
        self.add(9, ch, [other.get_value(), sub_shape.get_value()]);
    }

    fn on_contact_solve(
        &self,
        character: &CharacterVirtual,
        body: BodyID,
        sub_shape: SubShapeID,
        position: RVec3,
        normal: Vec3,
        contact_velocity: Vec3,
        _: &PhysicsMaterialRef,
        velocity: Vec3,
        new_velocity: &mut Vec3,
    ) {
        let body = body.get_index_and_sequence_number();
        let vectors = [normal, contact_velocity, velocity];
        self.solve(10, character, body, sub_shape, position, vectors, new_velocity);
    }

    fn on_character_contact_solve(
        &self,
        character: &CharacterVirtual,
        other: &Arc<CharacterHandle>,
        sub_shape: SubShapeID,
        position: RVec3,
        normal: Vec3,
        contact_velocity: Vec3,
        _: &PhysicsMaterialRef,
        velocity: Vec3,
        new_velocity: &mut Vec3,
    ) {
        let other = other.get_id().get_value();
        let vectors = [normal, contact_velocity, velocity];
        self.solve(11, character, other, sub_shape, position, vectors, new_velocity);
    }
}

struct Character {
    character: CharacterVirtual,
    listener: Arc<Listener>,
    settings: ExtendedUpdateSettings,
    velocity: Vec3,
    jump: f32,
    state: StateRecorder,
}

#[derive(Default)]
pub struct Group {
    /// `None` after `cv_remove`.
    characters: Vec<Option<Character>>,
    others: Arc<CharacterVsCharacterCollisionSimple>,
    log: Arc<Mutex<Vec<u32>>>,
    delta_time: f32,
}

/// Runs `f` with the default filters of a moving object.
fn with_filters<R>(system: &PhysicsSystem, f: impl FnOnce(&CharacterFilters) -> R) -> R {
    let broad_phase_layer = system.get_default_broad_phase_layer_filter(MOVING);
    let object_layer = system.get_default_layer_filter(MOVING);
    f(&CharacterFilters { broad_phase_layer: &broad_phase_layer, object_layer: &object_layer, ..Default::default() })
}

impl Group {
    fn add(&mut self, system: &PhysicsSystem, line: &mut Line) {
        let id = CharacterID::new(line.get());
        let position = line.rvec3();
        let shape = shape_settings(line).create().unwrap();
        let mut settings = CharacterVirtualSettings { id, ..Default::default() };
        settings.base.shape = Some(shape.clone());
        let mut rotation = Quat::identity();
        let mut alone = false;
        while let Some(word) = line.0.next() {
            match word.as_str() {
                "rotation" => rotation = line.quat(),
                "up" => settings.base.up = line.vec3(),
                "shape_offset" => settings.shape_offset = line.vec3(),
                "padding" => settings.character_padding = line.get(),
                "mass" => settings.mass = line.get(),
                "strength" => settings.max_strength = line.get(),
                "inner" => {
                    settings.inner_body_shape = Some(shape.clone());
                    settings.inner_body_layer = MOVING;
                }
                "max_hits" => settings.max_num_hits = line.get(),
                "hit_reduction" => settings.hit_reduction_cos_max_angle = line.get(),
                "recovery" => settings.penetration_recovery_speed = line.get(),
                "max_slope" => settings.base.max_slope_angle = line.get(),
                "volume" => settings.base.supporting_volume = Plane::new(settings.base.up, line.get()),
                "ignore_back_faces" => settings.back_face_mode = EBackFaceMode::IgnoreBackFaces,
                "edge_removal" => settings.base.enhanced_internal_edge_removal = true,
                "predictive" => settings.predictive_contact_distance = line.get(),
                "tolerance" => settings.collision_tolerance = line.get(),
                "min_time" => settings.min_time_remaining = line.get(),
                "iterations" => {
                    [settings.max_collision_iterations, settings.max_constraint_iterations] =
                        std::array::from_fn(|_| line.get());
                }
                "alone" => alone = true,
                _ => panic!("unknown option {word}"),
            }
        }
        let user_data = 1000 + u64::from(id.get_value());
        let mut character = CharacterVirtual::new(&settings, position, rotation, user_data, system).unwrap();
        let listener = Arc::new(Listener { log: self.log.clone(), ..Default::default() });
        character.set_listener(Some(listener.clone()));
        if !alone {
            self.others.add(character.get_handle().clone());
            character.set_character_vs_character_collision(Some(self.others.clone()));
        }
        self.characters.push(Some(Character {
            character,
            listener,
            settings: ExtendedUpdateSettings::default(),
            velocity: Vec3::zero(),
            jump: 0.0,
            state: StateRecorder::default(),
        }));
    }
}

impl SceneGroup for Group {
    fn execute(
        &mut self,
        command: &str,
        system: &PhysicsSystem,
        _bodies: &mut Vec<BodyID>,
        line: &mut Line,
    ) -> bool {
        if command == "character_virtual" {
            self.add(system, line);
            return true;
        }
        if !command.starts_with("cv_") {
            return false;
        }
        let slot = &mut self.characters[line.get::<usize>()];
        if command == "cv_remove" {
            let c = slot.take().unwrap();
            self.others.remove(c.character.get_handle());
            c.character.destroy(system);
            return true;
        }
        let c = slot.as_mut().unwrap();
        match command {
            "cv_velocity" => c.velocity = line.vec3(),
            "cv_jump" => c.jump = line.get(),
            "cv_listener" => c.listener.bits.store(line.get(), Relaxed),
            "cv_update" => {
                let up = c.character.get_up();
                c.settings.stick_to_floor_step_down = up * -line.get::<f32>();
                c.settings.walk_stairs_step_up = up * line.get::<f32>();
                c.settings.walk_stairs_min_step_forward = line.get();
                c.settings.walk_stairs_step_forward_test = line.get();
                c.settings.walk_stairs_step_down_extra = up * -line.get::<f32>();
            }
            "cv_shape" => {
                let max_penetration = line.get();
                let shape = shape_settings(line).create().unwrap();
                let changed =
                    with_filters(system, |f| c.character.set_shape(system, &shape, max_penetration, f));
                if changed {
                    c.character.set_inner_body_shape(system, &shape);
                }
                c.listener.add(12, &c.character, [changed.into()]);
            }
            "cv_position" => c.character.set_position(system, line.rvec3()),
            "cv_rotation" => c.character.set_rotation(system, line.quat()),
            "cv_refresh" => with_filters(system, |f| c.character.refresh_contacts(system, f)),
            "cv_save" => {
                c.state.clear();
                c.character.save_state(&mut c.state).unwrap();
            }
            "cv_restore" => {
                c.state.rewind();
                c.character.restore_state(&mut c.state).unwrap();
            }
            _ => panic!("unknown command {command}"),
        }
        true
    }

    fn before_update(&mut self, _system: &PhysicsSystem, delta_time: f32) {
        self.delta_time = delta_time;
    }

    fn after_update(&mut self, system: &PhysicsSystem) {
        let (delta_time, gravity) = (self.delta_time, system.get_gravity());
        for c in self.characters.iter_mut().flatten() {
            let character = &mut c.character;
            character.update_ground_velocity(system);
            let up = character.get_up();
            let current = character.get_linear_velocity();
            let ground = character.get_ground_velocity();
            let mut velocity = up * current.dot(up);
            if character.get_ground_state() == EGroundState::OnGround && current.dot(up) - ground.dot(up) < 0.1 {
                velocity = ground + up * c.jump;
                c.jump = 0.0;
            }
            velocity += gravity * delta_time;
            velocity += c.velocity;
            character.set_linear_velocity(velocity);
            with_filters(system, |f| character.extended_update(system, delta_time, gravity, &c.settings, f));
        }
    }

    fn hash(&self, mut hash: u64) -> u64 {
        for c in self.characters.iter().flatten() {
            let character = &c.character;
            let mut state = StateRecorder::default();
            character.save_state(&mut state).unwrap();
            // What `save_state` leaves out
            for contact in character.get_active_contacts() {
                contact.save_state(&mut state).unwrap();
                contact.user_data.save_binary_state(&mut state).unwrap();
            }
            character.get_ground_user_data().save_binary_state(&mut state).unwrap();
            hash = hash_bytes(state.get_data(), hash);
        }
        let log = std::mem::take(&mut *self.log.lock().unwrap());
        hash_bytes(&log.iter().flat_map(|word| word.to_le_bytes()).collect::<Vec<_>>(), hash)
    }
}
