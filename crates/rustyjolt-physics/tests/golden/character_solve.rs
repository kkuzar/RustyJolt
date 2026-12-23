// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Goldens of the solver and the ground of `CharacterVirtual`. `oracle/src/PhysCharacterSolve.cpp` explains the scripts.

use rustyjolt_core::{HASH_SEED, hash_bytes};
use rustyjolt_geometry::Plane;
use rustyjolt_math::*;
use rustyjolt_physics::*;
use rustyjolt_testkit::Golden;
use std::sync::{Arc, Mutex};

struct Script(u32);

impl Script {
    fn next(&mut self, max: u32) -> u32 {
        self.0 = self.0.wrapping_mul(1664525).wrapping_add(1013904223);
        (self.0 >> 8) % max
    }

    fn f(&mut self, min: f32, max: f32) -> f32 {
        min + (max - min) * (self.next(1 << 24) as f32 / 16777216.0)
    }

    fn v(&mut self, max: f32) -> Vec3 {
        let (x, y, z) = (self.f(-max, max), self.f(-max, max), self.f(-max, max));
        Vec3::new(x, y, z)
    }

    fn dir(&mut self) -> Vec3 {
        match self.next(6) {
            0 => Vec3::axis_x(),
            1 => Vec3::axis_y(),
            2 => Vec3::axis_z(),
            _ => {
                let v = self.v(1.0);
                if v.length_sq() > 0.01 { v.normalized() } else { -Vec3::axis_y() }
            }
        }
    }
}

#[derive(Default)]
struct Log(Vec<u32>);

impl Log {
    fn u(&mut self, v: u32) {
        self.0.push(v);
    }

    fn us<const N: usize>(&mut self, v: [u32; N]) {
        self.0.extend(v);
    }

    fn f(&mut self, v: f32) {
        self.u(if v.is_nan() { 0x7fc0_0000 } else { v.to_bits() });
    }

    fn v(&mut self, v: Vec3) {
        [v[0], v[1], v[2]].into_iter().for_each(|x| self.f(x));
    }

    fn r(&mut self, v: RVec3) {
        #[cfg(not(feature = "double-precision"))]
        self.v(v);
        #[cfg(feature = "double-precision")]
        [v[0], v[1], v[2]].into_iter().for_each(|x| {
            let bits = if x.is_nan() { 0x7ff8_0000_0000_0000 } else { x.to_bits() };
            self.us([bits as u32, (bits >> 32) as u32]);
        });
    }
}

fn material_index(material: &PhysicsMaterialRef) -> u32 {
    u32::from(!Arc::ptr_eq(material, default_physics_material()))
}

/// Records the calls and changes what it can.
struct Listener(Mutex<(Script, Log)>);

impl Listener {
    fn validate(&self, kind: u32, c: &CharacterContact) -> bool {
        let (s, log) = &mut *self.0.lock().unwrap();
        log.us([kind, c.key.body_b.get_index_and_sequence_number()]);
        log.us([c.key.character_id_b.get_value(), c.key.sub_shape_id_b.get_value()]);
        s.next(8) != 0
    }

    fn added(
        &self,
        kind: u32,
        character: &CharacterVirtual,
        c: &CharacterContact,
        settings: &mut CharacterContactSettings,
    ) {
        let (s, log) = &mut *self.0.lock().unwrap();
        log.us([kind, c.key.body_b.get_index_and_sequence_number()]);
        log.us([c.key.character_id_b.get_value(), c.key.sub_shape_id_b.get_value()]);
        log.r(character.get_position());
        log.u(character.get_active_contacts().len() as u32);
        log.us([settings.can_push_character.into(), settings.can_receive_impulses.into()]);
        settings.can_push_character = s.next(4) != 0;
        settings.can_receive_impulses = s.next(4) != 0;
    }

    fn solve(
        &self,
        ids: [u32; 3],
        position: RVec3,
        normal: Vec3,
        contact_velocity: Vec3,
        material: &PhysicsMaterialRef,
        velocity: Vec3,
        new_velocity: &mut Vec3,
    ) {
        let (s, log) = &mut *self.0.lock().unwrap();
        log.us(ids);
        log.r(position);
        log.v(normal);
        log.v(contact_velocity);
        log.u(material_index(material));
        log.v(velocity);
        log.v(*new_velocity);
        match s.next(8) {
            0 => *new_velocity *= 0.5,
            1 => *new_velocity += s.v(0.5),
            2 => *new_velocity = Vec3::zero(),
            _ => {}
        }
    }
}

impl CharacterContactListener for Listener {
    fn on_adjust_body_velocity(&self, _: &CharacterVirtual, body: BodyRef, linear: &mut Vec3, angular: &mut Vec3) {
        let (s, log) = &mut *self.0.lock().unwrap();
        log.us([1, body.get_id().get_index_and_sequence_number()]);
        log.v(*linear);
        log.v(*angular);
        if s.next(4) == 0 {
            *linear += s.v(1.0);
        }
        if s.next(4) == 0 {
            *angular += s.v(1.0);
        }
    }

    fn on_contact_validate(&self, _: &CharacterVirtual, contact: &CharacterContact) -> bool {
        self.validate(2, contact)
    }

    fn on_character_contact_validate(&self, _: &CharacterVirtual, contact: &CharacterContact) -> bool {
        self.validate(3, contact)
    }

    fn on_contact_added(&self, c: &CharacterVirtual, contact: &CharacterContact, s: &mut CharacterContactSettings) {
        self.added(4, c, contact, s);
    }

    fn on_contact_persisted(&self, c: &CharacterVirtual, contact: &CharacterContact, s: &mut CharacterContactSettings) {
        self.added(5, c, contact, s);
    }

    fn on_character_contact_added(
        &self,
        c: &CharacterVirtual,
        contact: &CharacterContact,
        s: &mut CharacterContactSettings,
    ) {
        self.added(6, c, contact, s);
    }

    fn on_character_contact_persisted(
        &self,
        c: &CharacterVirtual,
        contact: &CharacterContact,
        s: &mut CharacterContactSettings,
    ) {
        self.added(7, c, contact, s);
    }

    fn on_contact_removed(&self, _: &CharacterVirtual, body: BodyID, sub_shape: SubShapeID) {
        self.0.lock().unwrap().1.us([8, body.get_index_and_sequence_number(), sub_shape.get_value()]);
    }

    fn on_character_contact_removed(&self, _: &CharacterVirtual, id: CharacterID, sub_shape: SubShapeID) {
        self.0.lock().unwrap().1.us([9, id.get_value(), sub_shape.get_value()]);
    }

    fn on_contact_solve(
        &self,
        _: &CharacterVirtual,
        body: BodyID,
        sub_shape: SubShapeID,
        position: RVec3,
        normal: Vec3,
        contact_velocity: Vec3,
        material: &PhysicsMaterialRef,
        velocity: Vec3,
        new_velocity: &mut Vec3,
    ) {
        let ids = [10, body.get_index_and_sequence_number(), sub_shape.get_value()];
        self.solve(ids, position, normal, contact_velocity, material, velocity, new_velocity);
    }

    fn on_character_contact_solve(
        &self,
        _: &CharacterVirtual,
        other: &Arc<CharacterHandle>,
        sub_shape: SubShapeID,
        position: RVec3,
        normal: Vec3,
        contact_velocity: Vec3,
        material: &PhysicsMaterialRef,
        velocity: Vec3,
        new_velocity: &mut Vec3,
    ) {
        let ids = [11, other.get_id().get_value(), sub_shape.get_value()];
        self.solve(ids, position, normal, contact_velocity, material, velocity, new_velocity);
    }
}

/// 0 static, 1 active, 2 sleeping, 3 kinematic, 4 not added, 5 sensor or locked axes, 6 destroyed, 7 invalid.
const NUM_BODIES: u32 = 8;

struct World {
    s: Script,
    system: PhysicsSystem,
    offset: f32,
    bodies: Vec<BodyID>,
    positions: Vec<RVec3>,
    listener: Arc<Listener>,
    material: PhysicsMaterialRef,
    character: CharacterVirtual,
    other: CharacterVirtual,
    up: Vec3,
    max_constraint_iterations: u32,
    collision_tolerance: f32,
}

impl World {
    fn new(seed: u32) -> Self {
        let mut s = Script(seed);
        let system = PhysicsSystem::new(PhysicsSystemSettings {
            max_bodies: 16,
            num_body_mutexes: 0,
            max_body_pairs: 16,
            max_contact_constraints: 16,
            broad_phase_layer_interface: Arc::new(BroadPhaseLayerInterfaceTable::new(1, 1)),
            object_vs_broad_phase_layer_filter: Arc::new(()),
            object_layer_pair_filter: Arc::new(()),
        })
        .unwrap();
        let offset = if s.next(2) == 0 { 0.0 } else { 1000.0 };
        let interface = system.get_body_interface();
        let (mut bodies, mut positions) = (Vec::new(), Vec::new());
        for b in 0..NUM_BODIES - 1 {
            let half_extent = Vec3::replicate(0.5) + s.v(0.3);
            let position = RVec3::from(Vec3::replicate(offset)) + s.v(2.0);
            let axis = s.dir();
            let rotation = Quat::rotation(axis, s.f(-3.0, 3.0));
            let motion_type = match b {
                0 => EMotionType::Static,
                3 => EMotionType::Kinematic,
                _ => EMotionType::Dynamic,
            };
            let shape: Shape = BoxShape::new(half_extent, 0.05, None).unwrap().into();
            let mut settings =
                BodyCreationSettings::new(shape, position, rotation, motion_type, ObjectLayer::default());
            settings.linear_velocity = s.v(2.0);
            settings.angular_velocity = s.v(2.0);
            if b == 5 {
                settings.is_sensor = s.next(2) == 0;
                if s.next(2) == 0 {
                    settings.allowed_dofs = EAllowedDOFs(1 + s.next(63) as u8);
                }
            }
            let id = interface.create_body(&settings).unwrap();
            if b != 4 && b != 6 {
                let activation = if b == 2 { EActivation::DontActivate } else { EActivation::Activate };
                interface.add_body(id, activation).unwrap();
            }
            bodies.push(id);
            positions.push(position);
        }
        interface.destroy_body(bodies[6]);

        let mut shape: Shape = SphereShape::new(0.5, None).unwrap().into();
        if s.next(3) == 0 {
            shape = BoxShape::new(Vec3::new(0.4, 0.6, 0.3), 0.05, None).unwrap().into();
        }
        let mut settings = CharacterVirtualSettings::default();
        settings.base.shape = Some(shape.clone());
        if s.next(3) == 0 {
            settings.base.up = s.dir();
        }
        settings.base.max_slope_angle = match s.next(8) {
            0 => 0.0,
            1 => 1.55,
            _ => s.f(0.2, 1.2),
        };
        if s.next(2) == 0 {
            let normal = s.dir();
            settings.base.supporting_volume = Plane::new(normal, s.f(-1.0, 1.0));
        }
        settings.id = CharacterID::new(1 + s.next(100));
        settings.mass = if s.next(8) == 0 { 0.0 } else { 70.0 };
        settings.max_strength = match s.next(4) {
            0 => 0.0,
            1 => 1.0e6,
            _ => 100.0,
        };
        if s.next(3) == 0 {
            settings.collision_tolerance = s.f(0.0, 0.05);
        }
        if s.next(3) == 0 {
            settings.penetration_recovery_speed = s.f(0.0, 2.0);
        }
        if s.next(3) == 0 {
            settings.max_constraint_iterations = s.next(6);
        }
        if s.next(4) == 0 {
            settings.min_time_remaining = s.f(0.0, 0.01);
        }
        let position = RVec3::from(Vec3::replicate(offset)) + s.v(1.0);
        let axis = s.dir();
        let rotation = if s.next(2) == 0 { Quat::identity() } else { Quat::rotation(axis, s.f(-3.0, 3.0)) };
        let mut character = CharacterVirtual::new(&settings, position, rotation, 0, &system).unwrap();
        let mut other = CharacterVirtualSettings { id: CharacterID::new(200), ..Default::default() };
        other.base.shape = Some(shape);
        let other = CharacterVirtual::new(&other, RVec3::zero(), Quat::identity(), 0, &system).unwrap();
        let listener = Arc::new(Listener(Mutex::new((Script(s.next(1 << 24)), Log::default()))));
        if s.next(4) != 0 {
            character.set_listener(Some(listener.clone()));
        }
        Self {
            s,
            system,
            offset,
            bodies,
            positions,
            listener,
            material: Arc::new(PhysicsMaterialSimple::default()),
            character,
            other,
            up: settings.base.up,
            max_constraint_iterations: settings.max_constraint_iterations,
            collision_tolerance: settings.collision_tolerance,
        }
    }

    fn contact(&mut self, nan: bool) -> CharacterContact {
        let s = &mut self.s;
        let mut c = CharacterContact::default();
        let mut body = s.next(NUM_BODIES);
        if s.next(3) == 0 {
            body = 1 + s.next(3);
        }
        let offset = s.v(1.0);
        let body_position = self.positions.get(body as usize).copied();
        c.position = body_position.unwrap_or(RVec3::from(Vec3::replicate(self.offset))) + offset;
        c.key.body_b = self.bodies.get(body as usize).copied().unwrap_or(BodyID::INVALID);
        c.key.sub_shape_id_b = SubShapeID::from_value(s.next(3));
        c.motion_type_b = match body {
            0 => EMotionType::Static,
            3 => EMotionType::Kinematic,
            _ => EMotionType::Dynamic,
        };
        if s.next(8) == 0 {
            c.motion_type_b = motion_type(s.next(3));
        }
        // A static body has no motion properties, C++ reads a null pointer
        if body == 0 && c.motion_type_b == EMotionType::Dynamic {
            c.motion_type_b = EMotionType::Static;
        }
        c.linear_velocity = if s.next(4) == 0 { Vec3::zero() } else { s.v(3.0) };
        c.contact_normal = s.dir();
        c.surface_normal = if s.next(2) == 0 { c.contact_normal } else { s.dir() };
        // As the collectors: the surface normal points up at least as much, or a slope plane can get a zero normal
        if c.contact_normal.dot(self.up) > c.surface_normal.dot(self.up) {
            c.surface_normal = c.contact_normal;
        }
        let distance = s.next(16);
        c.distance = match distance {
            0 => 0.0,
            1 => -0.0,
            2..8 => s.f(-0.1, 0.1),
            _ => s.f(-0.01, 0.002),
        };
        if nan && distance == 2 {
            c.distance = f32::NAN;
        }
        if distance == 3 {
            c.distance = self.collision_tolerance;
        }
        c.is_sensor_b = s.next(8) == 0;
        // A NaN distance must not reach the impulse
        if c.distance.is_nan() {
            c.is_sensor_b = true;
        }
        c.had_collision = s.next(6) == 0;
        c.was_discarded = s.next(8) == 0;
        c.can_push_character = s.next(8) != 0;
        c.user_data = s.next(1000).into();
        c.material = if s.next(2) == 0 { default_physics_material().clone() } else { self.material.clone() };
        if s.next(6) == 0 {
            c.key.body_b = BodyID::INVALID;
            c.key.character_id_b = self.other.get_id();
            c.character_b = Some(self.other.get_handle().clone());
            c.motion_type_b = EMotionType::Kinematic;
        }
        c
    }

    fn contacts(&mut self, contacts: &mut Vec<CharacterContact>, nan: bool) {
        let n = if self.s.next(16) == 0 { 30 + self.s.next(20) } else { self.s.next(7) };
        for k in 0..n {
            if k > 0 && self.s.next(5) == 0 {
                let mut copy = contacts[self.s.next(k) as usize].clone();
                if self.s.next(2) == 0 {
                    copy.motion_type_b = motion_type(self.s.next(3));
                    if copy.key.body_b == self.bodies[0] && copy.motion_type_b == EMotionType::Dynamic {
                        copy.motion_type_b = EMotionType::Static;
                    }
                }
                contacts.push(copy);
            } else {
                contacts.push(self.contact(nan));
            }
        }
    }

    fn valley(&mut self, contacts: &mut Vec<CharacterContact>) {
        let n = 1 + self.s.next(4);
        for _ in 0..n {
            let mut c = self.contact(false);
            let steepness = self.s.f(0.05, 1.0);
            let side = self.s.dir();
            c.contact_normal = (self.up * steepness + side).normalized_or(self.up);
            c.surface_normal = c.contact_normal;
            c.distance = self.s.f(-0.002, 0.002);
            if self.s.next(4) != 0 {
                c.linear_velocity = Vec3::zero();
            } else if self.s.next(2) == 0 {
                c.linear_velocity *= 100.0;
            }
            c.was_discarded = false;
            contacts.push(c);
        }
    }

    fn flags(log: &mut Log, contacts: &[CharacterContact]) {
        for c in contacts {
            log.us([c.had_collision.into(), c.was_discarded.into(), c.can_push_character.into()]);
        }
    }

    fn body_states(&self, log: &mut Log) {
        let interface = self.system.get_body_interface();
        for &id in &self.bodies[..NUM_BODIES as usize - 2] {
            log.v(interface.get_linear_velocity(id));
            log.v(interface.get_angular_velocity(id));
            log.u(interface.is_active(id).into());
        }
    }

    fn ground(&self, log: &mut Log) {
        let c = &self.character;
        log.u(c.get_ground_state() as u32);
        log.us([c.get_ground_body_id().get_index_and_sequence_number(), c.get_ground_sub_shape_id().get_value()]);
        log.r(c.get_ground_position());
        log.v(c.get_ground_normal());
        log.v(c.get_ground_velocity());
        log.us([material_index(c.get_ground_material()), c.get_ground_user_data() as u32]);
    }

    fn delta_time(&mut self, max: f32) -> f32 {
        if self.s.next(2) == 0 { 1.0 / 60.0 } else { self.s.f(0.001, max) }
    }

    fn determine(&mut self, log: &mut Log) {
        let mut contacts = Vec::new();
        self.contacts(&mut contacts, true);
        let delta_time = self.delta_time(0.1);
        let mut constraints = Vec::new();
        self.character.determine_constraints(&contacts, delta_time, &mut constraints);
        log.u(constraints.len() as u32);
        for c in &constraints {
            log.u(c.contact as u32);
            log.v(c.linear_velocity);
            log.v(c.plane.get_normal());
            log.f(c.plane.get_constant());
            log.u(c.is_steep_slope.into());
        }
    }

    fn handle(&mut self, log: &mut Log) {
        let mut contacts = Vec::new();
        self.contacts(&mut contacts, true);
        self.character.start_tracking_contact_changes();
        for mut c in contacts {
            if self.s.next(4) != 0 && c.key.body_b != self.bodies[0] && !c.distance.is_nan() {
                c.motion_type_b = EMotionType::Dynamic;
                c.is_sensor_b = false;
            }
            let mut velocity = self.s.v(5.0);
            // Not pushed at all
            if self.s.next(8) == 0 {
                velocity = c.linear_velocity;
            }
            let delta_time = self.delta_time(0.1);
            log.u(self.character.handle_contact(&self.system, velocity, &mut c, delta_time).into());
            Self::flags(log, std::slice::from_ref(&c));
            self.body_states(log);
        }
    }

    /// A body that only turns: the effective mass at its center is 0, so a push that is 0 divides 0 by 0.
    fn no_mass(&mut self, log: &mut Log) {
        let interface = self.system.get_body_interface();
        let shape: Shape = BoxShape::new(Vec3::replicate(0.5), 0.05, None).unwrap().into();
        let (zero, identity) = (RVec3::zero(), Quat::identity());
        let mut settings =
            BodyCreationSettings::new(shape, zero, identity, EMotionType::Dynamic, ObjectLayer::default());
        settings.allowed_dofs = EAllowedDOFs(8 * (1 + self.s.next(7) as u8));
        let body = interface.create_body(&settings).unwrap();
        interface.add_body(body, EActivation::DontActivate).unwrap();
        self.character.start_tracking_contact_changes();
        // Pushed, separating, and not pushed
        for speed in [-1.0, 1.0, 0.0] {
            let mut c = CharacterContact {
                key: ContactKey::body(body, SubShapeID::default()),
                position: RVec3::new(0.0, -0.5, 0.0),
                contact_normal: Vec3::axis_y(),
                surface_normal: Vec3::axis_y(),
                motion_type_b: EMotionType::Dynamic,
                ..Default::default()
            };
            let velocity = Vec3::new(0.0, speed, 0.0);
            log.u(self.character.handle_contact(&self.system, velocity, &mut c, 1.0 / 60.0).into());
            let interface = self.system.get_body_interface();
            log.v(interface.get_linear_velocity(body));
            log.v(interface.get_angular_velocity(body));
            log.u(interface.is_active(body).into());
        }
    }

    fn solve(&mut self, log: &mut Log) {
        let mut contacts = Vec::new();
        if self.s.next(4) == 0 {
            self.valley(&mut contacts);
        }
        self.contacts(&mut contacts, true);
        let delta_time = self.delta_time(0.2);
        let time_remaining = if self.s.next(3) == 0 { self.s.f(0.0, delta_time) } else { delta_time };
        let velocity = if self.s.next(8) == 0 {
            Vec3::zero()
        } else {
            let max = if self.s.next(4) == 0 { 0.1 } else { 5.0 };
            self.s.v(max)
        };
        let mut constraints = Vec::new();
        self.character.determine_constraints(&contacts, delta_time, &mut constraints);
        let mut ignored = Vec::new();
        self.character.start_tracking_contact_changes();
        let (time_simulated, displacement) = self.character.solve_constraints(
            &self.system,
            velocity,
            delta_time,
            time_remaining,
            &mut contacts,
            &mut constraints,
            &mut ignored,
        );
        log.f(time_simulated);
        log.v(displacement);
        Self::flags(log, &contacts);
        if self.max_constraint_iterations > 0 {
            for c in &constraints {
                log.f(c.toi);
                log.f(c.projected_velocity);
                log.v(c.linear_velocity);
            }
        }
        log.u(ignored.len() as u32);
        for k in &ignored {
            log.us([k.body_b.get_index_and_sequence_number(), k.character_id_b.get_value()]);
            log.u(k.sub_shape_id_b.get_value());
        }
        self.body_states(log);
    }

    fn support(&mut self, log: &mut Log) {
        let listener = self.character.get_listener().is_some();
        let mut first: Vec<CharacterContact> = Vec::new();
        for pass in 0..2 {
            let mut contacts = Vec::new();
            let kind = self.s.next(3);
            if kind == 0 {
                self.valley(&mut contacts);
            } else {
                self.contacts(&mut contacts, false);
            }
            if kind == 1 {
                self.valley(&mut contacts);
            }
            for c in &mut contacts {
                if !first.is_empty() && self.s.next(3) == 0 {
                    let old = &first[self.s.next(first.len() as u32) as usize];
                    c.key = old.key;
                    c.character_b = old.character_b.clone();
                    if c.key.body_b == self.bodies[0] && c.motion_type_b == EMotionType::Dynamic {
                        c.motion_type_b = EMotionType::Static;
                    }
                }
                if listener {
                    c.had_collision = false;
                }
            }
            let mut velocity = if self.s.next(4) == 0 { Vec3::zero() } else { self.s.v(2.0) };
            // Hardly moving up from a contact
            if !contacts.is_empty() && self.s.next(4) == 0 {
                let from = &contacts[self.s.next(contacts.len() as u32) as usize];
                let up = self.s.f(0.0, 2.0e-4);
                velocity = from.linear_velocity + up * self.up;
            }
            self.character.set_linear_velocity(velocity);
            if pass == 0 {
                self.character.store_active_contacts(&self.system, contacts);
                first = self.character.get_active_contacts().iter().take(64).cloned().collect();
            } else {
                self.character.start_tracking_contact_changes();
                self.character.set_active_contacts(contacts);
                self.character.update_supporting_contact(&self.system, false);
                self.character.finish_tracking_contact_changes();
            }
            self.ground(log);
            Self::flags(log, self.character.get_active_contacts());
            self.body_states(log);
            let desired = self.s.v(3.0);
            log.v(self.character.cancel_velocity_towards_steep_slopes(desired));
        }
        let (linear, angular) = (self.s.v(2.0), self.s.v(2.0));
        self.system.get_body_interface().set_linear_and_angular_velocity(self.bodies[3], linear, angular);
        self.character.update_ground_velocity(&self.system);
        self.ground(log);
        let offset = self.s.v(3.0);
        let center_of_mass = self.character.get_position() + offset;
        let linear = self.s.v(3.0);
        let max = if self.s.next(4) == 0 { 1.0e-6 } else { 10.0 };
        let angular = self.s.v(max);
        let delta_time = self.s.f(0.001, 0.1);
        log.v(self.character.calculate_character_ground_velocity(center_of_mass, linear, angular, delta_time));
    }

    fn contact_fields(log: &mut Log, c: &CharacterContact) {
        log.us([c.key.body_b.get_index_and_sequence_number(), c.key.character_id_b.get_value()]);
        log.u(c.key.sub_shape_id_b.get_value());
        log.r(c.position);
        log.v(c.linear_velocity);
        log.v(c.contact_normal);
        log.v(c.surface_normal);
        log.f(c.distance);
        log.f(c.fraction);
        log.us([c.motion_type_b as u32, c.is_sensor_b.into(), c.user_data as u32]);
        Self::flags(log, std::slice::from_ref(c));
    }

    fn update(&mut self, log: &mut Log) {
        let filters = CharacterFilters::default();
        let n = 1 + self.s.next(6);
        for _ in 0..n {
            let operation = self.s.next(7);
            let max = if self.s.next(4) == 0 { 0.5 } else { 6.0 };
            let velocity = self.s.v(max);
            let delta_time = if self.s.next(8) == 0 { 0.0 } else { self.delta_time(0.3) };
            if operation < 4 {
                self.character.set_linear_velocity(velocity);
                let gravity = if self.s.next(2) == 0 { Vec3::new(0.0, -9.81, 0.0) } else { self.s.v(10.0) };
                self.character.update(&self.system, delta_time, gravity, &filters);
            } else if operation == 4 {
                self.character.set_linear_velocity(velocity);
                self.character.refresh_contacts(&self.system, &filters);
            } else if operation == 5 {
                let offset = self.s.v(1.0);
                let mut position = self.character.get_position() + offset;
                self.character.start_tracking_contact_changes();
                let target = MoveTarget::Other(&mut position);
                self.character.move_shape(&self.system, target, velocity, delta_time, &filters);
                self.character.finish_tracking_contact_changes();
                log.r(position);
            } else {
                let displacement = self.s.v(3.0);
                let start = self.character.get_position();
                let contact =
                    self.character.get_first_contact_for_sweep(&self.system, start, displacement, &[], &filters);
                log.u(contact.is_some().into());
                if let Some(contact) = contact {
                    let position = start + contact.fraction * displacement;
                    self.character.start_tracking_contact_changes();
                    self.character.move_to_contact(&self.system, position, &contact, &filters);
                    self.character.finish_tracking_contact_changes();
                }
            }
            log.r(self.character.get_position());
            self.ground(log);
            log.u(self.character.get_active_contacts().len() as u32);
            for c in self.character.get_active_contacts() {
                Self::contact_fields(log, c);
            }
            self.body_states(log);
        }
    }
}

fn motion_type(value: u32) -> EMotionType {
    [EMotionType::Static, EMotionType::Kinematic, EMotionType::Dynamic][value as usize]
}

fn check(golden: &Golden, name: &str, scenario: fn(&mut World, &mut Log)) {
    golden.check(name, |i, o| {
        let seed = i.u32();
        for w in 0..64_u32 {
            let mut log = Log::default();
            let mut world = World::new(seed.wrapping_add(w.wrapping_mul(0x9e37_79b9)));
            scenario(&mut world, &mut log);
            log.0.extend_from_slice(&world.listener.0.lock().unwrap().1.0);
            if w == 0 {
                o.u32(log.0.len() as u32);
                o.u32s(&log.0);
            } else {
                let bytes: Vec<u8> = log.0.iter().flat_map(|v| v.to_le_bytes()).collect();
                o.u64(hash_bytes(&bytes, HASH_SEED));
            }
        }
    });
}

#[test]
fn character_solve_matches_cpp() {
    let golden = Golden::load("phys.character_solve");
    check(&golden, "determine", World::determine);
    check(&golden, "handle", World::handle);
    check(&golden, "no_mass", World::no_mass);
    check(&golden, "solve", World::solve);
    check(&golden, "update", World::update);
}

#[test]
fn character_ground_matches_cpp() {
    check(&Golden::load("phys.character_ground"), "support", World::support);
}
