// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![cfg_attr(not(feature = "double-precision"), expect(clippy::useless_conversion))] // `RVec3` to `Vec3`

use crate::*;
use rustyjolt_core::quick_sort;
use rustyjolt_geometry::Plane;
use rustyjolt_math::{Vec3, std_max, std_min};

/// A plane that limits the movement of a character. C++ calls it `CharacterVirtual::Constraint`.
#[doc(hidden)]
#[derive(Clone, Copy)]
pub struct CharacterConstraint {
    /// The index of the contact, where C++ has a pointer.
    pub contact: usize,
    /// The time of impact, negative when it penetrates.
    pub toi: f32,
    /// The velocity on the normal, negative when they separate.
    pub projected_velocity: f32,
    /// The velocity of the contact, with a correction for a penetration.
    pub linear_velocity: Vec3,
    /// How far the character can move, around the origin.
    pub plane: Plane,
    /// If it is for a slope that is too steep.
    pub is_steep_slope: bool,
}

impl CharacterVirtual {
    /// Adds the planes of the contacts to `constraints`.
    #[doc(hidden)]
    pub fn determine_constraints(
        &self,
        contacts: &[CharacterContact],
        delta_time: f32,
        constraints: &mut Vec<CharacterConstraint>,
    ) {
        for (index, c) in contacts.iter().enumerate() {
            let mut contact_velocity = c.linear_velocity;

            // A velocity that pushes the character out of a penetration
            if c.distance < 0.0 {
                contact_velocity -= c.contact_normal * c.distance * self.penetration_recovery_speed / delta_time;
            }

            let mut constraint = CharacterConstraint {
                contact: index,
                toi: 0.0,
                projected_velocity: 0.0,
                linear_velocity: contact_velocity,
                plane: Plane::new(c.contact_normal, c.distance),
                is_steep_slope: false,
            };

            // A slope that is too steep gets a second, vertical plane. Only for planes that point up; the contact normal
            // slides better than the surface normal, which can point against the movement.
            let dot = c.contact_normal.dot(self.base.up);
            if self.is_slope_too_steep(c.surface_normal) && dot > 1.0e-3 {
                constraint.is_steep_slope = true;
                constraints.push(constraint);

                // Without the velocity out of a penetration: that can trap a character between steep slopes
                let normal = (c.contact_normal - dot * self.base.up).normalized();
                constraints.push(CharacterConstraint {
                    linear_velocity: c.linear_velocity.dot(normal) * normal,
                    plane: Plane::new(normal, c.distance / normal.dot(c.contact_normal)),
                    is_steep_slope: false,
                    ..constraint
                });
            } else {
                constraints.push(constraint);
            }
        }
    }

    /// Calls the listener and pushes the body. False when the contact must be ignored.
    #[doc(hidden)]
    pub fn handle_contact(
        &mut self,
        system: &PhysicsSystem,
        velocity: Vec3,
        contact: &mut CharacterContact,
        delta_time: f32,
    ) -> bool {
        const DAMPING: f32 = 0.9;
        const PENETRATION_RESOLUTION: f32 = 0.4;

        if !self.validate_contact(contact) {
            return false;
        }
        contact.had_collision = true;

        let mut settings = CharacterContactSettings::default();
        self.contact_added(contact, &mut settings);
        contact.can_push_character = settings.can_push_character;

        // A sensor only gets the callback
        if contact.is_sensor_b {
            return false;
        }
        if !settings.can_receive_impulses || contact.motion_type_b != EMotionType::Dynamic {
            return true;
        }

        let id = contact.key.body_b;
        let Some(mut lock) = system.get_body_lock_interface().write(id) else {
            return false;
        };
        let body = lock.body();
        let body = body.as_step();
        if !body.is_in_broad_phase() {
            return false;
        }

        // The velocity that makes the body move with the character at the contact point
        let projected_velocity = (velocity - contact.linear_velocity).dot(contact.contact_normal);
        let delta_velocity =
            -projected_velocity * DAMPING - std_min(contact.distance, 0.0) * PENETRATION_RESOLUTION / delta_time;

        // No impulse when they separate. A listener can have made the body static or kinematic.
        if delta_velocity < 0.0 || !body.is_dynamic() {
            return true;
        }

        let jacobian = Vec3::from(contact.position - body.get_center_of_mass_position()).cross(contact.contact_normal);
        let inverse_effective_mass =
            body.get_inverse_inertia().multiply_3x3(jacobian).dot(jacobian) + body.get_inverse_mass();

        // The strength is a force: P = F dt. A body without translation that is not pushed gets NaN here (0 / 0), as in C++.
        let impulse = std_min(delta_velocity / inverse_effective_mass, self.max_strength * delta_time);
        let mut world_impulse = -impulse * contact.contact_normal;

        // Nothing downwards, gravity comes later
        let impulse_dot_up = world_impulse.dot(self.base.up);
        if impulse_dot_up < 0.0 {
            world_impulse -= impulse_dot_up * self.base.up;
        }

        body.add_impulse_at(world_impulse, contact.position);
        let is_active = body.is_active();
        drop(lock);
        if !is_active {
            system.get_body_interface().activate_body(id);
        }
        true
    }

    /// Slides along the planes. Returns the time that was simulated and the displacement.
    #[doc(hidden)]
    pub fn solve_constraints(
        &mut self,
        system: &PhysicsSystem,
        velocity: Vec3,
        delta_time: f32,
        mut time_remaining: f32,
        contacts: &mut [CharacterContact],
        constraints: &mut [CharacterConstraint],
        ignored_contacts: &mut Vec<ContactKey>,
    ) -> (f32, Vec3) {
        if constraints.is_empty() {
            return (time_remaining, velocity * time_remaining);
        }

        // The constraints in order of time of impact
        let mut sorted: Vec<usize> = (0..constraints.len()).collect();
        let mut velocity = velocity;
        // The last velocity of a contact, to see when the velocity reverses
        let mut last_velocity = velocity;
        let mut displacement = Vec3::zero();
        let mut time_simulated = 0.0;
        // The constraints that were hit without a significant movement
        let mut previous = Vec::new();

        for _iteration in 0..self.max_constraint_iterations {
            for c in constraints.iter_mut() {
                c.projected_velocity = c.plane.get_normal().dot(c.linear_velocity - velocity);
                c.toi = if c.projected_velocity < 1.0e-6 {
                    f32::MAX
                } else {
                    let distance = c.plane.signed_distance(displacement);
                    if distance - c.projected_velocity * time_remaining > -1.0e-4 {
                        f32::MAX // Too little penetration, accept the movement
                    } else {
                        std_max(0.0, distance / c.projected_velocity)
                    }
                };
            }

            quick_sort(&mut sorted, |&lhs, &rhs| {
                let (lhs, rhs) = (&constraints[lhs], &constraints[rhs]);
                // At t = 0 the one that pushes furthest comes first, which also resolves the deepest penetration
                if lhs.toi <= 0.0 && rhs.toi <= 0.0 {
                    return lhs.projected_velocity > rhs.projected_velocity;
                }
                if lhs.toi != rhs.toi {
                    return lhs.toi < rhs.toi;
                }
                // Static first, so that it has the most influence
                contacts[lhs.contact].motion_type_b > contacts[rhs.contact].motion_type_b
            });

            // The first constraint that counts
            let mut found = None;
            for &index in &sorted {
                if constraints[index].toi >= time_remaining {
                    break; // The goal is reached
                }
                let contact = &mut contacts[constraints[index].contact];
                if contact.was_discarded {
                    continue;
                }
                if !contact.had_collision && !self.handle_contact(system, velocity, contact, delta_time) {
                    contact.was_discarded = true;
                    ignored_contacts.push(contact.key); // Also for `validate_movement`
                    continue;
                }
                if !contact.can_push_character {
                    constraints[index].linear_velocity = Vec3::zero();
                }
                found = Some(index);
                break;
            }

            let Some(index) = found else {
                displacement += velocity * time_remaining;
                time_simulated += time_remaining;
                break;
            };

            // Move to the contact
            let toi = constraints[index].toi;
            displacement += velocity * toi;
            time_remaining -= toi;
            time_simulated += toi;
            if time_remaining < self.min_time_remaining {
                break;
            }
            if toi > 1.0e-4 {
                previous.clear();
            }

            let plane_normal = constraints[index].plane.get_normal();

            // On a steep slope first cancel the velocity towards it, else the character can slide up before it hits the
            // vertical plane, which makes it jitter
            if constraints[index].is_steep_slope {
                // Not normalized
                let vertical = plane_normal - plane_normal.dot(self.base.up) * self.base.up;
                let relative_velocity = velocity - constraints[index].linear_velocity;
                velocity -= std_min(0.0, relative_velocity.dot(vertical)) * vertical / vertical.length_sq();
            }

            let relative_velocity = velocity - constraints[index].linear_velocity;
            let mut new_velocity = velocity - relative_velocity.dot(plane_normal) * plane_normal;

            // The previous contact that the new direction violates the most
            let mut highest_penetration = 0.0;
            let mut other = None;
            for &p in previous.iter().filter(|&&p| p != index) {
                let p: usize = p;
                let other_normal = constraints[p].plane.get_normal();
                let penetration = (constraints[p].linear_velocity - new_velocity).dot(other_normal);
                if penetration > highest_penetration {
                    // Not (anti) parallel, about 10 degrees, else the cross product below is zero
                    let dot = other_normal.dot(plane_normal);
                    if dot < 0.984 && dot > -0.984 {
                        highest_penetration = penetration;
                        other = Some(p);
                    }
                }

                // Remove from each velocity the part towards the other plane, so that they don't ping pong
                let v = constraints[index].linear_velocity;
                constraints[index].linear_velocity -= std_min(0.0, v.dot(other_normal)) * other_normal;
                let v = constraints[p].linear_velocity;
                constraints[p].linear_velocity -= std_min(0.0, v.dot(plane_normal)) * plane_normal;
            }

            // With two planes, slide along both
            if let Some(other) = other {
                let slide = plane_normal.cross(constraints[other].plane.get_normal()).normalized();
                let perpendicular = |v: Vec3| v - v.dot(slide) * slide;
                new_velocity = new_velocity.dot(slide) * slide
                    + perpendicular(constraints[index].linear_velocity)
                    + perpendicular(constraints[other].linear_velocity);
            }

            if let Some(listener) = &self.listener {
                let contact = &contacts[constraints[index].contact];
                let key = contact.key;
                match &contact.character_b {
                    Some(character) => listener.on_character_contact_solve(
                        self,
                        character,
                        key.sub_shape_id_b,
                        contact.position,
                        contact.contact_normal,
                        contact.linear_velocity,
                        &contact.material,
                        velocity,
                        &mut new_velocity,
                    ),
                    None => listener.on_contact_solve(
                        self,
                        key.body_b,
                        key.sub_shape_id_b,
                        contact.position,
                        contact.contact_normal,
                        contact.linear_velocity,
                        &contact.material,
                        velocity,
                        &mut new_velocity,
                    ),
                }
            }

            #[cfg(feature = "debug-renderer")]
            {
                let other = other.map(|other| &constraints[other]);
                self.draw_solver(_iteration, &constraints[index], other, velocity, new_velocity);
            }

            velocity = new_velocity;
            previous.push(index);

            // Not pushed and hardly any velocity left
            if constraints[index].projected_velocity < 1.0e-8 && velocity.length_sq() < 1.0e-8 {
                break;
            }
            // Without a contact velocity, stop when the velocity reverses
            if !constraints[index].linear_velocity.is_near_zero(1.0e-8) {
                last_velocity = constraints[index].linear_velocity;
            } else if velocity.dot(last_velocity) < 0.0 {
                break;
            }
        }
        (time_simulated, displacement)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rustyjolt_math::{Quat, RVec3};
    use std::sync::Arc;

    /// A body without translation that is not pushed gets a NaN velocity, as in C++, and the steps go on. Contacts
    /// without a distance have no golden, because C++ reads a null pointer there.
    #[test]
    fn faults_of_cpp() {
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
        let shape: Shape = SphereShape::new(0.5, None).unwrap().into();
        let (zero, rotation) = (RVec3::zero(), Quat::identity());
        let mut settings =
            BodyCreationSettings::new(shape.clone(), zero, rotation, EMotionType::Dynamic, ObjectLayer::default());
        settings.allowed_dofs = EAllowedDOFs(EAllowedDOFs::ALL.0 & !7);
        let bodies = system.get_body_interface();
        let body = bodies.create_body(&settings).unwrap();
        bodies.add_body(body, EActivation::DontActivate).unwrap();

        let mut settings = CharacterVirtualSettings::default();
        settings.base.shape = Some(shape);
        let mut character = CharacterVirtual::new(&settings, zero, rotation, 0, &system).unwrap();
        let mut contact = CharacterContact {
            key: ContactKey::body(body, SubShapeID::default()),
            position: RVec3::new(0.0, -0.5, 0.0),
            contact_normal: Vec3::axis_y(),
            surface_normal: Vec3::axis_y(),
            motion_type_b: EMotionType::Dynamic,
            ..Default::default()
        };
        assert!(character.handle_contact(&system, Vec3::zero(), &mut contact, 1.0 / 60.0));
        assert!(bodies.get_angular_velocity(body).get_x().is_nan());
        let pool = rustyjolt_core::JobSystemThreadPool::new(Some(rustyjolt_testkit::workers(1))).unwrap();
        let jobs = pool.job_system();
        for _ in 0..30 {
            assert_eq!(system.update(1.0 / 60.0, 1, &jobs), EPhysicsUpdateError::NONE);
        }
        // Also the character goes on
        character.refresh_contacts(&system, &CharacterFilters::default());
        character.update(&system, 1.0 / 60.0, Vec3::new(0.0, -9.81, 0.0), &CharacterFilters::default());

        // Only a steep contact without a distance: C++ reads a null pointer
        contact.distance = f32::NAN;
        (contact.contact_normal, contact.surface_normal) = (Vec3::axis_x(), Vec3::axis_x());
        contact.had_collision = true;
        character.set_active_contacts(vec![contact]);
        character.update_supporting_contact(&system, false);
        assert_eq!(character.get_ground_state(), EGroundState::OnSteepGround);
    }
}
