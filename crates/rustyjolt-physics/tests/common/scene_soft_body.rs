// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The soft body lines of a scene, as `oracle/src/SceneSoftBody.h` runs them.

use super::{Line, MOVING};
use rustyjolt_math::{Float3, JPH_PI, Mat44, Vec3};
use rustyjolt_physics::soft_body::{
    EBendType, ELRAType, Face, InvBind, RodBendTwist, RodStretchShear, SkinWeight, Skinned, SoftBodyCreationSettings,
    SoftBodySharedSettings, SoftBodySharedSettingsVertex, VertexAttributes,
};
use rustyjolt_physics::*;
use std::sync::Arc;

/// What the lines keep.
#[derive(Default)]
pub struct SoftScene {
    attributes: VertexAttributes,
    bend: EBendType,
    /// Soft body, other body and the mode of the listener.
    pub listener: Vec<(BodyID, BodyID, u32)>,
    custom_updates: Vec<BodyID>,
}

impl SoftScene {
    pub fn execute(&mut self, system: &PhysicsSystem, bodies: &mut Vec<BodyID>, line: &mut Line) {
        match line.word() {
            "soft_attributes" => {
                let [compliance, shear, bend_compliance] = std::array::from_fn(|_| line.get());
                let lra = match line.word() {
                    "none" => ELRAType::None,
                    "euclidean" => ELRAType::EuclideanDistance,
                    "geodesic" => ELRAType::GeodesicDistance,
                    word => panic!("unknown LRA type {word}"),
                };
                self.attributes = VertexAttributes::new(compliance, shear, bend_compliance, lra, line.get());
                self.bend = match line.word() {
                    "none" => EBendType::None,
                    "distance" => EBendType::Distance,
                    "dihedral" => EBendType::Dihedral,
                    word => panic!("unknown bend type {word}"),
                };
            }
            "soft_body" => self.add(system.get_body_interface(), bodies, line),
            "soft_listener" => {
                let [soft, other] = std::array::from_fn(|_| bodies[line.get::<usize>()]);
                self.listener.push((soft, other, line.get()));
            }
            "custom_update" => self.custom_updates.push(bodies[line.get::<usize>()]),
            command => {
                let mut lock = system.get_body_lock_interface().write(bodies[line.get::<usize>()]).unwrap();
                let mut body = lock.body();
                let transform = body.as_ref().get_center_of_mass_transform();
                let mut motion = body.get_soft_body_mut().unwrap();
                match command {
                    "skin" => {
                        let translation = line.vec3();
                        let joint = Mat44::rotation_translation(line.quat(), translation);
                        motion.skin_vertices(transform, &[joint], line.get::<u8>() != 0).unwrap();
                    }
                    "vertex_velocity" => {
                        let vertex = motion.get_vertex_mut(line.get());
                        vertex.velocity = line.vec3();
                    }
                    "vertex_inv_mass" => {
                        let vertex = motion.get_vertex_mut(line.get());
                        vertex.inv_mass = line.get();
                    }
                    _ => panic!("unknown command {command}"),
                }
            }
        }
    }

    /// The `custom_update` lines, once per step.
    pub fn update(&self, system: &PhysicsSystem, delta_time: f32) {
        for &id in &self.custom_updates {
            system.custom_update_soft_body(id, delta_time).unwrap();
        }
    }

    fn add(&self, interface: BodyInterface, bodies: &mut Vec<BodyID>, line: &mut Line) {
        let kind = line.word();
        let mut settings = match kind {
            "cloth" => self.cloth(line.get(), line.get(), line.get(), line.word()),
            "cube" => SoftBodySharedSettings::create_cube(line.get(), line.get()).unwrap(),
            "sphere" => self.sphere(line.get(), line.get(), line.get()),
            "rods" => self.rods(line.get(), line.get()),
            _ => panic!("unknown soft body {kind}"),
        };
        let position = line.rvec3();
        let mut creation = SoftBodyCreationSettings { position, object_layer: MOVING, ..Default::default() };
        let mut optimize = kind != "cube";
        while line.0.len() > 0 {
            match line.word() {
                "rotation" => creation.rotation = line.quat(),
                "keep_rotation" => creation.make_rotation_identity = false,
                "iterations" => creation.num_iterations = line.get(),
                "pressure" => creation.pressure = line.get(),
                "friction" => creation.friction = line.get(),
                "restitution" => creation.restitution = line.get(),
                "damping" => creation.linear_damping = line.get(),
                "gravity_factor" => creation.gravity_factor = line.get(),
                "vertex_radius" => creation.vertex_radius = line.get(),
                "fixed_position" => creation.update_position = false,
                "no_sleep" => creation.allow_sleeping = false,
                "double_sided" => creation.faces_double_sided = true,
                "skinned" => {
                    let [max_distance, back_distance, back_radius] = std::array::from_fn(|_| line.get());
                    for vertex in 0..settings.vertices.len() as u32 {
                        let mut skinned = Skinned::new(vertex, max_distance, back_distance, back_radius);
                        skinned.weights[0] = SkinWeight::new(0, 1.0);
                        settings.skinned_constraints.push(skinned);
                    }
                    settings.inv_bind_matrices.push(InvBind::new(0, Mat44::identity()));
                    settings.calculate_skinned_constraint_normals().unwrap();
                    optimize = true;
                }
                "skin_free" => {
                    let k: u32 = line.get();
                    settings.skinned_constraints.retain(|s| s.vertex % k != 0);
                    settings.calculate_skinned_constraint_normals().unwrap();
                }
                "volume_compliance" => {
                    let compliance = line.get();
                    settings.volume_constraints.iter_mut().for_each(|v| v.compliance = compliance);
                }
                word => panic!("unknown option {word}"),
            }
        }
        if optimize {
            settings.optimize().unwrap();
        }
        creation.settings = Some(Arc::new(settings));
        creation.user_data = bodies.len() as u64;
        bodies.push(interface.create_and_add_soft_body(&creation, EActivation::Activate).unwrap());
    }

    fn cloth(&self, nx: u32, nz: u32, spacing: f32, fixed: &str) -> SoftBodySharedSettings {
        let mut settings = SoftBodySharedSettings::default();
        let offset = |n: u32| -0.5 * spacing * (n - 1) as f32;
        for z in 0..nz {
            for x in 0..nx {
                let (end_x, end_z) = (x == 0 || x == nx - 1, z == 0 || z == nz - 1);
                let kinematic = match fixed {
                    "none" => false,
                    "corners" => end_x && end_z,
                    "first_row" => z == 0,
                    "ends" => end_z,
                    _ => panic!("unknown fixed vertices {fixed}"),
                };
                let position = Float3::new(offset(nx) + x as f32 * spacing, 0.0, offset(nz) + z as f32 * spacing);
                let inv_mass = if kinematic { 0.0 } else { 1.0 };
                settings.vertices.push(SoftBodySharedSettingsVertex::new(position, Float3::default(), inv_mass));
            }
        }
        let index = |x: u32, z: u32| x + z * nx;
        for z in 0..nz - 1 {
            for x in 0..nx - 1 {
                let opposite = index(x + 1, z + 1);
                settings.add_face(Face::new(index(x, z), index(x, z + 1), opposite, 0));
                settings.add_face(Face::new(index(x, z), opposite, index(x + 1, z), 0));
            }
        }
        settings.create_constraints(&[self.attributes], self.bend, 8.0_f32.to_radians()).unwrap();
        settings
    }

    fn sphere(&self, radius: f32, num_theta: u32, num_phi: u32) -> SoftBodySharedSettings {
        let mut settings = SoftBodySharedSettings::default();
        let mut push = |theta: f32, phi: f32| {
            let p = radius * Vec3::unit_spherical(theta, phi);
            let position = Float3::new(p.get_x(), p.get_y(), p.get_z());
            settings.vertices.push(SoftBodySharedSettingsVertex::new(position, Float3::default(), 1.0));
        };
        push(0.0, 0.0);
        push(JPH_PI, 0.0);
        for theta in 1..num_theta - 1 {
            for phi in 0..num_phi {
                push(JPH_PI * theta as f32 / (num_theta - 1) as f32, 2.0 * JPH_PI * phi as f32 / num_phi as f32);
            }
        }
        let index = |theta: u32, phi: u32| match theta {
            0 => 0,
            t if t == num_theta - 1 => 1,
            t => 2 + (t - 1) * num_phi + phi % num_phi,
        };
        for phi in 0..num_phi {
            for theta in 0..num_theta - 2 {
                let opposite = index(theta + 1, phi + 1);
                settings.add_face(Face::new(index(theta, phi), index(theta + 1, phi), opposite, 0));
                if theta > 0 {
                    settings.add_face(Face::new(index(theta, phi), opposite, index(theta, phi + 1), 0));
                }
            }
            let last = [index(num_theta - 2, phi + 1), index(num_theta - 2, phi), index(num_theta - 1, 0)];
            settings.add_face(Face::new(last[0], last[1], last[2], 0));
        }
        settings.create_constraints(&[self.attributes], self.bend, 8.0_f32.to_radians()).unwrap();
        settings
    }

    /// A chain that goes down and then to +X. The last rod points backwards.
    fn rods(&self, n: u32, length: f32) -> SoftBodySharedSettings {
        let mut settings = SoftBodySharedSettings::default();
        let half = (n - 1) / 2;
        for i in 0..n {
            let (x, y) = (i.saturating_sub(half), i.min(half));
            let position = Float3::new(x as f32 * length, -(y as f32 * length), 0.0);
            let inv_mass = if i == 0 { 0.0 } else { 1.0 };
            settings.vertices.push(SoftBodySharedSettingsVertex::new(position, Float3::default(), inv_mass));
        }
        let bend = self.attributes.bend_compliance;
        let bend = if bend < f32::MAX { bend } else { 0.0 };
        for i in 0..n - 1 {
            let [v1, v2] = if i == n - 2 { [i + 1, i] } else { [i, i + 1] };
            settings.rod_stretch_shear_constraints.push(RodStretchShear::new(v1, v2, self.attributes.compliance));
            if i > 0 {
                settings.rod_bend_twist_constraints.push(RodBendTwist::new(i - 1, i, bend));
            }
        }
        settings.calculate_rod_properties().unwrap();
        settings
    }
}
