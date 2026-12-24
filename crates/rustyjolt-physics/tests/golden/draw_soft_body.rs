// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! What soft bodies draw. See `oracle/src/PhysDrawSoftBody.cpp`.

use super::draw_logger::DrawLogger;
use rustyjolt_core::{JobSystem, JobSystemSingleThreaded};
use rustyjolt_math::*;
use rustyjolt_physics::soft_body::{
    DihedralBend, ESoftBodyConstraintColor, Edge, Face, InvBind, LRA, RodBendTwist, RodStretchShear, SkinWeight,
    Skinned, SoftBodyCreationSettings, SoftBodySharedSettings, SoftBodySharedSettingsVertex, Volume,
};
use rustyjolt_physics::*;
use rustyjolt_testkit::{Golden, In, Out};
use std::sync::Arc;

/// The `Random` of the oracle, one draw per statement.
struct Random(u32);

impl Random {
    fn next(&mut self) -> u32 {
        self.0 = self.0.wrapping_mul(1664525).wrapping_add(1013904223);
        self.0 >> 8
    }

    fn below(&mut self, count: u32) -> u32 {
        self.next() % count
    }

    fn range(&mut self, min: f32, max: f32) -> f32 {
        min + (max - min) * (self.next() as f32 * (1.0 / (1 << 24) as f32))
    }

    fn range3(&mut self, min: f32, max: f32) -> Vec3 {
        let (x, y, z) = (self.range(min, max), self.range(min, max), self.range(min, max));
        Vec3::new(x, y, z)
    }

    fn rotation(&mut self) -> Quat {
        let v = self.range3(-1.0, 1.0);
        Quat::new(v.get_x(), v.get_y(), v.get_z(), 1.0).normalized()
    }
}

struct Layers;

impl BroadPhaseLayerInterface for Layers {
    fn get_num_broad_phase_layers(&self) -> u32 {
        1
    }

    fn get_broad_phase_layer(&self, _layer: ObjectLayer) -> BroadPhaseLayer {
        BroadPhaseLayer(0)
    }
}

fn draw(i: &mut In, o: &mut Out) {
    let renderer = DrawLogger::new();
    let mut random = Random(i.i32() as u32);
    let large = i.i32() == 0;
    let bits = i.i32();
    let colors = [
        ESoftBodyConstraintColor::ConstraintType,
        ESoftBodyConstraintColor::ConstraintGroup,
        ESoftBodyConstraintColor::ConstraintOrder,
    ];
    let color = colors[i.i32() as usize];

    let mut shared = SoftBodySharedSettings::default();
    let num_vertices = if large { 150 + random.below(50) } else { 4 + random.below(6) };
    for n in 0..num_vertices {
        let p = if large {
            Vec3::new(0.2 * (n % 10) as f32, 0.0, 0.2 * (n / 10) as f32) + random.range3(-0.05, 0.05)
        } else {
            random.range3(-1.0, 1.0)
        };
        let v = random.range3(-2.0, 2.0);
        let fixed = random.below(4) == 0;
        let inv_mass = random.range(0.5, 2.0);
        let vertex =
            SoftBodySharedSettingsVertex::new(p.store_float3(), v.store_float3(), if fixed { 0.0 } else { inv_mass });
        shared.vertices.push(vertex);
    }

    // The neighbours of a vertex, all different
    let at = |base: u32| {
        let offsets = if large { [0, 1, 10, 11] } else { [0, 1, 2, 3] };
        offsets.map(|offset| (base + offset) % num_vertices)
    };
    let count = |random: &mut Random| if large { num_vertices } else { random.below(6) };

    for _ in 0..count(&mut random) {
        let [a, b, ..] = at(random.below(num_vertices));
        shared.edge_constraints.push(Edge::new(a, b, 0.0));
    }
    for _ in 0..count(&mut random) {
        let [a, b, c, d] = at(random.below(num_vertices));
        shared.dihedral_bend_constraints.push(DihedralBend::new(a, b, c, d, 0.0));
    }
    for _ in 0..count(&mut random) {
        let [a, b, c, d] = at(random.below(num_vertices));
        shared.volume_constraints.push(Volume::new(a, b, c, d, 0.0));
    }
    for _ in 0..count(&mut random) {
        let [a, _, c, _] = at(random.below(num_vertices));
        let max_distance = random.range(0.1, 2.0);
        shared.lra_constraints.push(LRA::new(a, c, max_distance));
    }
    for _ in 0..count(&mut random) {
        let [a, b, ..] = at(random.below(num_vertices));
        shared.rod_stretch_shear_constraints.push(RodStretchShear::new(a, b, 0.0));
    }
    let num_rods = shared.rod_stretch_shear_constraints.len() as u32;
    for _ in 0..if num_rods < 2 { 0 } else { count(&mut random) } {
        let a = random.below(num_rods);
        shared.rod_bend_twist_constraints.push(RodBendTwist::new(a, (a + 1) % num_rods, 0.0));
    }
    for _ in 0..1 + count(&mut random) {
        let [a, b, c, _] = at(random.below(num_vertices));
        shared.faces.push(Face::new(a, b, c, 0));
    }
    shared.inv_bind_matrices.push(InvBind::new(0, Mat44::identity()));
    for n in 0..num_vertices {
        if random.below(3) == 0 {
            let max_distance = random.range(0.1, 1.0);
            let back_stop = random.range(0.1, 1.0);
            let mut skinned = Skinned::new(n, max_distance, back_stop, random.range(0.1, 1.0));
            skinned.weights[0] = SkinWeight::new(0, 1.0);
            shared.skinned_constraints.push(skinned);
        }
    }
    shared.calculate_edge_lengths().unwrap();
    shared.calculate_bend_constraint_constants().unwrap();
    shared.calculate_volume_constraint_volumes().unwrap();
    shared.calculate_rod_properties().unwrap();
    shared.calculate_skinned_constraint_normals().unwrap();
    shared.optimize().unwrap();
    let skins = !shared.skinned_constraints.is_empty();

    let system = PhysicsSystem::new(PhysicsSystemSettings {
        max_bodies: 4,
        num_body_mutexes: 0,
        max_body_pairs: 16,
        max_contact_constraints: 16,
        broad_phase_layer_interface: Arc::new(Layers),
        object_vs_broad_phase_layer_filter: Arc::new(()),
        object_layer_pair_filter: Arc::new(()),
    })
    .unwrap();

    let (x, y, z) = (random.range(-10.0, 10.0), random.range(-10.0, 10.0), random.range(-10.0, 10.0));
    let rotation = random.rotation();
    #[allow(clippy::useless_conversion)] // Only in single precision
    let position = RVec3::from(Vec3::new(x, y, z));
    let mut creation = SoftBodyCreationSettings::new(Arc::new(shared), position, rotation, ObjectLayer(0));
    creation.make_rotation_identity = random.below(2) == 0;
    let bodies = system.get_body_interface();
    let id = bodies.create_and_add_soft_body(&creation, EActivation::Activate).unwrap();

    let skin = |joint: Mat44, hard: bool| {
        if !skins {
            return;
        }
        let mut lock = system.get_body_lock_interface().write(id).unwrap();
        let mut body = lock.body();
        let com = body.as_ref().get_center_of_mass_transform();
        body.get_soft_body_mut().unwrap().skin_vertices(com, &[joint], hard).unwrap();
    };
    skin(Mat44::identity(), true);
    let joint_rotation = random.rotation();
    let joint_translation = random.range3(-0.5, 0.5);
    skin(Mat44::rotation_translation(joint_rotation, joint_translation), false);
    if random.below(2) == 0 {
        let jobs: Arc<dyn JobSystem> = Arc::new(JobSystemSingleThreaded);
        o.u32(system.update(1.0 / 60.0, 1, &jobs).0);
    }
    {
        let mut lock = system.get_body_lock_interface().write(id).unwrap();
        let mut body = lock.body();
        let mut motion = body.get_soft_body_mut().unwrap();
        for n in 0..num_rods {
            motion.set_rod_rotation(n, random.rotation());
            motion.set_rod_angular_velocity(n, random.range3(-3.0, 3.0));
        }
    }

    let settings = BodyDrawSettings {
        draw_soft_body_vertices: bits & 1 != 0,
        draw_soft_body_vertex_velocities: bits & 2 != 0,
        draw_soft_body_edge_constraints: bits & 4 != 0,
        draw_soft_body_bend_constraints: bits & 8 != 0,
        draw_soft_body_volume_constraints: bits & 16 != 0,
        draw_soft_body_skin_constraints: bits & 32 != 0,
        draw_soft_body_lra_constraints: bits & 64 != 0,
        draw_soft_body_rods: bits & 128 != 0,
        draw_soft_body_rod_states: bits & 256 != 0,
        draw_soft_body_rod_bend_twist_constraints: bits & 512 != 0,
        draw_soft_body_predicted_bounds: bits & 1024 != 0,
        draw_shape: bits & 2048 != 0,
        draw_soft_body_constraint_color: color,
        ..Default::default()
    };
    system.draw_bodies(&settings, &renderer, None);

    renderer.result(o);
}

#[test]
fn golden_draw() {
    Golden::load("phys.draw_soft_body").check("draw", draw);
}
