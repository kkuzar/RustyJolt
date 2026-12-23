// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The connection of soft bodies with bodies and shapes. The groups are set by hand, without `optimize`.

use super::layout::Layout;
use super::shared_settings::UpdateGroup;
use crate::soft_body::{Edge, Face, SoftBodyCreationSettings, SoftBodySharedSettings, SoftBodySharedSettingsVertex};
use crate::*;
use rustyjolt_core::JobSystemSingleThreaded;
use rustyjolt_math::{Float3, Quat, RVec3, Vec3};
use std::sync::Arc;

struct Layers;

impl BroadPhaseLayerInterface for Layers {
    fn get_num_broad_phase_layers(&self) -> u32 {
        1
    }

    fn get_broad_phase_layer(&self, _: ObjectLayer) -> BroadPhaseLayer {
        BroadPhaseLayer(0)
    }
}

impl ObjectVsBroadPhaseLayerFilter for Layers {}
impl ObjectLayerPairFilter for Layers {}

fn system() -> PhysicsSystem {
    PhysicsSystem::new(PhysicsSystemSettings {
        max_bodies: 8,
        num_body_mutexes: 0,
        max_body_pairs: 8,
        max_contact_constraints: 8,
        broad_phase_layer_interface: Arc::new(Layers),
        object_vs_broad_phase_layer_filter: Arc::new(Layers),
        object_layer_pair_filter: Arc::new(Layers),
    })
    .unwrap()
}

/// Vertices on the X axis, each pair with an edge. Each group has the edges up to its number.
fn settings(num_vertices: u32, edge_ends: &[u32]) -> Arc<SoftBodySharedSettings> {
    let mut settings = SoftBodySharedSettings::default();
    for i in 0..num_vertices {
        let position = Float3 { x: i as f32, y: 0.0, z: 0.0 };
        settings.vertices.push(SoftBodySharedSettingsVertex::new(position, Float3::default(), 0.5));
    }
    settings.add_face(Face::new(0, 1, 2, 0));
    settings.edge_constraints = (0..num_vertices / 2).map(|i| Edge::new(2 * i, 2 * i + 1, 0.0)).collect();
    settings.update_groups =
        edge_ends.iter().map(|&edge_end_index| UpdateGroup { edge_end_index, ..UpdateGroup::default() }).collect();
    Arc::new(settings)
}

fn creation() -> SoftBodyCreationSettings {
    let rotation = Quat::rotation(Vec3::axis_z(), std::f32::consts::FRAC_PI_2);
    SoftBodyCreationSettings::new(settings(4, &[2]), RVec3::new(0.0, 5.0, 0.0), rotation, ObjectLayer(0))
}

#[test]
fn create_and_read() {
    let system = system();
    let bodies = system.get_body_interface();
    let id = bodies.create_and_add_soft_body(&creation(), EActivation::Activate).unwrap();
    assert_eq!(system.get_body_stats().num_soft_bodies, 1);
    assert_eq!(system.get_num_active_bodies(EBodyType::SoftBody), 1);
    let lock = system.get_body_lock_interface().read(id).unwrap();
    let body = lock.body();
    assert!(body.is_soft_body() && body.is_dynamic());
    assert_eq!(body.get_inverse_mass(), 1.0 / 8.0);
    // The vertices are on a line, so C++ has no limit for the rotation around it
    let inertia = body.get_inverse_inertia_diagonal();
    assert!((0..3).any(|i| inertia[i].is_infinite()));
    // The rotation is in the vertices
    assert_eq!(body.get_rotation(), Quat::identity());
    let motion = body.get_soft_body().unwrap();
    assert!(motion.get_vertex(3).position.is_close(Vec3::new(0.0, 3.0, 0.0), 1.0e-10));
    assert_eq!(body.get_shape().get_local_bounds(), motion.get_local_bounds());
    assert_eq!(body.get_shape().get_sub_shape_id_bits_recursive(), 0);
    assert_eq!(body.get_world_space_bounds().max.get_y(), 8.0);
    let again = body.get_soft_body_creation_settings().unwrap();
    assert_eq!((again.num_iterations, again.position), (5, RVec3::new(0.0, 5.0, 0.0)));
    assert!(again.make_rotation_identity && Arc::ptr_eq(&again.settings.unwrap(), motion.get_settings()));
    drop(lock);
    assert_eq!(system.update(1.0 / 60.0, 2, &jobs()), EPhysicsUpdateError::NONE);
}

fn jobs() -> Arc<dyn rustyjolt_core::JobSystem> {
    Arc::new(JobSystemSingleThreaded)
}

#[test]
fn a_snapshot_keeps_its_values_during_a_write() {
    let mut body = Body::new_soft(&creation(), &Layers).unwrap();
    let before = body.as_ref().get_soft_body().unwrap();
    let mut body_mut = body.as_mut();
    let mut motion = body_mut.get_soft_body_mut().unwrap();
    motion.set_pressure(2.0);
    motion.get_vertex_mut(0).inv_mass = 0.0;
    drop(motion);
    assert_eq!((before.get_pressure(), before.get_vertex(0).inv_mass), (0.0, 0.5));
    assert_eq!(body_mut.as_ref().get_soft_body().unwrap().get_pressure(), 2.0);
    // A kinematic vertex gives an infinite mass
    body_mut.calculate_soft_body_mass_and_inertia();
    assert_eq!(body_mut.as_ref().get_inverse_mass(), 0.0);
}

#[test]
fn wrong_settings() {
    type Change = fn(&mut SoftBodyCreationSettings);
    let changes: [Change; 6] = [
        |s| s.settings = None,
        |s| s.settings = Some(Arc::default()),
        |s| s.settings = Some(settings(4, &[])),
        |s| s.num_iterations = 0,
        |s| s.vertex_radius = -1.0,
        |s| s.pressure = f32::NAN,
    ];
    for change in changes {
        let mut wrong = creation();
        change(&mut wrong);
        let error = Body::new_soft(&wrong, &Layers).err().unwrap();
        assert!(matches!(error, CreateBodyError::SoftBody(_) | CreateBodyError::NotFinite));
    }
}

#[test]
fn a_shape_of_a_soft_body_cannot_be_restored() {
    let shape = Body::new_soft(&creation(), &Layers).unwrap().as_ref().get_shape().clone();
    let mut bytes = Vec::new();
    shape.save_binary_state(&mut bytes).unwrap();
    let mut bytes = bytes.as_slice();
    let mut stream = rustyjolt_stream::StreamIn::without_factory(&mut bytes);
    assert!(Shape::restore_from_binary_state(&mut stream).is_err());
}

#[test]
fn layout_gives_each_parallel_group_a_chunk() {
    // Two parallel groups of one edge and the last group with the rest
    let layout = Layout::new(&settings(600, &[1, 2, 300]));
    assert_eq!(layout.address[..5], [0, 1, 1 << 8, (1 << 8) | 1, 2 << 8]);
    assert_eq!(layout.chunk_len[..], [2, 2, 256, 256, 84]);
    assert_eq!(layout.address[599], (4 << 8) | 83);
    assert_eq!(layout.rods[..], [0..0, 0..0, 0..0]);
}
