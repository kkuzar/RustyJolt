// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The connection of soft bodies with bodies and shapes. The groups are set by hand, without `optimize`.

use super::layout::Layout;
use super::shared_settings::UpdateGroup;
use crate::soft_body::{Edge, Face, SoftBodyCreationSettings, SoftBodySharedSettings, SoftBodySharedSettingsVertex};
use crate::*;
use rustyjolt_core::JobSystemSingleThreaded;
use rustyjolt_math::{Float3, Quat, RMat44, RVec3, Vec3};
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
    assert!(layout.chunks.iter().map(|vertices| vertices.len()).eq([2, 2, 256, 256, 84]));
    assert_eq!(layout.address[599], (4 << 8) | 83);
    assert_eq!(layout.rods[..], [0..0, 0..0, 0..0]);
}

/// New settings set every value of the body again, and the settings of the body give them back.
#[test]
fn reapplied_settings() {
    let mut first = creation();
    (first.linear_damping, first.max_linear_velocity) = (0.25, 7.0);
    (first.restitution, first.friction, first.gravity_factor) = (0.5, 0.75, 2.0);
    (first.pressure, first.vertex_radius, first.num_iterations) = (3.0, 0.125, 9);
    (first.user_data, first.object_layer) = (42, ObjectLayer(3));
    first.collision_group = CollisionGroup { group_filter: None, group_id: 4, sub_group_id: 5 };
    (first.update_position, first.allow_sleeping, first.faces_double_sided) = (false, false, true);

    let system = system();
    let bodies = system.get_body_interface();
    let id = bodies.create_soft_body(&creation()).unwrap();
    // Other values, which the settings must replace
    bodies.set_motion_quality(id, EMotionQuality::LinearCast);
    assert!(system.get_body_lock_interface().read(id).unwrap().body().get_allow_sleeping());
    let mut lock = system.get_body_lock_interface().write(id).unwrap();
    let mut body_mut = lock.body();
    body_mut.as_step().set_linear_velocity(Vec3::replicate(1.0));
    body_mut.as_step().set_angular_velocity(Vec3::replicate(1.0));
    body_mut.as_step().set_angular_damping(0.5);
    body_mut.as_step().set_max_angular_velocity(1.0);
    body_mut.apply_soft_body_creation_settings(&first, &Layers).unwrap();

    let body = body_mut.as_ref();
    assert_eq!((body.get_linear_velocity(), body.get_angular_velocity()), (Vec3::zero(), Vec3::zero()));
    assert_eq!((body.get_angular_damping(), body.get_max_angular_velocity()), (0.0, f32::MAX));
    assert_eq!(body.get_motion_quality(), EMotionQuality::Discrete);
    assert!(!body.get_allow_sleeping());

    let again = body.get_soft_body_creation_settings().unwrap();
    assert_eq!((again.linear_damping, again.max_linear_velocity), (0.25, 7.0));
    assert_eq!((again.restitution, again.friction, again.gravity_factor), (0.5, 0.75, 2.0));
    assert_eq!((again.pressure, again.vertex_radius, again.num_iterations), (3.0, 0.125, 9));
    assert_eq!((again.user_data, again.object_layer), (42, ObjectLayer(3)));
    assert!(again.collision_group == first.collision_group);
    assert_eq!((again.position, again.rotation), (first.position, Quat::identity()));
    assert!(!again.update_position && !again.allow_sleeping && again.faces_double_sided);
    assert!(Arc::ptr_eq(&again.settings.unwrap(), &first.settings.unwrap()));
}

/// After an error of a restore the body is as before, so that the bounding box belongs to the position.
#[test]
fn a_wrong_state_changes_nothing() {
    let system = system();
    let bodies = system.get_body_interface();
    let id = bodies.create_and_add_soft_body(&creation(), EActivation::Activate).unwrap();
    let state = || {
        let mut state = StateRecorder::default();
        system.get_body_lock_interface().read(id).unwrap().body().save_state(&mut state).unwrap();
        state
    };
    let before = state();
    let good = before.get_data().to_vec();
    // The position is first. 4 vertices and the two bounds are last.
    let mut moved = good.clone();
    moved[..4].copy_from_slice(&f32::to_le_bytes(100.0));
    let soft_body = good.len() - 4 * 24 - 48;
    let wrong = |at: usize, value: f32| {
        let mut bytes = moved.clone();
        bytes[at..at + 4].copy_from_slice(&value.to_le_bytes());
        bytes
    };
    let mut states = vec![moved[..good.len() - 1].to_vec()];
    for value in [f32::NAN, f32::INFINITY] {
        // A position, a velocity, the local and the predicted bounds
        let places = [soft_body, soft_body + 12 + 8, good.len() - 48, good.len() - 4];
        states.extend(places.map(|at| wrong(at, value)));
    }
    for bytes in states {
        let mut recorder = StateRecorder::default();
        std::io::Write::write_all(&mut recorder, &bytes).unwrap();
        let mut lock = system.get_body_lock_interface().write(id).unwrap();
        assert!(lock.body().restore_state(&mut recorder).is_err());
        drop(lock);
        assert!(state().is_equal(&before));
        system.get_body_lock_interface().read(id).unwrap().body().validate_cached_bounds();
    }
    assert_eq!(system.update(1.0 / 60.0, 1, &jobs()), EPhysicsUpdateError::NONE);
}

/// C++ does not change the shape of a soft body; it has the state of the body.
#[test]
fn a_soft_body_keeps_its_shape() {
    let system = system();
    let bodies = system.get_body_interface();
    let id = bodies.create_and_add_soft_body(&creation(), EActivation::DontActivate).unwrap();
    let before = bodies.get_shape(id).unwrap();
    let sphere = SphereShape::new(1.0, None).unwrap();
    assert!(bodies.set_shape(id, sphere.into(), true, EActivation::Activate).is_ok());
    assert!(bodies.get_shape(id).unwrap().ptr_eq(&before));
    assert_eq!(system.get_num_active_bodies(EBodyType::SoftBody), 0);

    let mut body = Body::new_soft(&creation(), &Layers).unwrap();
    let before = body.as_ref().get_shape().clone();
    let sphere = SphereShape::new(1.0, None).unwrap();
    assert!(body.as_mut().set_shape_internal(sphere.into(), true).is_ok());
    assert!(body.as_ref().get_shape().ptr_eq(&before) && body.as_ref().get_inverse_mass() == 1.0 / 8.0);
    body.as_mut().apply_soft_body_creation_settings(&creation(), &Layers).unwrap();
}

/// The update reads this flag: only after a skin step are the previous positions of the skinned vertices those of a
/// step before.
#[test]
fn skin_vertices_makes_the_previous_positions_valid() {
    let mut body = Body::new_soft(&creation(), &Layers).unwrap();
    let mut body_mut = body.as_mut();
    let mut motion = body_mut.get_soft_body_mut().unwrap();
    assert!(!motion.skin_state_previous_position_valid);
    motion.skin_vertices(RMat44::identity(), &[], true).unwrap();
    assert!(motion.skin_state_previous_position_valid);
    assert!(!motion.get_vertex(0).has_contact());
}

/// C++ `SoftBodyShape::Draw`: the faces in the color of the call, without the scale.
#[cfg(feature = "debug-renderer")]
#[test]
fn draw_shape() {
    use rustyjolt_debug::{Command, DebugRendererRecorder};
    use rustyjolt_math::Color;

    let system = system();
    let id = system.get_body_interface().create_and_add_soft_body(&creation(), EActivation::Activate).unwrap();
    let shape = system.get_body_interface().get_shape(id).unwrap();
    let recorder = DebugRendererRecorder::default();
    let com = RMat44::translation(RVec3::new(1.0, 2.0, 3.0));
    let switches = rustyjolt_debug::DrawSwitches::default();
    let settings = ShapeDrawSettings { color: Color::RED, use_material_colors: true, wireframe: true, switches };
    shape.draw(&recorder, com, Vec3::replicate(2.0), &settings);
    recorder.end_frame();
    let bytes = recorder.take_bytes();
    let Some(Command::EndFrame(frame)) = Command::read(&mut bytes.as_slice()).unwrap() else { panic!("one frame") };
    let soft_body = shape.as_soft_body().unwrap().snapshot();
    let expected = [0, 1, 2].map(|i| com * soft_body.get_vertices()[i].position);
    assert_eq!(frame.triangles.len(), 1);
    assert_eq!(frame.triangles[0].vertices, expected);
    assert_eq!(frame.triangles[0].color, Color::RED);
}

/// The skinned positions are where the last skin step put them, also when the body is now somewhere else.
#[cfg(feature = "debug-renderer")]
#[test]
fn draw_skin_constraints_where_the_skin_was() {
    use super::ESoftBodyConstraintColor;
    use crate::soft_body::{InvBind, SkinWeight, Skinned};
    use rustyjolt_debug::{Command, DebugRendererRecorder};
    use rustyjolt_math::{Color, Mat44};

    let mut settings = settings(3, &[1]);
    let parts = Arc::get_mut(&mut settings).unwrap();
    let mut skinned = Skinned::new(1, 1.0, 1.0, 1.0);
    skinned.weights[0] = SkinWeight::new(0, 1.0);
    parts.skinned_constraints.push(skinned);
    parts.inv_bind_matrices.push(InvBind::new(0, Mat44::identity()));
    parts.update_groups[0].skinned_end_index = 1;
    let creation = SoftBodyCreationSettings::new(settings, RVec3::zero(), Quat::identity(), ObjectLayer(0));
    let mut body = Body::new_soft(&creation, &Layers).unwrap();
    let mut body_mut = body.as_mut();
    let mut motion = body_mut.get_soft_body_mut().unwrap();
    let skin = RMat44::translation(RVec3::new(10.0, 0.0, 0.0));
    motion.skin_vertices(skin, &[Mat44::identity()], true).unwrap();

    let recorder = DebugRendererRecorder::default();
    motion.draw_skin_constraints(&recorder, RMat44::identity(), ESoftBodyConstraintColor::ConstraintType);
    recorder.end_frame();
    let bytes = recorder.take_bytes();
    let Some(Command::EndFrame(frame)) = Command::read(&mut bytes.as_slice()).unwrap() else { panic!("one frame") };
    let position = motion.get_vertex(1).position;
    // The arrow, and the line to the vertex
    let line = frame.lines.iter().find(|line| line.color == Color::BLUE).unwrap();
    assert_eq!((line.from, line.to), (skin * position, RMat44::identity() * position));
    let tip = skin * (position + 0.1 * motion.skin_state[1].normal);
    let arrow = &frame.lines[0];
    assert_eq!((arrow.from, arrow.to, arrow.color), (skin * position, tip, Color::ORANGE));
}
