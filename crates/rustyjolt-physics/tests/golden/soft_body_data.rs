// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Compares with C++. See `oracle/src/PhysSoftBodyData.cpp`.

use rustyjolt_math::*;
use rustyjolt_physics::soft_body::{SoftBodyCreationSettings, SoftBodySharedSettings};
use rustyjolt_physics::*;
use rustyjolt_stream::{BinaryState, StreamIn};
use rustyjolt_testkit::{Golden, In, Out};
use std::io::Write;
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

fn vec3(i: &mut In) -> Vec3 {
    let [x, y, z] = i.f32s();
    Vec3::new(x, y, z)
}

fn quat(i: &mut In) -> Quat {
    let [x, y, z, w] = i.f32s();
    Quat::new(x, y, z, w)
}

fn put(o: &mut Out, v: Vec3) {
    o.f32s(&[v[0], v[1], v[2]]);
}

/// `sCreation` of the oracle.
fn creation(i: &mut In) -> SoftBodyCreationSettings {
    i.u32(); // The seed of the oracle
    let length = i.u32() as usize;
    let bytes: Vec<u8> = (0..length.div_ceil(4)).flat_map(|_| i.u32().to_le_bytes()).collect();
    let mut reader = &bytes[..length];
    let mut settings = SoftBodySharedSettings::default();
    settings.restore_binary_state(&mut StreamIn::without_factory(&mut reader)).unwrap();
    assert!(reader.is_empty());

    i.u32(); // The range of the position
    let [x, y, z] = i.f64s();
    let position = RVec3::new(x as Real, y as Real, z as Real);
    let mut creation = SoftBodyCreationSettings::new(Arc::new(settings), position, quat(i), ObjectLayer(0));
    creation.make_rotation_identity = i.u32() != 0;
    creation
}

fn save(body: &Body) -> StateRecorder {
    let mut state = StateRecorder::default();
    body.as_ref().save_state(&mut state).unwrap();
    state
}

/// `sPut` of the oracle. `rigid` is the number of bytes that the state of a rigid body has too.
fn put_body(o: &mut Out, body: &Body, rigid: usize) {
    let body_ref = body.as_ref();
    let motion = body_ref.get_soft_body().unwrap();
    o.f32(body_ref.get_inverse_mass());
    put(o, body_ref.get_inverse_inertia_diagonal());
    let r = body_ref.get_inertia_rotation();
    o.f32s(&[r.get_x(), r.get_y(), r.get_z(), r.get_w()]);
    o.f32(motion.get_volume());
    put(o, body_ref.get_world_space_bounds().min);
    put(o, body_ref.get_world_space_bounds().max);

    let transform = motion.get_skinned_vertex_transform();
    for c in 0..3 {
        let column = transform.get_column4(c);
        o.f32s(&[column.get_x(), column.get_y(), column.get_z(), column.get_w()]);
    }
    let translation = transform.get_translation();
    #[cfg(feature = "double-precision")]
    o.f64s(&[translation[0], translation[1], translation[2]]);
    #[cfg(not(feature = "double-precision"))]
    {
        put(o, translation);
        o.f32(transform.get_column4(3).get_w());
    }

    let state = save(body);
    let bytes = &state.get_data()[rigid..];
    o.u32(bytes.len() as u32);
    for chunk in bytes.chunks(4) {
        let mut word = [0; 4];
        word[..chunk.len()].copy_from_slice(chunk);
        o.u32(u32::from_le_bytes(word));
    }
}

/// The length of the state of a body before that of its vertices.
fn rigid_state_length() -> usize {
    let shape = BoxShape::new(Vec3::replicate(1.0), 0.05, None).unwrap();
    let motion_type = EMotionType::Dynamic;
    let settings = BodyCreationSettings::new(shape, RVec3::zero(), Quat::identity(), motion_type, ObjectLayer(0));
    save(&Body::new(&settings, &Layers).unwrap()).get_data().len()
}

fn skin(i: &mut In, body: &mut Body, hard: bool) {
    let rotation = quat(i);
    let com = RMat44::rotation_translation(rotation, RVec3::zero() + vec3(i));
    let joints: [Mat44; 3] = std::array::from_fn(|_| {
        let rotation = quat(i);
        Mat44::rotation_translation(rotation, vec3(i))
    });
    body.as_mut().get_soft_body_mut().unwrap().skin_vertices(com, &joints, hard).unwrap();
}

/// Gives a rod a new rotation and angular velocity.
fn set_rod(i: &mut In, body: &mut Body) {
    let mut body_mut = body.as_mut();
    let mut motion = body_mut.get_soft_body_mut().unwrap();
    if !motion.get_settings().rod_stretch_shear_constraints.is_empty() {
        let rod = i.u32();
        motion.set_rod_rotation(rod, quat(i));
        motion.set_rod_angular_velocity(rod, vec3(i));
    }
}

/// Gives a vertex a new position and velocity.
fn set_vertex(i: &mut In, body: &mut Body) -> u32 {
    let mut motion = body.as_mut();
    let mut motion = motion.get_soft_body_mut().unwrap();
    let index = i.u32();
    let vertex = motion.get_vertex_mut(index);
    vertex.position = vec3(i);
    vertex.velocity = vec3(i);
    index
}

#[test]
fn data() {
    let rigid = rigid_state_length();
    Golden::load("phys.soft_body_data").check("data", |i, o| {
        let settings = creation(i);
        let mut body = Body::new_soft(&settings, &Layers).unwrap();
        put_body(o, &body, rigid);

        for _ in 0..i.i32() {
            match i.u32() {
                0..=2 => {
                    let hard = i.u32() == 0;
                    skin(i, &mut body, hard);
                }
                3 => {
                    let enable = i.u32() != 0;
                    body.as_mut().get_soft_body_mut().unwrap().set_enable_skin_constraints(enable);
                    skin(i, &mut body, false);
                }
                4 => {
                    let index = set_vertex(i, &mut body);
                    let (kind, inv_mass) = (i.u32(), i.f32());
                    let inv_mass = [0.0, -inv_mass, f32::NAN, inv_mass][kind as usize];
                    let mut body_mut = body.as_mut();
                    body_mut.get_soft_body_mut().unwrap().get_vertex_mut(index).inv_mass = inv_mass;
                    body_mut.calculate_soft_body_mass_and_inertia();
                }
                5 => set_rod(i, &mut body),
                6 => {
                    let settings = creation(i);
                    body.as_mut().apply_soft_body_creation_settings(&settings, &Layers).unwrap();
                }
                _ => {
                    // Other predicted bounds, the last 6 numbers
                    let mut bytes = save(&body).get_data().to_vec();
                    bytes.truncate(bytes.len() - 24);
                    for _ in 0..6 {
                        bytes.extend(i.f32().to_le_bytes());
                    }
                    let mut state = StateRecorder::default();
                    state.write_all(&bytes).unwrap();
                    set_vertex(i, &mut body);
                    set_rod(i, &mut body);
                    skin(i, &mut body, true);
                    body.as_mut().restore_state(&mut state).unwrap();
                }
            }
            put_body(o, &body, rigid);
        }
        check_wrong_input(&mut body);
    });
}

/// Joints that are not there are an error that changes nothing, and so is a short state.
fn check_wrong_input(body: &mut Body) {
    let before = save(body);
    let mut body_mut = body.as_mut();
    let mut motion = body_mut.get_soft_body_mut().unwrap();
    let inv_bind_matrices = &motion.get_settings().inv_bind_matrices;
    if let Some(joint) = inv_bind_matrices.iter().map(|b| b.joint_index).max() {
        let joints = vec![Mat44::identity(); joint as usize];
        assert!(motion.skin_vertices(RMat44::identity(), &joints, true).is_err());
    }
    drop(motion);
    assert!(save(body).is_equal(&before));

    let mut short = StateRecorder::default();
    short.write_all(&before.get_data()[..before.get_data().len() - 1]).unwrap();
    assert!(body.as_mut().restore_state(&mut short).is_err());
}
