// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Compares with C++. See `oracle/src/PhysSoftBodyStream.cpp`.

use rustyjolt_math::*;
use rustyjolt_physics::soft_body::{
    DihedralBend, EBendType, ELRAType, Edge, Face, InvBind, LRA, RodBendTwist, RodStretchShear, SkinWeight, Skinned,
    SoftBodyCreationSettings, SoftBodySharedSettings, SoftBodySharedSettingsVertex, VertexAttributes, Volume,
};
use rustyjolt_physics::*;
use rustyjolt_stream::*;
use rustyjolt_testkit::{Golden, In, Out};
use std::sync::Arc;

/// The bytes of the oracle: their number, then the words.
fn read_bytes(i: &mut In) -> Vec<u8> {
    let length = i.u32() as usize;
    let mut bytes: Vec<u8> = (0..length.div_ceil(4)).flat_map(|_| i.u32().to_le_bytes()).collect();
    bytes.truncate(length);
    bytes
}

fn write_bytes(o: &mut Out, bytes: &[u8]) {
    o.u32(bytes.len() as u32);
    for chunk in bytes.chunks(4) {
        let mut word = [0; 4];
        word[..chunk.len()].copy_from_slice(chunk);
        o.u32(u32::from_le_bytes(word));
    }
}

fn save(value: &impl BinaryState) -> Vec<u8> {
    let mut bytes = Vec::new();
    value.save_binary_state(&mut bytes).unwrap();
    bytes
}

fn factory() -> Factory {
    let mut factory = Factory::default();
    for class in [
        SoftBodyCreationSettings::RTTI,
        SoftBodySharedSettings::RTTI,
        SoftBodySharedSettingsVertex::RTTI,
        Face::RTTI,
        Edge::RTTI,
        DihedralBend::RTTI,
        Volume::RTTI,
        InvBind::RTTI,
        SkinWeight::RTTI,
        Skinned::RTTI,
        LRA::RTTI,
        RodStretchShear::RTTI,
        RodBendTwist::RTTI,
        PhysicsMaterialBase::RTTI,
        PhysicsMaterialSimple::RTTI,
        GroupFilterTable::RTTI,
    ] {
        assert!(factory.register(class));
    }
    factory
}

/// Writes an object as text, and again after reading it.
fn write_text<T: SerializableObject + HasRTTI + 'static>(o: &mut Out, object: &T) {
    let (mut bytes, mut again) = (Vec::new(), Vec::new());
    write_object(object, EStreamType::Text, &mut bytes).unwrap();
    write_object(&*read_object::<T>(&bytes, &factory()).unwrap(), EStreamType::Text, &mut again).unwrap();
    assert_eq!(bytes, again);
    write_bytes(o, &bytes);
}

/// `sValue` of the oracle.
fn value(i: &mut In) -> f32 {
    match i.u32() {
        0 => -0.0,
        1 => 1.0e-40,
        2 => f32::MAX,
        _ => i.f32(),
    }
}

fn float3(i: &mut In) -> Float3 {
    let [x, y, z] = std::array::from_fn(|_| value(i));
    Float3::new(x, y, z)
}

fn quat(i: &mut In) -> Quat {
    let [x, y, z, w] = std::array::from_fn(|_| value(i));
    Quat::new(x, y, z, w)
}

fn list<T>(i: &mut In, element: impl FnMut(&mut In) -> T) -> Vec<T> {
    let mut element = element;
    (0..i.u32()).map(|_| element(i)).collect()
}

/// `sLists` of the oracle.
fn lists(i: &mut In) -> SoftBodySharedSettings {
    let mut s = SoftBodySharedSettings::default();
    s.vertices = list(i, |i| SoftBodySharedSettingsVertex::new(float3(i), float3(i), value(i)));
    s.faces = list(i, |i| {
        let [a, b, c, m] = i.u32s();
        Face::new(a, b, c, m)
    });
    s.edge_constraints = list(i, |i| Edge { vertex: i.u32s(), rest_length: value(i), compliance: value(i) });
    s.dihedral_bend_constraints =
        list(i, |i| DihedralBend { vertex: i.u32s(), compliance: value(i), initial_angle: value(i) });
    s.volume_constraints = list(i, |i| Volume { vertex: i.u32s(), six_rest_volume: value(i), compliance: value(i) });
    s.skinned_constraints = list(i, |i| {
        let mut k = Skinned::new(i.u32(), value(i), value(i), value(i));
        for w in &mut k.weights {
            *w = SkinWeight::new(i.u32(), value(i));
        }
        k
    });
    s.inv_bind_matrices = list(i, |i| {
        let joint = i.u32();
        let [a, b, c, d] = std::array::from_fn(|_| {
            let [x, y, z, w] = std::array::from_fn(|_| value(i));
            Vec4::new(x, y, z, w)
        });
        InvBind::new(joint, Mat44::new(a, b, c, d))
    });
    s.lra_constraints = list(i, |i| LRA { vertex: i.u32s(), max_distance: value(i) });
    s.rod_stretch_shear_constraints = list(i, |i| RodStretchShear {
        vertex: i.u32s(),
        length: value(i),
        inv_mass: value(i),
        compliance: value(i),
        bishop: quat(i),
    });
    s.rod_bend_twist_constraints = list(i, |i| RodBendTwist { rod: i.u32s(), compliance: value(i), omega0: quat(i) });
    s
}

fn restore(bytes: &[u8]) -> SoftBodySharedSettings {
    let mut reader = bytes;
    let mut settings = SoftBodySharedSettings::default();
    settings.restore_binary_state(&mut StreamIn::without_factory(&mut reader)).unwrap();
    assert!(reader.is_empty());
    settings
}

fn creation(i: &mut In, o: &mut Out) {
    let mut lists = SoftBodySharedSettings::default();
    lists.vertices.push(SoftBodySharedSettingsVertex::new(float3(i), float3(i), value(i)));
    let [x, y, z, a, b, c, d] = i.f32s();
    let mut settings = SoftBodyCreationSettings {
        position: RVec3::zero() + Vec3::new(x, y, z),
        rotation: Quat::new(a, b, c, d),
        ..Default::default()
    };
    let [high, low] = i.u32s();
    settings.user_data = u64::from(high) << 32 | u64::from(low);
    settings.object_layer = ObjectLayer(i.u32() as u16);
    let [group_id, sub_group_id] = i.u32s();
    let filter = (i.u32() == 0).then(|| Arc::new(GroupFilterTable::new(i.u32())) as Arc<dyn GroupFilter>);
    settings.collision_group = CollisionGroup { group_filter: filter, group_id, sub_group_id };
    settings.num_iterations = i.u32();
    settings.linear_damping = value(i);
    settings.max_linear_velocity = value(i);
    settings.restitution = value(i);
    settings.friction = value(i);
    settings.pressure = value(i);
    settings.gravity_factor = value(i);
    settings.vertex_radius = value(i);
    settings.update_position = i.u32() != 0;
    settings.make_rotation_identity = i.u32() != 0;
    settings.allow_sleeping = i.u32() != 0;
    settings.faces_double_sided = i.u32() != 0;
    settings.settings = Some(Arc::new(lists));
    if i.u32() == 0 {
        write_text(o, &settings);
    }

    i.u32(); // The seed of the oracle
    settings.settings = Some(Arc::new(restore(&read_bytes(i))));
    write_bytes(o, &save(&settings));
    let mut bytes = Vec::new();
    let (mut shared, mut materials, mut filters) = Default::default();
    let stream = &mut bytes;
    for _ in 0..2 {
        settings.save_with_children(stream, Some(&mut shared), Some(&mut materials), Some(&mut filters)).unwrap();
    }
    settings.save_with_children(stream, None, Some(&mut materials), Some(&mut filters)).unwrap();
    settings.save_with_children(stream, Some(&mut shared), None, None).unwrap();
    write_bytes(o, &bytes);

    // And back, to the same bytes
    let factory = factory();
    let (mut reader, mut again) = (bytes.as_slice(), Vec::new());
    let mut stream = StreamIn::new(&mut reader, &factory);
    let (mut shared, mut materials, mut filters) = Default::default();
    let restored: Vec<_> = (0..4)
        .map(|_| {
            SoftBodyCreationSettings::restore_with_children(&mut stream, &mut shared, &mut materials, &mut filters)
                .unwrap()
        })
        .collect();
    assert!(reader.is_empty());
    let (mut shared, mut materials, mut filters) = Default::default();
    for (index, settings) in restored.iter().enumerate() {
        let maps = (index != 2).then_some(&mut shared);
        let materials = (index != 3).then_some(&mut materials);
        let filters = (index != 3).then_some(&mut filters);
        settings.save_with_children(&mut again, maps, materials, filters).unwrap();
    }
    assert_eq!(again, bytes);
}

#[test]
fn soft_body_stream() {
    let golden = Golden::load("phys.soft_body_stream");
    golden.check("lists", |i, o| {
        let built = lists(i);
        if i.u32() == 0 {
            write_text(o, &built);
        }
        // The normals and the groups are private: they are only in the bytes
        for size in [1, 7] {
            for _ in 0..i.u32() * size {
                i.u32();
            }
        }
        let bytes = read_bytes(i);
        let restored = restore(&bytes);
        assert_eq!(restored.vertices, built.vertices);
        assert_eq!(restored.faces, built.faces);
        assert_eq!(restored.edge_constraints, built.edge_constraints);
        assert_eq!(restored.dihedral_bend_constraints, built.dihedral_bend_constraints);
        assert_eq!(restored.volume_constraints, built.volume_constraints);
        assert_eq!(restored.skinned_constraints, built.skinned_constraints);
        assert_eq!(restored.inv_bind_matrices, built.inv_bind_matrices);
        assert_eq!(restored.lra_constraints, built.lra_constraints);
        assert_eq!(restored.rod_stretch_shear_constraints, built.rod_stretch_shear_constraints);
        assert_eq!(restored.rod_bend_twist_constraints, built.rod_bend_twist_constraints);
        assert_eq!(save(&restored), bytes);
    });
    golden.check("made", |i, o| {
        i.u32(); // The seed of the oracle
        let bytes = read_bytes(i);
        let settings = restore(&bytes);
        assert_eq!(settings.validate(), Ok(()));
        assert_eq!(save(&settings), bytes);
        o.u32(settings.vertices.len() as u32);
        // The number of groups is not public: it follows the normals and the LRA constraints in the stream
        let size = |list: usize, element: usize| 4 + list * element;
        let mut at = size(settings.vertices.len(), 28) + size(settings.faces.len(), 16);
        at += size(settings.edge_constraints.len(), 16) + size(settings.dihedral_bend_constraints.len(), 24);
        at += size(settings.volume_constraints.len(), 24) + size(settings.skinned_constraints.len(), 52);
        let normals = u32::from_le_bytes(bytes[at..at + 4].try_into().unwrap());
        at += size(normals as usize, 4) + size(settings.lra_constraints.len(), 12);
        o.u32(u32::from_le_bytes(bytes[at..at + 4].try_into().unwrap()));
    });
    golden.check("materials", |i, o| {
        i.u32(); // The seed of the oracle
        i.u32(); // The colors are in the bytes
        i.u32();
        let bytes = read_bytes(i);
        let factory = factory();
        let mut reader = bytes.as_slice();
        let mut stream = StreamIn::new(&mut reader, &factory);
        let (mut shared, mut materials) = Default::default();
        let [a, again, b] = std::array::from_fn(|_| {
            SoftBodySharedSettings::restore_with_materials(&mut stream, &mut shared, &mut materials).unwrap().unwrap()
        });
        assert!(Arc::ptr_eq(&a, &again) && !Arc::ptr_eq(&a, &b));
        assert!(
            a.materials[1].is_none() && Arc::ptr_eq(a.materials[0].as_ref().unwrap(), b.materials[1].as_ref().unwrap())
        );
        assert!(reader.is_empty());

        let mut saved = Vec::new();
        let (mut shared, mut materials) = Default::default();
        for settings in [a, again, b] {
            settings.save_with_materials(&mut saved, &mut shared, &mut materials).unwrap();
        }
        assert_eq!(saved, bytes);
        o.u32(shared.len() as u32);
        o.u32(materials.len() as u32);
    });
    golden.check("creation", creation);
}

/// The length and the FNV-1a hash of bytes.
fn hash(o: &mut Out, bytes: &[u8]) {
    o.u32(bytes.len() as u32);
    o.u32(bytes.iter().fold(0x811c_9dc5, |hash, &b| (hash ^ u32::from(b)).wrapping_mul(0x0100_0193)));
}

/// `unusual` of the oracle.
fn unusual(i: &mut In, o: &mut Out) {
    let mut s = SoftBodySharedSettings::default();
    let [nx, nz] = i.u32s();
    let large = i.u32() == 0;
    let spacing = i.f32() * if large { 3.0e15 } else { 1.0 };
    for z in 0..nz {
        for x in 0..nx {
            let inv_mass = if i.u32() == 0 { 0.0 } else { i.f32() };
            let position = Float3::new(x as f32 * spacing, 0.0, z as f32 * spacing);
            s.vertices.push(SoftBodySharedSettingsVertex::new(position, Float3::default(), inv_mass));
        }
    }
    for z in 0..nz - 1 {
        for x in 0..nx - 1 {
            let v = x + z * nx;
            s.add_face(Face::new(v, v + nx, v + nx + 1, 0));
            s.add_face(Face::new(v, v + nx + 1, v + 1, 0));
        }
    }
    let [compliance, shear, bend] = i.f32s();
    let lra = [ELRAType::None, ELRAType::EuclideanDistance, ELRAType::GeodesicDistance][i.u32() as usize];
    let a = VertexAttributes::new(compliance, shear, bend, lra, i.f32());
    let bend = [EBendType::None, EBendType::Distance, EBendType::Dihedral][i.u32() as usize];
    s.create_constraints(&[a], bend, 0.1).unwrap();
    for r in 0..nx - 1 {
        s.rod_stretch_shear_constraints.push(RodStretchShear::new(r, r + 1, i.f32()));
    }
    for r in 0..nx - 2 {
        s.rod_bend_twist_constraints.push(RodBendTwist::new(r, r + 1, i.f32()));
    }
    s.calculate_rod_properties().unwrap();
    for rod in &mut s.rod_stretch_shear_constraints {
        let [x, y, z, w] = i.f32s();
        rod.bishop = Quat::new(x, y, z, w);
    }
    if i.u32() == 0 {
        let position = Float3::new(-1.0, 0.0, 0.0);
        s.vertices.push(SoftBodySharedSettingsVertex::new(position, Float3::default(), 1.0));
    }
    s.optimize().unwrap();
    assert_eq!(s.validate(), Ok(()));
    hash(o, &save(&s));
}

#[test]
fn soft_body_accepted() {
    let golden = Golden::load("phys.soft_body_accepted");
    golden.check("unoptimized", |i, o| {
        i.u32(); // The seed of the oracle
        let bytes = read_bytes(i);
        let factory = factory();
        let mut reader = bytes.as_slice();
        let mut stream = StreamIn::new(&mut reader, &factory);
        let (mut shared, mut materials) = Default::default();
        let restored = SoftBodySharedSettings::restore_with_materials(&mut stream, &mut shared, &mut materials);
        let mut settings = restored.unwrap().unwrap();
        assert!(reader.is_empty());
        Arc::make_mut(&mut settings).optimize().unwrap();
        assert_eq!(settings.validate(), Ok(()));
        hash(o, &save(&*settings));
    });
    golden.check("unusual", unusual);
    golden.check("normals", |i, o| {
        let mut s = SoftBodySharedSettings::default();
        for v in 0..3 {
            let position = Float3::new(v as f32, (v * v) as f32, 0.0);
            s.vertices.push(SoftBodySharedSettingsVertex::new(position, Float3::default(), 1.0));
            s.skinned_constraints.push(Skinned::new(v, 1.0, 1.0, 1.0));
        }
        s.faces = vec![Face::new(0, 1, 2, 0); i.u32() as usize];
        s.calculate_skinned_constraint_normals().unwrap();
        s.skinned_constraints.iter().for_each(|k| o.u32(k.normal_info));
        hash(o, &save(&s));
    });
}
