// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Goldens of the ragdoll settings.
#![cfg_attr(not(feature = "double-precision"), allow(clippy::useless_conversion))] // `Real` is `f32`

use super::vec3;
use rustyjolt_core::{HASH_SEED, hash_bytes};
use rustyjolt_math::*;
use rustyjolt_physics::*;
use rustyjolt_stream::*;
use rustyjolt_testkit::{Golden, In, Out};
use std::sync::Arc;

fn put_bytes(o: &mut Out, mut bytes: Vec<u8>) {
    o.u32(bytes.len() as u32);
    bytes.resize(bytes.len().next_multiple_of(4), 0);
    bytes.as_chunks::<4>().0.iter().for_each(|c| o.u32(u32::from_le_bytes([c[0], c[1], c[2], c[3]])));
}

fn bytes(i: &mut In) -> Vec<u8> {
    let length = i.u32() as usize;
    let mut bytes: Vec<u8> = (0..length.div_ceil(4)).flat_map(|_| i.u32().to_le_bytes()).collect();
    bytes.truncate(length);
    bytes
}

fn rotation(i: &mut In) -> Quat {
    let [x, y, z, w] = i.f32s();
    Quat::new(x, y, z, w)
}

/// A rotation with a translation, as `In::Transform` of the oracle records it.
fn transform(i: &mut In) -> Mat44 {
    let rotation = rotation(i);
    Mat44::rotation_translation(rotation, vec3(i))
}

fn factory() -> Factory {
    let mut factory = Factory::default();
    for rtti in [
        RagdollSettings::RTTI,
        BoxShapeSettings::RTTI,
        SphereShapeSettings::RTTI,
        CapsuleShapeSettings::RTTI,
        TaperedCapsuleShapeSettings::RTTI,
        StaticCompoundShapeSettings::RTTI,
        RotatedTranslatedShapeSettings::RTTI,
        SwingTwistConstraintSettings::RTTI,
        HingeConstraintSettings::RTTI,
        DistanceConstraintSettings::RTTI,
        GroupFilterTable::RTTI,
    ] {
        assert!(factory.register(rtti));
    }
    factory
}

fn binary(settings: &RagdollSettings, save_shapes: bool, save_group_filter: bool) -> Vec<u8> {
    let mut bytes = Vec::new();
    settings.save_binary_state(&mut bytes, save_shapes, save_group_filter).unwrap();
    bytes
}

fn text(settings: &RagdollSettings) -> Vec<u8> {
    let mut bytes = Vec::new();
    write_object(settings, EStreamType::Text, &mut bytes).unwrap();
    bytes
}

fn restore(mut bytes: &[u8]) -> RagdollSettings {
    let factory = factory();
    let settings = RagdollSettings::restore_from_binary_state(&mut StreamIn::new(&mut bytes, &factory)).unwrap();
    assert!(bytes.is_empty());
    settings
}

fn derived(o: &mut Out, settings: &RagdollSettings) {
    let priority = |c: &Arc<dyn TwoBodyConstraintSettings>| c.base().constraint_priority;
    settings.parts.iter().for_each(|p| o.u32(p.to_parent.as_ref().map_or(!0, priority)));
    settings.additional_constraints.iter().for_each(|c| o.u32(priority(c.constraint.as_ref().unwrap())));
    settings.parts.iter().for_each(|p| o.u32(p.body.collision_group.sub_group_id));
    let filter = settings.parts[0].body.collision_group.group_filter.clone().unwrap();
    let filter = dynamic_cast::<GroupFilterTable>(filter.as_object()).unwrap();
    let n = settings.parts.len() as u32;
    for i in 0..n {
        (i + 1..n).for_each(|j| o.bool(filter.is_collision_enabled(i, j)));
    }
}

fn masses(o: &mut Out, settings: &RagdollSettings) {
    for part in &settings.parts {
        o.u32(part.body.override_mass_properties as u32);
        o.f32(part.body.mass_properties_override.mass);
        let inertia = part.body.mass_properties_override.inertia;
        (0..4).for_each(|c| (0..4).for_each(|r| o.f32(inertia.get_column4(c)[r])));
    }
}

fn random(i: &mut In) -> RagdollSettings {
    let mut skeleton = Skeleton::default();
    let n = i.i32();
    for j in 0..n {
        let parent = if j == 0 || i.i32() == 0 { -1 } else { i.i32() };
        skeleton.add_joint_with_parent(&char::from(b'a' + j as u8).to_string(), parent);
    }
    let mut settings = RagdollSettings::default();
    settings.skeleton = Some(Arc::new(skeleton));
    for j in 0..n as usize {
        let shape = i.i32();
        let [a, b, c] = [i.f32(), i.f32(), i.f32()];
        let shape: Shape = match shape {
            0 => BoxShape::new(Vec3::new(a, b, c), 0.05, None).unwrap().into(),
            1 => SphereShape::new(a, None).unwrap().into(),
            _ => CapsuleShape::new(a, b, None).unwrap().into(),
        };
        let mut body = BodyCreationSettings::default();
        body.set_shape(shape);
        body.position = RVec3::from(vec3(i));
        body.motion_type = if i.i32() == 0 { EMotionType::Static } else { EMotionType::Dynamic };
        body.override_mass_properties = match i.i32() {
            0 => EOverrideMassProperties::CalculateMassAndInertia,
            1 => EOverrideMassProperties::CalculateInertia,
            _ => EOverrideMassProperties::MassAndInertiaProvided,
        };
        body.inertia_multiplier = i.f32();
        let mass = i.f32();
        let diagonal = vec3(i);
        let rotation = Mat44::rotation(rotation(i));
        if body.override_mass_properties != EOverrideMassProperties::CalculateMassAndInertia {
            body.mass_properties_override.mass = mass;
        }
        if body.override_mass_properties == EOverrideMassProperties::MassAndInertiaProvided {
            let mut inertia = rotation * Mat44::scale(diagonal) * rotation.inversed_3x3();
            inertia.set_column4(3, Vec4::new(0.0, 0.0, 0.0, 1.0));
            body.mass_properties_override.inertia = inertia;
        }
        let constraint = i.i32();
        let has_parent = settings.skeleton.as_ref().unwrap().joints[j].parent_joint_index >= 0;
        let to_parent = (has_parent && constraint > 0).then(|| match constraint {
            1 => Arc::new(SwingTwistConstraintSettings::default()) as Arc<dyn TwoBodyConstraintSettings>,
            2 => Arc::new(HingeConstraintSettings::default()),
            _ => Arc::new(DistanceConstraintSettings::default()),
        });
        settings.parts.push(Part { body, to_parent });
    }
    let additional = if n > 1 { i.i32() } else { 0 };
    for _ in 0..additional {
        let a = i.i32();
        let body_idx = [a, (a + i.i32()) % n];
        let constraint: Arc<dyn TwoBodyConstraintSettings> = Arc::new(DistanceConstraintSettings::default());
        settings.additional_constraints.push(AdditionalConstraint { body_idx, constraint: Some(constraint) });
    }
    settings
}

fn derive(i: &mut In, settings: &mut RagdollSettings) {
    settings.calculate_constraint_priorities(i.u32());
    let matrices: Vec<Mat44> = settings.parts.iter().map(|_| transform(i)).collect();
    let mode = i.i32();
    let separation = i.f32();
    let matrices = (mode != 0).then_some(matrices.as_slice());
    settings.disable_parent_child_collisions(matrices, if mode == 1 { 0.0 } else { separation });
}

#[test]
fn ragdoll() {
    let golden = Golden::load("phys.ragdoll");
    golden.check("stabilize", |i, o| {
        let mut settings = random(i);
        o.bool(settings.stabilize());
        masses(o, &settings);
    });
    golden.check("derive", |i, o| {
        let mut settings = random(i);
        derive(i, &mut settings);
        derived(o, &settings);
    });
    golden.check("stream", |i, o| {
        let mut settings = random(i);
        derive(i, &mut settings);
        let (shapes, filter) = (i.i32() != 0, i.i32() != 0);
        let restored = restore(&bytes(i));
        put_bytes(o, binary(&restored, shapes, filter));
        o.u64(hash_bytes(&text(&restored), HASH_SEED));
        restored.get_body_index_to_constraint_index().iter().for_each(|&index| o.u32(index as u32));
        let pairs = restored.get_constraint_index_to_body_idx_pair();
        pairs.iter().flatten().for_each(|&part| o.u32(part as u32));
    });
    golden.check("human", |i, o| {
        let path = format!("{}/../../third_party/JoltPhysics/Assets/Human.tof", env!("CARGO_MANIFEST_DIR"));
        let loaded = read_object::<RagdollSettings>(&std::fs::read(path).unwrap(), &factory()).unwrap();
        let mut settings = restore(&binary(&loaded, true, true));
        let mut skeleton = (**settings.skeleton.as_ref().unwrap()).clone();
        skeleton.calculate_parent_joint_indices();
        settings.skeleton = Some(Arc::new(skeleton));
        o.bool(settings.stabilize());
        masses(o, &settings);
        settings.calculate_body_index_to_constraint_index();
        settings.calculate_constraint_index_to_body_idx_pair();
        settings.calculate_constraint_priorities(i.u32());
        let rest = |p: &Part| Mat44::rotation_translation(p.body.rotation, Vec3::from(p.body.position));
        let matrices: Vec<Mat44> = settings.parts.iter().map(rest).collect();
        let matrices = (i.i32() != 0).then_some(matrices.as_slice());
        settings.disable_parent_child_collisions(matrices, i.f32());
        derived(o, &settings);
        o.u64(hash_bytes(&binary(&settings, true, true), HASH_SEED));
        o.u64(hash_bytes(&text(&settings), HASH_SEED));
    });
}
