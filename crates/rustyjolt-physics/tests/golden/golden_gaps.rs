// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! See `oracle/src/PhysGoldenGaps.cpp`.

#[cfg(not(feature = "double-precision"))]
use super::put;
use super::{rvec3, vec3};
use rustyjolt_math::*;
use rustyjolt_physics::soft_body::Skinned;
use rustyjolt_physics::*;
use rustyjolt_testkit::{Golden, In, Out};
use std::sync::Arc;

/// One layer for all. The characters here collide with nothing.
struct Layers;

impl BroadPhaseLayerInterface for Layers {
    fn get_num_broad_phase_layers(&self) -> u32 {
        1
    }

    fn get_broad_phase_layer(&self, _layer: ObjectLayer) -> BroadPhaseLayer {
        BroadPhaseLayer(0)
    }
}

impl ObjectVsBroadPhaseLayerFilter for Layers {
    fn should_collide(&self, _layer1: ObjectLayer, _layer2: BroadPhaseLayer) -> bool {
        true
    }
}

impl ObjectLayerPairFilter for Layers {
    fn should_collide(&self, _layer1: ObjectLayer, _layer2: ObjectLayer) -> bool {
        true
    }
}

fn quat(i: &mut In) -> Quat {
    let [x, y, z, w] = i.f32s();
    Quat::new(x, y, z, w)
}

fn put_r(o: &mut Out, v: RVec3) {
    #[cfg(feature = "double-precision")]
    o.f64s(&[v[0], v[1], v[2]]);
    #[cfg(not(feature = "double-precision"))]
    put(o, v);
}

fn put_column(o: &mut Out, v: Vec4) {
    o.f32s(&[v[0], v[1], v[2], v[3]]);
}

fn put_transform(o: &mut Out, m: RMat44) {
    for column in 0..3 {
        put_column(o, m.get_column4(column));
    }
    #[cfg(feature = "double-precision")]
    put_r(o, m.get_translation());
    #[cfg(not(feature = "double-precision"))]
    put_column(o, m.get_column4(3));
}

#[test]
fn golden_gaps() {
    let golden = Golden::load("phys.golden_gaps");
    golden.check("normalize_weights", |i, o| {
        let mut skinned = Skinned::new(0, 1.0, 1.0, 1.0);
        for w in &mut skinned.weights {
            w.weight = i.f32();
        }
        skinned.normalize_weights();
        for w in &skinned.weights {
            o.f32(w.weight);
        }
    });
    golden.check("contact_points", |i, o| {
        let mut manifold = ContactManifold { base_offset: rvec3(i), ..ContactManifold::default() };
        manifold.relative_contact_points_on1.push(vec3(i));
        manifold.relative_contact_points_on2.push(vec3(i));
        put_r(o, manifold.get_world_space_contact_point_on1(0));
        put_r(o, manifold.get_world_space_contact_point_on2(0));
    });
    let system = PhysicsSystem::new(PhysicsSystemSettings {
        max_bodies: 1,
        num_body_mutexes: 0,
        max_body_pairs: 1,
        max_contact_constraints: 1,
        broad_phase_layer_interface: Arc::new(Layers),
        object_vs_broad_phase_layer_filter: Arc::new(Layers),
        object_layer_pair_filter: Arc::new(Layers),
    })
    .unwrap();
    golden.check("character_transforms", |i, o| {
        let sphere: Shape = SphereShape::new(0.5, None).unwrap().into();
        let shape = OffsetCenterOfMassShape::new(sphere, vec3(i)).unwrap();
        let mut settings = CharacterVirtualSettings { shape_offset: vec3(i), ..CharacterVirtualSettings::default() };
        settings.base.shape = Some(shape.into());
        settings.base.up = vec3(i);
        settings.character_padding = i.f32();
        let position = rvec3(i);
        let character = CharacterVirtual::new(&settings, position, quat(i), 0, &system).unwrap();
        put_r(o, character.get_center_of_mass_position());
        put_transform(o, character.get_world_transform());
        put_transform(o, character.get_center_of_mass_transform());
    });
}
