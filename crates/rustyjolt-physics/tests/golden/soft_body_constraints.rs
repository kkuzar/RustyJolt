// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Compares with C++. See `oracle/src/PhysSoftBodyConstraints.cpp`.

use rustyjolt_math::{Float3, Quat};
use rustyjolt_physics::soft_body::*;
use rustyjolt_testkit::{Golden, In, Out};

fn vertices(i: &mut In, settings: &mut SoftBodySharedSettings) {
    for _ in 0..i.u32() {
        let [x, y, z, inv_mass] = i.f32s();
        let position = Float3::new(x, y, z);
        settings.vertices.push(SoftBodySharedSettingsVertex::new(position, Float3::default(), inv_mass));
    }
}

fn list<T>(i: &mut In, f: impl FnMut(&mut In) -> T) -> Vec<T> {
    let mut f = f;
    (0..i.u32()).map(|_| f(i)).collect()
}

fn put_constraints(o: &mut Out, settings: &SoftBodySharedSettings) {
    o.u32(settings.edge_constraints.len() as u32);
    for e in &settings.edge_constraints {
        o.u32s(&e.vertex);
        o.f32s(&[e.rest_length, e.compliance]);
    }
    o.u32(settings.dihedral_bend_constraints.len() as u32);
    for b in &settings.dihedral_bend_constraints {
        o.u32s(&b.vertex);
        o.f32s(&[b.compliance, b.initial_angle]);
    }
    o.u32(settings.lra_constraints.len() as u32);
    for l in &settings.lra_constraints {
        o.u32s(&l.vertex);
        o.f32(l.max_distance);
    }
}

#[test]
fn soft_body_constraints() {
    let g = Golden::load("phys.soft_body_constraints");
    let create = |i: &mut In, o: &mut Out| {
        i.u32(); // The seed of the oracle
        let mut settings = SoftBodySharedSettings::default();
        let tolerance = i.f32();
        vertices(i, &mut settings);
        settings.faces = list(i, |i| Face::new(i.u32(), i.u32(), i.u32(), 0));
        settings.rod_stretch_shear_constraints = list(i, |i| RodStretchShear::new(i.u32(), i.u32(), 0.0));
        let attributes = list(i, |i| {
            let [compliance, shear, bend] = i.f32s();
            let lra = [ELRAType::None, ELRAType::EuclideanDistance, ELRAType::GeodesicDistance][i.u32() as usize];
            VertexAttributes::new(compliance, shear, bend, lra, i.f32())
        });
        let bend_type = [EBendType::None, EBendType::Distance, EBendType::Dihedral][i.u32() as usize];
        let (calls, scale) = (i.u32(), i.f32());
        for _ in 0..calls {
            settings.create_constraints(&attributes, bend_type, tolerance).unwrap();
            put_constraints(o, &settings);
            for v in &mut settings.vertices {
                v.position = (scale * rustyjolt_math::Vec3::from(v.position)).store_float3();
            }
        }
    };
    for function in ["create", "ties", "boundary"] {
        g.check(function, create);
    }
    g.check("lengths", |i, o| {
        i.u32();
        let mut settings = SoftBodySharedSettings::default();
        vertices(i, &mut settings);
        settings.edge_constraints = list(i, |i| Edge::new(i.u32(), i.u32(), 0.0));
        settings.lra_constraints = list(i, |i| LRA::new(i.u32(), i.u32(), 0.0));
        settings.dihedral_bend_constraints = list(i, |i| DihedralBend::new(i.u32(), i.u32(), i.u32(), i.u32(), 0.0));
        settings.volume_constraints = list(i, |i| Volume::new(i.u32(), i.u32(), i.u32(), i.u32(), 0.0));
        settings.calculate_edge_lengths().unwrap();
        settings.calculate_lra_lengths(i.f32()).unwrap();
        settings.calculate_bend_constraint_constants().unwrap();
        settings.calculate_volume_constraint_volumes().unwrap();
        put_constraints(o, &settings);
        settings.volume_constraints.iter().for_each(|v| o.f32(v.six_rest_volume));
    });
    g.check("rods", |i, o| {
        i.u32();
        let mut settings = SoftBodySharedSettings::default();
        vertices(i, &mut settings);
        settings.rod_stretch_shear_constraints = list(i, |i| {
            let mut rod = RodStretchShear::new(i.u32(), i.u32(), 0.0);
            if i.u32() != 0 {
                let [x, y, z, w] = i.f32s();
                rod.bishop = Quat::new(x, y, z, w);
            }
            rod
        });
        settings.rod_bend_twist_constraints = list(i, |i| RodBendTwist::new(i.u32(), i.u32(), 0.0));
        let put_quat = |o: &mut Out, q: Quat| o.f32s(&[q.get_x(), q.get_y(), q.get_z(), q.get_w()]);
        for _ in 0..2 {
            settings.calculate_rod_properties().unwrap();
            for r in &settings.rod_stretch_shear_constraints {
                o.u32s(&r.vertex);
                o.f32s(&[r.length, r.inv_mass]);
                put_quat(o, r.bishop);
            }
            settings.rod_bend_twist_constraints.iter().for_each(|b| put_quat(o, b.omega0));
        }
    });
}
