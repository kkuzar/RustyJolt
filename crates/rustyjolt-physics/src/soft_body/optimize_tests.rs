// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Compares with C++, see `oracle/src/PhysSoftBodyOptimize.cpp`. It is here and not in `tests/golden/` because the
//! update groups are private.

use crate::soft_body::*;
use rustyjolt_core::hash_combine;
use rustyjolt_math::Float3;
use rustyjolt_testkit::{Golden, In, Out, Random};
use std::collections::BTreeSet;

/// A number below `count`.
fn below(random: &mut Random, count: u32) -> u32 {
    random.bits() % count
}

fn value(random: &mut Random, range: u32) -> f32 {
    match below(random, 16) {
        0 => -0.0,
        1 => 0.0,
        _ => (below(random, range) as f32 - (range / 2) as f32) * 0.5,
    }
}

fn vertex(position: [f32; 3], inv_mass: f32) -> SoftBodySharedSettingsVertex {
    let [x, y, z] = position;
    SoftBodySharedSettingsVertex::new(Float3::new(x, y, z), Float3::default(), inv_mass)
}

/// The builders of the settings are the same as in the oracle: both draw from one seed in the same order.
fn random_settings(random: &mut Random) -> SoftBodySharedSettings {
    let mut s = SoftBodySharedSettings::default();
    let n = [0, 1, 2, 3, 40, 127, 128, 129, 200, 256, 257, 300, 600, 1200][below(random, 14) as usize];
    let shape = below(random, 7);
    let width = 1 + below(random, if shape == 4 { 10 } else { 40 });
    let axis = below(random, 3) as usize;
    let kinematic = [0, 1, 4, 50][below(random, 4) as usize];
    for i in 0..n {
        let mut p = [0.0; 3];
        match shape {
            0 => p = [(); 3].map(|()| value(random, 40)),
            1 => {
                p[axis] = (i % width) as f32;
                p[(axis + 1) % 3] = (i / width) as f32;
            }
            2 => p[axis] = i as f32,
            3 => p = [1.0; 3],
            4 => p = [(i % width) as f32, (i / width % width) as f32, (i / (width * width)) as f32],
            5 => p = [(); 3].map(|()| value(random, 2)),
            _ => p = [(); 3].map(|()| [-3.0e38, -1.0e30, 0.0, 1.0, 1.0e30, 3.0e38][below(random, 6) as usize]),
        }
        let inv_mass = if kinematic != 0 && below(random, kinematic) == 0 { 0.0 } else { 1.0 };
        s.vertices.push(vertex(p, inv_mass));
    }
    if n == 0 {
        return s;
    }

    let mask = if below(random, 4) == 0 {
        127
    } else if below(random, 3) == 0 {
        1 << below(random, 7)
    } else {
        below(random, 128)
    };
    let (local, window, multiplier) = (below(random, 3), 1 + below(random, 8), 1 + below(random, 3));
    let count = |random: &mut Random, kind: u32| {
        if mask & (1 << kind) != 0 { below(random, multiplier * n + 1) } else { 0 }
    };
    let near = |random: &mut Random, base: u32, size: u32| {
        if local == 0 { below(random, size) } else { (base + below(random, window + 1)) % size }
    };

    for i in 0..count(random, 0) {
        let a = below(random, n);
        let mut e = Edge::new(a, near(random, a, n), 0.0);
        e.rest_length = i as f32;
        s.edge_constraints.push(e);
    }
    for _ in 0..count(random, 1) {
        let a = below(random, n);
        let b = near(random, a, n);
        let max = [0.0, -0.0, 0.5, 1.0, 2.0, f32::INFINITY, f32::NAN, -1.0][below(random, 8) as usize];
        s.lra_constraints.push(LRA::new(a, b, max));
    }
    for i in 0..count(random, 2) {
        let a = below(random, n);
        s.rod_stretch_shear_constraints.push(RodStretchShear::new(a, near(random, a, n), i as f32));
    }
    let rods = s.rod_stretch_shear_constraints.len() as u32;
    for i in 0..if rods == 0 { 0 } else { count(random, 3) } {
        let a = below(random, rods);
        s.rod_bend_twist_constraints.push(RodBendTwist::new(a, near(random, a, rods), i as f32));
    }
    for i in 0..count(random, 4) {
        let a = below(random, n);
        let [b, c, d] = [(); 3].map(|()| near(random, a, n));
        s.dihedral_bend_constraints.push(DihedralBend::new(a, b, c, d, i as f32));
    }
    for i in 0..count(random, 5) {
        let a = below(random, n);
        let [b, c, d] = [(); 3].map(|()| near(random, a, n));
        s.volume_constraints.push(Volume::new(a, b, c, d, i as f32));
    }
    for i in 0..count(random, 6) {
        s.skinned_constraints.push(Skinned::new(below(random, n), i as f32, 0.0, 0.0));
    }
    s
}

/// Many chains of nearly equal size, so that there are more than 32 parallel groups and many are of equal size.
fn chains(random: &mut Random) -> SoftBodySharedSettings {
    let mut s = SoftBodySharedSettings::default();
    for c in 0..30 + below(random, 30) {
        let length = if below(random, 3) == 0 { [64, 129, 130, 135][below(random, 4) as usize] } else { 129 };
        let start = s.vertices.len() as u32;
        let extra = below(random, 3);
        for j in 0..length {
            let inv_mass = if j == 0 && below(random, 2) == 0 { 0.0 } else { 1.0 };
            s.vertices.push(vertex([10.0 * c as f32, 0.5 * j as f32, 0.0], inv_mass));
        }
        for j in 0..length - 1 {
            let mut e = Edge::new(start + j + 1, start + j, 0.0);
            e.rest_length = (start + j) as f32;
            s.edge_constraints.push(e);
        }
        for j in 0..extra {
            s.skinned_constraints.push(Skinned::new(start + j, (start + j) as f32, 0.0, 0.0));
        }
    }
    s
}

/// A large grid with one kind of constraint, so that each connection decides where a group ends.
fn strips(random: &mut Random) -> SoftBodySharedSettings {
    let mut s = SoftBodySharedSettings::default();
    let (kind, n, width) = (below(random, 3), 260 + below(random, 700), 2 + below(random, 30));
    // At one point all distances are equal, so that the order of the connections decides
    let scale = if below(random, 3) == 0 { 0.0 } else { 1.0 };
    s.vertices = (0..n).map(|i| vertex([scale * (i % width) as f32, scale * (i / width) as f32, 0.0], 1.0)).collect();
    if kind == 0 {
        let (rods, step) = (n / 2, 2 + below(random, 20));
        for i in 0..rods {
            let flip = below(random, 2);
            s.rod_stretch_shear_constraints.push(RodStretchShear::new(2 * i + flip, 2 * i + 1 - flip, i as f32));
        }
        for i in 0..rods - 1 {
            s.rod_bend_twist_constraints.push(RodBendTwist::new(i, i + 1, i as f32));
            if i + step < rods && below(random, 2) == 0 {
                s.rod_bend_twist_constraints.push(RodBendTwist::new(i + step, i, i as f32));
            }
        }
        return s;
    }
    for i in 0..n - width - 1 {
        if below(random, 4) != 0 {
            let v = [i, i + 1, i + width, i + width + 1];
            let r = below(random, 4) as usize;
            let [a, b, c, d] = std::array::from_fn(|k| v[(r + k) % 4]);
            if kind == 1 {
                s.dihedral_bend_constraints.push(DihedralBend::new(a, b, c, d, i as f32));
            } else {
                s.volume_constraints.push(Volume::new(a, b, c, d, i as f32));
            }
        }
    }
    s
}

fn hash_list<T, const N: usize>(o: &mut Out, list: &[T], fields: impl Fn(&T) -> [u32; N]) {
    let mut hash = 0;
    list.iter().flat_map(&fields).for_each(|word| hash_combine(&mut hash, &word));
    o.u32(list.len() as u32);
    o.u64(hash);
}

fn put_settings(o: &mut Out, s: &SoftBodySharedSettings, results: &OptimizationResults) {
    for remap in [
        &results.edge_remap,
        &results.lra_remap,
        &results.rod_stretch_shear_constraint_remap,
        &results.rod_bend_twist_constraint_remap,
        &results.dihedral_bend_remap,
        &results.volume_remap,
        &results.skinned_remap,
    ] {
        hash_list(o, remap, |&v| [v]);
    }
    let tetrahedron = |v: [u32; 4], tag: f32| [v[0], v[1], v[2], v[3], tag.to_bits()];
    hash_list(o, &s.edge_constraints, |c| [c.vertex[0], c.vertex[1], c.rest_length.to_bits()]);
    hash_list(o, &s.lra_constraints, |c| [c.vertex[0], c.vertex[1], c.max_distance.to_bits()]);
    hash_list(o, &s.rod_stretch_shear_constraints, |c| [c.vertex[0], c.vertex[1], c.compliance.to_bits()]);
    hash_list(o, &s.rod_bend_twist_constraints, |c| [c.rod[0], c.rod[1], c.compliance.to_bits()]);
    hash_list(o, &s.dihedral_bend_constraints, |c| tetrahedron(c.vertex, c.compliance));
    hash_list(o, &s.volume_constraints, |c| tetrahedron(c.vertex, c.compliance));
    hash_list(o, &s.skinned_constraints, |c| [c.vertex, c.max_distance.to_bits()]);

    o.u32(s.update_groups.len() as u32);
    for g in &s.update_groups {
        o.u32s(&[
            g.edge_end_index,
            g.lra_end_index,
            g.rod_stretch_shear_end_index,
            g.rod_bend_twist_end_index,
            g.dihedral_bend_end_index,
            g.volume_end_index,
            g.skinned_end_index,
        ]);
    }
}

fn check(i: &mut In, o: &mut Out, build: fn(&mut Random) -> SoftBodySharedSettings) {
    let mut random = Random::new(i.u32());
    let mut s = build(&mut random);
    if below(&mut random, 8) == 0 {
        s.calculate_closest_kinematic().unwrap();
        for v in &mut s.vertices {
            if below(&mut random, 5) == 0 {
                v.inv_mass = if v.inv_mass == 0.0 { 1.0 } else { 0.0 };
            }
        }
    }
    let mut results = s.optimize().unwrap();
    if below(&mut random, 4) == 0 {
        results = s.optimize().unwrap();
    }
    put_settings(o, &s, &results);
}

#[test]
fn golden() {
    let g = Golden::load("phys.soft_body_optimize");
    g.check("random", |i, o| check(i, o, random_settings));
    g.check("many_groups", |i, o| check(i, o, chains));
    g.check("cube", cube);
    g.check("strips", |i, o| check(i, o, strips));
}

/// `create_cube`, which optimizes, and then a second `optimize`.
fn cube(i: &mut In, o: &mut Out) {
    let mut random = Random::new(i.u32());
    let size = 2 + below(&mut random, 5);
    let spacing = 0.25 * (1 + below(&mut random, 8)) as f32;
    let mut s = SoftBodySharedSettings::create_cube(size, spacing).unwrap();
    s.vertices.iter().for_each(|v| o.f32s(&[v.position.x, v.position.y, v.position.z]));
    hash_list(o, &s.faces, |f| f.vertex);
    hash_list(o, &s.volume_constraints, |c| [c.six_rest_volume.to_bits()]);
    put_settings(o, &s, &OptimizationResults::default());
    let results = s.optimize().unwrap();
    put_settings(o, &s, &results);
}

/// The constraint lists of each group, as the vertices and the rods that each constraint uses.
fn group_uses(s: &SoftBodySharedSettings) -> Vec<(BTreeSet<u32>, Vec<u32>)> {
    let rods = &s.rod_stretch_shear_constraints;
    let mut previous = UpdateGroupEnds::default();
    s.update_groups
        .iter()
        .map(|g| {
            let end = [
                g.edge_end_index,
                g.lra_end_index,
                g.rod_stretch_shear_end_index,
                g.rod_bend_twist_end_index,
                g.dihedral_bend_end_index,
                g.volume_end_index,
                g.skinned_end_index,
            ];
            let range = |k: usize| previous[k] as usize..end[k] as usize;
            let (mut vertices, mut used_rods) = (BTreeSet::new(), Vec::new());
            s.edge_constraints[range(0)].iter().for_each(|c| vertices.extend(c.vertex));
            s.lra_constraints[range(1)].iter().for_each(|c| vertices.extend(c.vertex));
            for i in range(2) {
                vertices.extend(rods[i].vertex);
                used_rods.push(i as u32);
            }
            for c in &s.rod_bend_twist_constraints[range(3)] {
                c.rod.iter().for_each(|&r| vertices.extend(rods[r as usize].vertex));
                used_rods.extend(c.rod);
            }
            s.dihedral_bend_constraints[range(4)].iter().for_each(|c| vertices.extend(c.vertex));
            s.volume_constraints[range(5)].iter().for_each(|c| vertices.extend(c.vertex));
            s.skinned_constraints[range(6)].iter().for_each(|c| vertices.extend([c.vertex]));
            previous = end;
            (vertices, used_rods)
        })
        .collect()
}

type UpdateGroupEnds = [u32; 7];

#[test]
fn parallel_groups_share_no_vertex_and_no_rod() {
    let mut largest = 0;
    for seed in 0..600 {
        let mut random = Random::new(seed);
        let mut s = if seed % 50 == 0 { chains(&mut random) } else { random_settings(&mut random) };
        let edges = s.edge_constraints.clone();
        let results = s.optimize().unwrap();

        for (old, &new) in edges.iter().zip(&results.edge_remap) {
            assert_eq!(s.edge_constraints[new as usize], *old);
        }
        let uses = group_uses(&s);
        let ends = s.update_groups.last().unwrap();
        assert_eq!(ends.edge_end_index as usize, s.edge_constraints.len());
        assert_eq!(ends.skinned_end_index as usize, s.skinned_constraints.len());

        let mut vertex_group = vec![None; s.vertices.len()];
        let mut rod_group = vec![None; s.rod_stretch_shear_constraints.len()];
        for (g, (vertices, rods)) in uses[..uses.len() - 1].iter().enumerate() {
            assert!(vertices.len() <= 256, "seed {seed}: group of {}", vertices.len());
            largest = largest.max(vertices.len());
            for &v in vertices {
                assert!(vertex_group[v as usize].replace(g).is_none(), "seed {seed}: vertex {v} in two groups");
            }
            for &r in rods {
                assert!(
                    rod_group[r as usize].replace(g).is_none_or(|old| old == g),
                    "seed {seed}: rod {r} in two groups"
                );
            }
        }
        assert!(s.closest_kinematic.is_empty());
    }
    assert!(largest > 128);
}

fn small() -> SoftBodySharedSettings {
    SoftBodySharedSettings {
        vertices: (0..3).map(|i| vertex([i as f32, 0.0, 0.0], 1.0)).collect(),
        edge_constraints: vec![Edge::new(2, 1, 0.0), Edge::new(0, 1, 0.0)],
        ..Default::default()
    }
}

#[test]
fn input_that_cpp_cannot_handle_is_an_error() {
    let refused = |change: &dyn Fn(&mut SoftBodySharedSettings)| {
        let mut s = small();
        change(&mut s);
        let edges = s.edge_constraints.clone();
        assert!(s.optimize().is_err());
        assert_eq!(s.edge_constraints, edges);
        assert!(s.update_groups.is_empty());
    };
    refused(&|s| s.vertices[1].position.y = f32::NAN);
    refused(&|s| s.vertices[1].position.z = f32::NEG_INFINITY);
    // C++ finds no start vertex at `f32::MAX`, so only a connected vertex there gets a group
    refused(&|s| {
        s.vertices.push(vertex([f32::MAX; 3], 1.0));
        s.skinned_constraints.push(Skinned::new(3, 1.0, 0.0, 0.0));
    });
    refused(&|s| s.edge_constraints[0].vertex[1] = 3);
    refused(&|s| s.lra_constraints.push(LRA::new(3, 0, 1.0)));
    refused(&|s| s.rod_stretch_shear_constraints.push(RodStretchShear::new(0, 3, 0.0)));
    refused(&|s| s.rod_bend_twist_constraints.push(RodBendTwist::new(0, 0, 0.0)));
    refused(&|s| s.dihedral_bend_constraints.push(DihedralBend::new(0, 1, 2, 3, 0.0)));
    refused(&|s| s.volume_constraints.push(Volume::new(0, 1, 3, 2, 0.0)));
    refused(&|s| s.skinned_constraints.push(Skinned::new(3, 1.0, 0.0, 0.0)));
    refused(&|s| {
        s.calculate_closest_kinematic().unwrap();
        s.vertices.push(vertex([0.0; 3], 1.0));
        s.edge_constraints.push(Edge::new(0, 3, 0.0));
    });
}

/// C++ reads its cache only for the vertices of constraints.
#[test]
fn a_vertex_without_constraints_can_be_added() {
    let mut s = small();
    s.calculate_closest_kinematic().unwrap();
    s.vertices.push(vertex([0.0; 3], 1.0));
    s.lra_constraints.push(LRA::new(3, 0, 1.0));
    s.skinned_constraints.push(Skinned::new(3, 1.0, 0.0, 0.0));
    s.optimize().unwrap();
    assert_eq!(s.validate(), Ok(()));
}

#[test]
fn no_vertices_make_one_empty_group() {
    let mut s = SoftBodySharedSettings::default();
    assert_eq!(s.optimize().unwrap(), OptimizationResults::default());
    assert_eq!(s.update_groups.len(), 1);
}
