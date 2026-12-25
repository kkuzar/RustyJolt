// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Compares the bytes of triangle trees and walks through them with those of C++. The module is
//! `oracle/src/GeomTriangleTree.cpp`.

use super::{put, v3};
use rustyjolt_core::{HASH_SEED, hash_bytes};
use rustyjolt_geometry::*;
use rustyjolt_math::{Float3, UVec4, Vec3};
use rustyjolt_testkit::{Golden, In, Out};
use std::cell::Cell;
use std::path::Path;

/// The closest hit of a ray.
struct RayVisitor {
    origin: Vec3,
    direction: Vec3,
    inv_direction: RayInvDirection,
    distances: DistanceStack,
    fraction: f32,
    /// The block and the index in it.
    hit: (u32, u32),
    /// Shows the nodes with a distance that is equal to `fraction`.
    num_tests: Cell<u32>,
}

impl TreeVisitor for RayVisitor {
    fn should_abort(&self) -> bool {
        self.fraction <= 0.0
    }

    fn should_visit_node(&self, stack_top: usize) -> bool {
        self.num_tests.set(self.num_tests.get() + 1);
        self.distances.get(stack_top) < self.fraction
    }

    fn visit_nodes(&mut self, bounds: &AABox4, stack_top: usize) -> ChildrenToVisit {
        let distances = ray_aabox4(self.origin, &self.inv_direction, bounds);
        ChildrenToVisit::from_distances(distances, self.fraction, &mut self.distances, stack_top)
    }

    fn visit_triangles(&mut self, block: TriangleBlock<'_>, num_triangles: usize, block_id: u32) {
        let (fraction, index) = block.test_ray(self.origin, self.direction, num_triangles, self.fraction);
        if fraction < self.fraction {
            (self.fraction, self.hit) = (fraction, (block_id, index));
        }
    }
}

/// Collects the triangles near a box. Stops before there are more than `max`.
struct BoxVisitor {
    bounds: AABox,
    scale: Vec3,
    /// A ray goes there in each leaf.
    target: Vec3,
    max: usize,
    num: usize,
    abort: bool,
    words: Vec<u32>,
}

impl TreeVisitor for BoxVisitor {
    fn should_abort(&self) -> bool {
        self.abort
    }

    fn visit_nodes(&mut self, bounds: &AABox4, _: usize) -> ChildrenToVisit {
        let hits: UVec4 = aabox4_vs_box(&self.bounds, &aabox4_scale(self.scale, bounds));
        ChildrenToVisit::from_hits(hits)
    }

    fn visit_triangles(&mut self, block: TriangleBlock<'_>, num_triangles: usize, block_id: u32) {
        self.abort = self.num + num_triangles > self.max;
        if self.abort {
            return;
        }
        self.num += num_triangles;
        let direction = Vec3::new(1.0, 2.0, 3.0);
        let (fraction, index) = block.test_ray(self.target + direction, -2.0 * direction, num_triangles, 1.0);
        self.words.extend([block_id, fraction.to_bits(), index]);
        block.for_each(num_triangles, |_, vertices, flags| {
            self.words.extend(vertices.iter().flat_map(|v| [v[0], v[1], v[2]]).map(f32::to_bits));
            self.words.push(flags.into());
            true
        });
    }
}

fn hash(bytes: &[u8]) -> u64 {
    hash_bytes(bytes, HASH_SEED)
}

fn build(i: &mut In, o: &mut Out, vertices: &[Float3], triangles: &[IndexedTriangle]) -> Option<TriangleTree> {
    let splitter = if i.i32() == 0 { TriangleSplitter::Mean } else { TriangleSplitter::Binning };
    let (leaf, store_user_data) = (i.u32() as usize, i.u32() != 0);
    let tree = TriangleTree::new(vertices, triangles, splitter, leaf, store_user_data);
    o.bool(tree.is_ok());
    match &tree {
        Ok(tree) => {
            o.u64(hash(tree.as_bytes()));
            o.u32(tree.as_bytes().len() as u32);
            // A saved tree is the same after loading
            let loaded = TriangleTree::restore(tree.as_bytes().to_vec()).unwrap();
            assert!(loaded.as_bytes() == tree.as_bytes());
        }
        Err(e) => o.u64(hash(e.to_string().as_bytes())),
    }
    tree.ok()
}

fn walk(i: &mut In, o: &mut Out, tree: &TriangleTree, bounds: &AABox, only_hash: bool) {
    let mut target = Vec3::zero();
    for n in 0..4 {
        let (origin, to) = (v3(i), v3(i));
        if n == 0 {
            target = to;
        }
        let down = Vec3::new(0.0, -bounds.get_size().get_y() - 0.5, 0.0);
        let direction = if n == 3 { down } else { 1.5 * (to - origin) };
        let mut v = RayVisitor {
            origin,
            direction,
            inv_direction: RayInvDirection::new(direction),
            distances: DistanceStack::default(),
            fraction: 1.0,
            hit: (0, 0),
            num_tests: Cell::new(0),
        };
        tree.walk(&mut v);
        o.f32(v.fraction);
        o.u32s(&[v.hit.0, v.hit.1, v.num_tests.get()]);
        if v.fraction < 1.0 {
            let (block, index) = (tree.get_triangle_block(v.hit.0).unwrap(), v.hit.1 as usize);
            block.get_triangle(index).unwrap().iter().for_each(|&v| put(o, v));
            o.u32s(&[block.get_flags(index).unwrap().into(), block.get_user_data(index)]);
        }
    }
    for n in 0..3 {
        // The last box finds everything, also the places in a node without a child
        let everything = Vec3::replicate(1.0e5);
        let (a, b) = if n == 2 { (-everything, everything) } else { (v3(i), v3(i)) };
        let mut v = BoxVisitor {
            bounds: AABox::from_two_points(a, b),
            scale: if n == 1 { Vec3::new(-1.0, 1.0, 1.0) } else { Vec3::one() },
            target,
            max: i.u32() as usize,
            num: 0,
            abort: false,
            words: Vec::new(),
        };
        let (mut walk, mut parts) = (tree.start_walk(), 0);
        while !walk.is_done() {
            (v.num, v.abort) = (0, false);
            tree.continue_walk(&mut walk, &mut v);
            parts += 1;
        }
        o.u32s(&[parts, v.words.len() as u32]);
        o.u64(hash(&v.words.iter().flat_map(|w| w.to_le_bytes()).collect::<Vec<_>>()));
        if !only_hash && n == 0 {
            o.u32s(&v.words);
        }
    }
}

fn get_bounds(vertices: &[Float3], triangles: &[IndexedTriangle]) -> AABox {
    let mut bounds = AABox::default();
    triangles.iter().for_each(|t| bounds.encapsulate_indexed_triangle(vertices, t));
    bounds
}

#[test]
fn matches_cpp() {
    let golden = Golden::load("geom.triangle_tree");
    golden.check("small", |i, o| {
        let [num_vertices, num_triangles] = i.u32s();
        let vertices: Vec<Float3> = (0..num_vertices).map(|_| i.f32s()).map(|[x, y, z]| Float3 { x, y, z }).collect();
        let triangles: Vec<IndexedTriangle> = (0..num_triangles)
            .map(|_| i.u32s())
            .map(|[a, b, c, material, user_data]| IndexedTriangle::new(a, b, c, material, user_data))
            .collect();

        let validation = ValidationContext::new(&triangles, &vertices);
        let add = |sum: u32, t: &IndexedTriangle| sum.wrapping_mul(3).wrapping_add(validation.is_degenerate(t).into());
        o.u32(triangles.iter().fold(0, add));

        if let Some(tree) = build(i, o, &vertices, &triangles) {
            tree.as_bytes().chunks(4).for_each(|v| o.u32(u32::from_le_bytes(v.try_into().unwrap())));
            walk(i, o, &tree, &get_bounds(&vertices, &triangles), false);
        }
    });

    // The inputs tell where the vertices and triangles are in the file
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../third_party/JoltPhysics/Assets/terrain1.bof");
    let file = std::fs::read(path).unwrap();
    let words = |start: usize, count: usize| -> Vec<u32> {
        file[start..][..4 * count].chunks(4).map(|v| u32::from_le_bytes(v.try_into().unwrap())).collect()
    };
    golden.check("terrain", |i, o| {
        let [vertices_at, num_vertices, triangles_at, num_triangles] = i.u32s().map(|v: u32| v as usize);
        let vertices: Vec<Float3> = words(vertices_at, 3 * num_vertices)
            .chunks(3)
            .map(|v| Float3 { x: f32::from_bits(v[0]), y: f32::from_bits(v[1]), z: f32::from_bits(v[2]) })
            .collect();
        let triangles: Vec<IndexedTriangle> = words(triangles_at, 5 * num_triangles)
            .chunks(5)
            .map(|t| IndexedTriangle::new(t[1], t[2], t[3], t[4], 0))
            .collect();
        if let Some(tree) = build(i, o, &vertices, &triangles) {
            walk(i, o, &tree, &get_bounds(&vertices, &triangles), true);
        }
    });
}
