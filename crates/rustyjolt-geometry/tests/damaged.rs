// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Damaged copies of the bytes of a triangle tree: an error, or a tree that can be walked.

use rustyjolt_geometry::*;
use rustyjolt_math::{Float3, Vec3};

use rustyjolt_testkit::damaged;

/// Visits everything and uses each function that reads the bytes.
struct Everything<'a> {
    tree: &'a TriangleTree,
    num_nodes: usize,
    num_triangles: usize,
    abort: bool,
}

impl TreeVisitor for Everything<'_> {
    fn should_abort(&self) -> bool {
        self.abort
    }

    fn visit_nodes(&mut self, bounds: &AABox4, _: usize) -> ChildrenToVisit {
        self.num_nodes += 1;
        let everything = AABox::from_two_points(Vec3::replicate(-1.0e30), Vec3::replicate(1.0e30));
        ChildrenToVisit::from_hits(aabox4_vs_box(&everything, bounds))
    }

    fn visit_triangles(&mut self, block: TriangleBlock<'_>, num_triangles: usize, block_id: u32) {
        self.num_triangles += num_triangles;
        block.for_each(num_triangles, |_, _, _| true);
        block.test_ray(Vec3::zero(), Vec3::new(1.0, 2.0, 3.0), num_triangles, 1.0);
        let same = self.tree.get_triangle_block(block_id).unwrap();
        for i in 0..9 {
            let _ = (same.get_triangle(i), same.get_flags(i), same.get_user_data(i));
        }
    }
}

fn visit_everything(tree: &TriangleTree) -> (usize, usize) {
    let mut v = Everything { tree, num_nodes: 0, num_triangles: 0, abort: false };
    tree.walk(&mut v);
    tree.get_bounds();
    (v.num_nodes, v.num_triangles)
}

fn point(x: f32, y: f32, z: f32) -> Float3 {
    Float3 { x, y, z }
}

/// 30 triangles in a strip.
fn mesh() -> (Vec<Float3>, Vec<IndexedTriangle>) {
    let vertices = (0..32).map(|i| point(i as f32, (i % 2) as f32, (i * i % 7) as f32)).collect();
    (vertices, (0..30).map(|i| IndexedTriangle::new(i, i + 1, i + 2, i % 3, i)).collect())
}

#[test]
fn triangle_tree() {
    let (vertices, triangles) = mesh();
    for (leaf, user_data) in [(1, false), (4, true), (8, true)] {
        let tree = TriangleTree::new(&vertices, &triangles, TriangleSplitter::Binning, leaf, user_data).unwrap();
        damaged(&format!("tree_{leaf}"), tree.as_bytes(), |data| {
            if let Ok(tree) = TriangleTree::restore(data.to_vec()) {
                visit_everything(&tree);
                let _ = TriangleTree::restore(tree.as_bytes().to_vec());
            }
        });
    }
}
