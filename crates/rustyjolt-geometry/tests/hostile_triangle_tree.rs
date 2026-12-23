// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Damaged bytes and wrong meshes give an error or another tree, never a panic or a walk without an end.

use rustyjolt_geometry::*;
use rustyjolt_math::{Float3, Vec3};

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

fn tree(leaf: usize, store_user_data: bool) -> TriangleTree {
    let (vertices, triangles) = mesh();
    TriangleTree::new(&vertices, &triangles, TriangleSplitter::Binning, leaf, store_user_data).unwrap()
}

fn read(bytes: &[u8], at: usize) -> u32 {
    u32::from_le_bytes(bytes[at..at + 4].try_into().unwrap())
}

fn write(bytes: &mut [u8], at: usize, value: u32) {
    bytes[at..at + 4].copy_from_slice(&value.to_le_bytes());
}

const NO_CHILD: u32 = 15 << 28;

/// Nodes above a leaf with one triangle. The children of each node come from the properties of the next node or the leaf.
fn chain(num_nodes: usize, children: impl Fn(u32) -> [u32; 4]) -> Vec<u8> {
    let (vertices, triangles) = mesh();
    let one = TriangleTree::new(&vertices, &triangles[..1], TriangleSplitter::Mean, 1, false).unwrap();
    let mut bytes = one.as_bytes().to_vec();
    let leaf = read(&bytes, 24) + 16 * num_nodes as u32;
    bytes.splice(56..56, vec![0; 64 * num_nodes]);
    for node in 0..num_nodes {
        let end = 56 + 64 * (node + 1);
        let next = if node + 1 < num_nodes { end as u32 / 4 } else { leaf };
        children(next).into_iter().enumerate().for_each(|(i, child)| write(&mut bytes, end - 16 + 4 * i, child));
    }
    write(&mut bytes, 24, 56 / 4);
    bytes[28] = (u32::BITS - (leaf & 0x0fff_ffff).leading_zeros()) as u8;
    bytes
}

const INVALID: Option<TreeError> = Some(TreeError::InvalidData);

#[test]
fn each_cut_gives_an_error() {
    for user_data in [false, true] {
        let tree = tree(4, user_data);
        for length in 0..tree.as_bytes().len() {
            assert_eq!(TriangleTree::restore(tree.as_bytes()[..length].to_vec()).err(), INVALID, "{length}");
        }
    }
}

#[test]
fn each_changed_byte_gives_an_error_or_a_tree() {
    for user_data in [false, true] {
        let tree = tree(4, user_data);
        let mut num_errors = 0;
        for at in 0..tree.as_bytes().len() {
            for value in 0..=255 {
                let mut bytes = tree.as_bytes().to_vec();
                bytes[at] = value;
                match TriangleTree::restore(bytes) {
                    Ok(changed) => {
                        let (num_nodes, _) = visit_everything(&changed);
                        assert!(num_nodes <= tree.as_bytes().len() / 64);
                    }
                    Err(e) => {
                        assert_eq!(e, TreeError::InvalidData);
                        num_errors += 1;
                    }
                }
            }
        }
        assert!(num_errors > 0);
    }
}

#[test]
fn loops_and_shared_nodes_give_an_error() {
    let tree = tree(1, false);
    let root = read(tree.as_bytes(), 24);
    // The root is its own child
    let mut bytes = tree.as_bytes().to_vec();
    write(&mut bytes, root as usize * 4 + 48, root);
    assert_eq!(TriangleTree::restore(bytes).err(), INVALID);

    // Each node has the next one 4 times as a child: 4^9 ways to the last node
    let bytes = chain(10, |next| [next; 4]);
    assert_eq!(TriangleTree::restore(bytes).err(), INVALID);
}

#[test]
fn a_saved_tree_deeper_than_the_stack_gives_an_error() {
    let chain = |num_nodes| TriangleTree::restore(chain(num_nodes, |next| [next, NO_CHILD, NO_CHILD, NO_CHILD]));
    assert!(chain(42).is_ok());
    assert_eq!(chain(43).err(), INVALID);
}

/// Each entry is wrong for one check only.
#[test]
fn each_wrong_value_gives_an_error() {
    // The root is a leaf: 4 bytes, 2 groups of 16, the user data of 8 triangles and the vertices
    let (vertices, triangles) = mesh();
    let new = |n: usize, user_data| {
        let mut triangles = triangles[..n].to_vec();
        triangles.iter_mut().for_each(|t| t.user_data = 0);
        TriangleTree::new(&vertices, &triangles, TriangleSplitter::Mean, 8, user_data).unwrap().as_bytes().to_vec()
    };
    let leaf = new(8, true);
    let error = |mut bytes: Vec<u8>, at: usize, value: u32| {
        assert!(TriangleTree::restore(bytes.clone()).is_ok());
        write(&mut bytes, at, value);
        assert_eq!(TriangleTree::restore(bytes).err(), INVALID, "{value:x} at {at}");
    };
    for axis in 0..3 {
        let (min, max, offset, scale) = (4 * axis, 12 + 4 * axis, 32 + 4 * axis, 44 + 4 * axis);
        error(leaf.clone(), min, f32::NEG_INFINITY.to_bits());
        error(leaf.clone(), max, f32::INFINITY.to_bits());
        error(leaf.clone(), max, (-1.0_f32).to_bits());
        for value in [f32::NEG_INFINITY, f32::INFINITY, f32::NAN] {
            error(leaf.clone(), offset, value.to_bits());
        }
        // Both are finite, but not the highest vertex
        for value in [-1.0, f32::INFINITY, 3.0e38, 2.0e32] {
            error(leaf.clone(), scale, value.to_bits());
        }
        let mut far = leaf.clone();
        write(&mut far, scale, 1.0e32_f32.to_bits());
        error(far, offset, 2.0e38_f32.to_bits());
    }
    // 9 triangles: the third group is the user data
    error(leaf.clone(), 24, (56 / 4) | (9 << 28));
    // More and fewer bits than the ID of the highest block has
    for bits in [0, 3, 5] {
        error(leaf.clone(), 28, bits);
    }
    // The user data is behind the end
    let one = new(1, false);
    let header = read(&one, 56);
    error(one, 56, header | (7 << 29));
    // More bytes than the last vertex needs
    let mut long = leaf.clone();
    long.extend([0; 8]);
    assert_eq!(TriangleTree::restore(long).err(), INVALID);
}

/// Pairs of points, each so far away that the mean separates it from all points before it.
fn deep_mesh(num_pairs: usize) -> (Vec<Float3>, Vec<IndexedTriangle>) {
    let mut distance = 0.01;
    let mut vertices = Vec::new();
    for pair in 0..num_pairs {
        let mut p = [0.0; 3];
        p[pair % 3] = if pair % 6 < 3 { distance } else { -distance };
        vertices.extend([point(p[0], p[1], p[2]); 2]);
        distance *= 2.6;
    }
    let triangles = (0..vertices.len() as u32).map(|i| IndexedTriangle::new(i, i, i, 0, 0)).collect();
    (vertices, triangles)
}

#[test]
fn a_mesh_deeper_than_the_stack_gives_an_error() {
    let new = |num_pairs| {
        let (vertices, triangles) = deep_mesh(num_pairs);
        TriangleTree::new(&vertices, &triangles, TriangleSplitter::Mean, 1, false)
    };
    // Each node of the tree separates 2 pairs
    assert_eq!(visit_everything(&new(80).unwrap()), (79, 160));
    assert_eq!(new(90).err(), Some(TreeError::TooDeep));
}

#[test]
fn wrong_meshes_give_an_error() {
    let (vertices, triangles) = mesh();
    let new = |vertices: &[Float3], triangles: &[IndexedTriangle], leaf| {
        TriangleTree::new(vertices, triangles, TriangleSplitter::Binning, leaf, true).err()
    };
    assert_eq!(new(&vertices, &triangles, 8), None);
    assert_eq!(new(&vertices, &[], 8), Some(TreeError::NoTriangles));
    assert_eq!(new(&vertices, &triangles, 0), Some(TreeError::InvalidMaxTrianglesPerLeaf));
    assert_eq!(new(&vertices, &triangles, 9), Some(TreeError::InvalidMaxTrianglesPerLeaf));
    assert_eq!(new(&[], &triangles, 8), Some(TreeError::InvalidVertex));
    assert_eq!(new(&vertices[..31], &triangles, 8), Some(TreeError::InvalidVertex));

    for index in [32, u32::MAX] {
        let mut wrong = triangles.clone();
        wrong[7].idx[1] = index;
        assert_eq!(new(&vertices, &wrong, 8), Some(TreeError::InvalidVertex));
        assert!(!ValidationContext::new(&wrong, &vertices).is_degenerate(&wrong[7]));
    }
    for value in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
        let mut wrong = vertices.clone();
        wrong[5].y = value;
        assert_eq!(new(&wrong, &triangles, 8), Some(TreeError::InvalidVertex));
    }
    // Finite vertices, but their distance is not
    let mut wrong = vertices.clone();
    (wrong[3].x, wrong[9].x) = (f32::MAX, f32::MIN);
    assert_eq!(new(&wrong, &triangles, 8), Some(TreeError::InvalidVertex));

    // The size is finite, but the decoded vertices are not
    (wrong[3].x, wrong[9].x) = (f32::MAX, 0.0);
    assert_eq!(new(&wrong, &triangles, 8), Some(TreeError::InvalidVertex));

    let mut wrong = triangles.clone();
    wrong[7].material_index = 256;
    assert_eq!(new(&vertices, &wrong, 8), Some(TreeError::MaterialIndex));
}

#[test]
fn wrong_blocks_and_indices_do_not_panic() {
    for user_data in [false, true] {
        let tree = tree(8, user_data);
        for id in (0..tree.as_bytes().len() as u32 / 4 + 100).chain([u32::MAX / 4, u32::MAX]) {
            if let Some(block) = tree.get_triangle_block(id) {
                for i in [0, 7, 8, 1000, usize::MAX] {
                    let _ = (block.get_triangle(i), block.get_flags(i), block.get_user_data(i));
                }
            }
        }
    }
}

#[test]
fn a_stopped_walk_visits_the_same_leaf_again() {
    struct Stop(Vec<u32>, bool);
    impl TreeVisitor for Stop {
        fn should_abort(&self) -> bool {
            self.1
        }
        fn visit_nodes(&mut self, bounds: &AABox4, _: usize) -> ChildrenToVisit {
            let everything = AABox::from_two_points(Vec3::replicate(-100.0), Vec3::replicate(100.0));
            ChildrenToVisit::from_hits(aabox4_vs_box(&everything, bounds))
        }
        fn visit_triangles(&mut self, _: TriangleBlock<'_>, _: usize, block_id: u32) {
            self.1 = self.0.last() != Some(&block_id);
            self.0.push(block_id);
        }
    }
    let tree = tree(1, false);
    let (mut walk, mut v) = (tree.start_walk(), Stop(Vec::new(), false));
    while !walk.is_done() {
        v.1 = false;
        tree.continue_walk(&mut walk, &mut v);
    }
    assert_eq!(v.0.len(), 60);
    assert!(v.0.chunks(2).all(|c| c[0] == c[1]));
}
