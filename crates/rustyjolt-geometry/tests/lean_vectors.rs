// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Compares the code with the results of the Lean models in `proofs/`. `Vectors.lean` describes the format.

use rustyjolt_geometry::*;
use rustyjolt_math::{Float3, Vec3};

/// Makes the same texts as `visitTexts` in `Vectors.lean`.
struct Visits {
    query: AABox,
    /// All visits, and only those of leaves.
    all: Vec<String>,
    leaves: Vec<String>,
}

impl TreeVisitor for Visits {
    fn should_abort(&self) -> bool {
        false
    }

    fn visit_nodes(&mut self, bounds: &AABox4, stack_top: usize) -> ChildrenToVisit {
        let corner = |i: usize, child| if i < 3 { bounds.min[i][child] } else { bounds.max[i - 3][child] };
        let boxes = (0..4).map(|child| [0, 1, 2, 3, 4, 5].map(|i| (corner(i, child) as i64).to_string()).join(","));
        self.all.push(format!("{stack_top}: {}", boxes.collect::<Vec<_>>().join(" ")));
        ChildrenToVisit::from_hits(aabox4_vs_box(&self.query, bounds))
    }

    fn visit_triangles(&mut self, block: TriangleBlock<'_>, num_triangles: usize, _: u32) {
        let triangles = (0..num_triangles).map(|i| block.get_user_data(i).to_string());
        self.leaves.push(triangles.collect::<Vec<_>>().join(" "));
        self.all.extend(self.leaves.last().cloned());
    }
}

fn walk(tree: &TriangleTree, query: AABox) -> Visits {
    let mut visits = Visits { query, all: Vec::new(), leaves: Vec::new() };
    tree.walk(&mut visits);
    visits
}

fn floats(text: &str) -> Vec<f32> {
    text.split(',').map(|v| v.parse().unwrap()).collect()
}

#[test]
fn triangle_trees_are_equal_to_the_model() {
    let (mut num_cases, mut num_equal, mut num_nodes, mut num_queries) = (0, 0, 0, 0);
    for case in include_str!("../../../proofs/vectors/triangle_tree.txt").split("case ").skip(1) {
        let mut lines = case.lines();
        let (max_triangles_per_leaf, triangles) = lines.next().unwrap().split_once(' ').unwrap();
        let vertices: Vec<Float3> = triangles
            .split(' ')
            .flat_map(|t| floats(t).chunks(3).map(|v| Float3::new(v[0], v[1], v[2])).collect::<Vec<_>>())
            .collect();
        let triangles: Vec<_> =
            (0..vertices.len() as u32 / 3).map(|i| IndexedTriangle::new(3 * i, 3 * i + 1, 3 * i + 2, 0, i)).collect();
        let max_triangles_per_leaf = max_triangles_per_leaf.parse().unwrap();
        let new = |splitter| TriangleTree::new(&vertices, &triangles, splitter, max_triangles_per_leaf, true).unwrap();
        let tree = new(TriangleSplitter::Mean);
        // Both splitters find no split when all triangles are equal
        if vertices.len() > 3 && vertices.chunks(3).all(|v| v == &vertices[..3]) {
            assert_eq!(new(TriangleSplitter::Binning).as_bytes(), tree.as_bytes());
            num_equal += 1;
        }

        let everything = AABox::new(Vec3::replicate(-1.0e30), Vec3::replicate(1.0e30));
        let visits = walk(&tree, everything);
        assert_eq!(visits.all.join("|"), lines.next().unwrap()["= ".len()..]);
        num_nodes += visits.all.len() - visits.leaves.len();
        for line in lines {
            let (query, leaves) = line["? ".len()..].split_once(' ').unwrap();
            let v = floats(query);
            let query = AABox::new(Vec3::new(v[0], v[1], v[2]), Vec3::new(v[3], v[4], v[5]));
            assert_eq!(walk(&tree, query).leaves.join("|"), leaves);
            num_queries += 1;
        }
        num_cases += 1;
    }
    assert_eq!((num_cases, num_equal, num_queries), (8, 1, 80));
    assert!(num_nodes > 60);
}
