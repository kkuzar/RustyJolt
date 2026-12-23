// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::triangle_splitter::SplitterState;
use super::{TreeError, TriangleSplitter};
use crate::{AABox, IndexedTriangle};
use rustyjolt_math::Float3;

/// A quad node takes the place of at most 3 levels of nodes with 2 children, and a walk has room for 42 levels.
const MAX_LEVELS: usize = 3 * super::node_codec::MAX_LEVELS;

/// A node with 2 children or with triangles. C++: `AABBTreeBuilder::Node`
pub struct Node {
    /// The bounds of all triangles under the node.
    pub bounds: AABox,
    /// What is in the node.
    pub content: Content,
}

/// The children or the triangles of a [`Node`].
pub enum Content {
    /// Indices of the children in `AABBTreeBuilder::nodes`.
    Children([usize; 2]),
    /// First index in `AABBTreeBuilder::triangles`, and the number of triangles.
    Triangles(usize, usize),
}

/// Builds a tree in which each node has 2 children. [`TriangleTree`](crate::TriangleTree) is the compressed form.
pub struct AABBTreeBuilder<'a> {
    splitter: TriangleSplitter,
    state: SplitterState<'a>,
    max_triangles_per_leaf: usize,
    /// All nodes. The root is the first one.
    pub nodes: Vec<Node>,
    /// The triangles in the order of the leaves.
    pub triangles: Vec<IndexedTriangle>,
}

impl<'a> AABBTreeBuilder<'a> {
    /// Builds the tree. The root is node 0.
    pub fn build(
        vertices: &'a [Float3],
        triangles: &'a [IndexedTriangle],
        splitter: TriangleSplitter,
        max_triangles_per_leaf: usize,
    ) -> Result<Self, TreeError> {
        let mut builder = Self {
            splitter,
            state: SplitterState::new(vertices, triangles),
            max_triangles_per_leaf,
            nodes: Vec::new(),
            triangles: Vec::with_capacity(triangles.len()),
        };
        builder.build_node(0, triangles.len(), 0)?;
        Ok(builder)
    }

    fn build_node(&mut self, begin: usize, end: usize, level: usize) -> Result<usize, TreeError> {
        let index = self.nodes.len();
        if end - begin > self.max_triangles_per_leaf {
            if level == MAX_LEVELS {
                return Err(TreeError::TooDeep);
            }
            // Without a good split, for example when all triangles have the same center, take half of them
            let middle = self.state.split(self.splitter, begin, end).unwrap_or(begin + (end - begin) / 2);

            self.nodes.push(Node { bounds: AABox::default(), content: Content::Children([0; 2]) });
            let left = self.build_node(begin, middle, level + 1)?;
            let right = self.build_node(middle, end, level + 1)?;
            let mut bounds = self.nodes[left].bounds;
            bounds.encapsulate_box(&self.nodes[right].bounds);
            self.nodes[index] = Node { bounds, content: Content::Children([left, right]) };
        } else {
            let mut bounds = AABox::default();
            let content = Content::Triangles(self.triangles.len(), end - begin);
            for &t in &self.state.sorted[begin..end] {
                let triangle = self.state.triangles[t as usize];
                bounds.encapsulate_indexed_triangle(self.state.vertices, &triangle);
                self.triangles.push(triangle);
            }
            self.nodes.push(Node { bounds, content });
        }
        Ok(index)
    }

    /// Replaces nodes by their children, breadth first, until there are 4 or only nodes with triangles are left.
    /// C++: `GetNChildren`.
    pub fn get_4_children(&self, children: [usize; 2]) -> Vec<usize> {
        let mut result = Vec::with_capacity(4);
        result.extend(children);
        let mut next = 0; // The nodes before it have triangles
        while result.len() < 4 && next < result.len() {
            if let Content::Children(children) = self.nodes[result[next]].content {
                result.remove(next);
                result.extend(children);
            } else {
                next += 1;
            }
        }
        result
    }
}
