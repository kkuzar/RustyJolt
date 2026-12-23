// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! A compressed tree of the triangles of a mesh: the folders `AABBTree` and `TriangleSplitter` of C++.
//!
//! [`TriangleTree`] builds the tree, saves and loads it, and walks through it with a [`TreeVisitor`]:
//!
//! 1. [`visit_nodes`](TreeVisitor::visit_nodes) gets the bounds of the 4 children of a node. The visitor tests them, and
//!    returns [`ChildrenToVisit::from_hits`] for a test that says yes or no. For a ray or a cast it returns
//!    [`ChildrenToVisit::from_distances`], which sorts the children and stores their distances in a [`DistanceStack`].
//! 2. [`should_visit_node`](TreeVisitor::should_visit_node) is called before each of these children, with its place on the
//!    stack. With a [`DistanceStack`] it is `self.distances.get(stack_top) < closest`, else leave it out.
//! 3. [`visit_triangles`](TreeVisitor::visit_triangles) gets a leaf as a [`TriangleBlock`]. The ID of the block and the index
//!    of a triangle in it (3 bits) find the triangle again, see [`TriangleTree::get_triangle_block`].
//! 4. [`should_abort`](TreeVisitor::should_abort) is called after 1 and after 3 and stops the walk. With
//!    [`TriangleTree::continue_walk`] it can go on, and visits the same leaf again if it stopped in 3.
//!
//! The bounds are those of the mesh without a scale: use [`aabox4_scale`](crate::aabox4_scale). A place without a child has
//! bounds at 65504, so a test with a very large box finds it, and the walk skips it.

mod builder;
mod node_codec;
mod triangle_codec;
mod triangle_splitter;
mod triangle_tree;

pub use builder::{AABBTreeBuilder, Content, Node};
pub use node_codec::{ChildrenToVisit, DistanceStack, TreeVisitor, TreeWalk};
pub use triangle_codec::{TriangleBlock, ValidationContext};
pub use triangle_splitter::TriangleSplitter;
pub use triangle_tree::{TreeError, TriangleTree};
