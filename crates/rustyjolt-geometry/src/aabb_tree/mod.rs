// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! A compressed tree of the triangles of a mesh: the folders `AABBTree` and `TriangleSplitter` of C++.

mod builder;
mod node_codec;
mod triangle_codec;
mod triangle_splitter;
mod triangle_tree;

pub use node_codec::{ChildrenToVisit, DistanceStack, TreeVisitor, TreeWalk};
pub use triangle_codec::{TriangleBlock, ValidationContext};
pub use triangle_splitter::TriangleSplitter;
pub use triangle_tree::{TreeError, TriangleTree};
