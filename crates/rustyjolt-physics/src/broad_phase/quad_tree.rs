// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::*;
use rustyjolt_core::sync::{AtomicBool, AtomicU32, AtomicU64, Mutex, MutexGuard, Ordering::*};
use rustyjolt_core::{Batch, FixedSizeFreeList, quick_sort};
use rustyjolt_geometry::*;
use rustyjolt_math::{LARGE_FLOAT, UVec4, Vec3, Vec4, square};
use std::sync::{Arc, PoisonError};
use std::{array::from_fn, hint::black_box};

/// Marks the index of a node, else it is the ID of a body.
const IS_NODE: u32 = BodyID::BROAD_PHASE_BIT;
/// No child, no node, no location.
const INVALID: u32 = !0;
/// The box of no child. No query finds it.
const EMPTY: AABox = AABox::new(Vec3::replicate(LARGE_FLOAT), Vec3::replicate(-LARGE_FLOAT));

/// Where a body is in the trees. Queries only read this and the nodes.
pub struct Tracking {
    /// The layers for which the body was added. A body can already have others.
    broad_phase_layer: AtomicU32,
    object_layer: AtomicU32,
    /// The node, and the child of the node in the 2 highest bits; `!0` when the body is not in a tree.
    body_location: AtomicU32,
}

/// For a body that is in no tree.
impl Default for Tracking {
    fn default() -> Self {
        let location = Self {
            broad_phase_layer: AtomicU32::new(0),
            object_layer: AtomicU32::new(0),
            body_location: AtomicU32::new(INVALID),
        };
        location.set_layers(BROAD_PHASE_LAYER_INVALID, OBJECT_LAYER_INVALID);
        location
    }
}

/// Relaxed: two operations on one body are already in order, because the caller has the body locked. A query can see an
/// old layer, as in C++.
impl Tracking {
    /// The layer of the tree with this body.
    pub fn broad_phase_layer(&self) -> BroadPhaseLayer {
        BroadPhaseLayer(self.broad_phase_layer.load(Relaxed) as u8)
    }

    /// The object layer for the filters of queries.
    pub fn object_layer(&self) -> ObjectLayer {
        ObjectLayer(self.object_layer.load(Relaxed) as _)
    }

    /// Changes the layers.
    pub fn set_layers(&self, broad_phase_layer: BroadPhaseLayer, object_layer: ObjectLayer) {
        self.broad_phase_layer.store(broad_phase_layer.0.into(), Relaxed);
        self.object_layer.store(object_layer.0 as _, Relaxed);
    }
}

/// A node with 4 children. The free list puts it at the start of a cache line.
///
/// The bounds are relaxed. A query can see some old and some new values of a box that changes:
/// - a box that grows then contains the old box;
/// - a box that appears or disappears is empty on some axis until all values are there.
///
/// After `remove` and `add` in one slot it can see a mix of two boxes, in C++ too. Then it finds a body that is not there,
/// which the narrow phase rejects.
#[repr(C)]
pub struct QuadTreeNode {
    /// Minimum x, y, z, maximum x, y, z. Two children in one atomic.
    bounds: [[AtomicU64; 2]; 6],
    /// The ID of a body, or the index of a node with the highest bit set.
    children: [AtomicU32; 4],
    parent: AtomicU32,
    is_changed: AtomicU32,
}

// With the link of the free list it fills 2 cache lines
#[cfg(not(loom))]
const _: () = assert!(size_of::<QuadTreeNode>() == 120);

fn unpack(v: u64) -> [f32; 2] {
    [f32::from_bits(v as u32), f32::from_bits((v >> 32) as u32)]
}

fn pack([a, b]: [f32; 2]) -> u64 {
    u64::from(a.to_bits()) | u64::from(b.to_bits()) << 32
}

/// The bound of one child in all 6 atomics: minimum x, y, z, maximum x, y, z.
fn values(b: &AABox) -> [f32; 6] {
    from_fn(|i| if i < 3 { b.min[i] } else { b.max[i - 3] })
}

impl QuadTreeNode {
    fn new() -> Self {
        Self {
            bounds: from_fn(|_| from_fn(|_| AtomicU64::new(0))),
            children: from_fn(|_| AtomicU32::new(INVALID)),
            parent: AtomicU32::new(INVALID),
            is_changed: AtomicU32::new(0),
        }
    }

    /// Gives a node that no other thread knows its first state. C++ does it in the constructor and `SetChildBounds`.
    fn set(&self, is_changed: bool, children: [u32; 4], bounds: &[AABox; 4]) {
        let v = bounds.each_ref().map(values);
        for (i, [a, b]) in self.bounds.iter().enumerate() {
            a.store(pack([v[0][i], v[1][i]]), Relaxed);
            b.store(pack([v[2][i], v[3][i]]), Relaxed);
        }
        self.children.iter().zip(children).for_each(|(child, id)| child.store(id, Relaxed));
        self.parent.store(INVALID, Relaxed);
        self.is_changed.store(is_changed.into(), Relaxed);
    }

    /// Replaces the bound of one child when `f` gives a new value. The other child in the atomic keeps the value that
    /// another thread may write at the same time.
    fn update_bound(word: &AtomicU64, child: usize, f: impl Fn(f32) -> Option<f32>) -> bool {
        let mut old = word.load(Relaxed);
        loop {
            let mut pair = unpack(old);
            let Some(v) = f(pair[child % 2]) else { return false };
            pair[child % 2] = v;
            match word.compare_exchange_weak(old, pack(pair), Relaxed, Relaxed) {
                Ok(_) => return true,
                Err(now) => old = now,
            }
        }
    }

    /// Also C++ `InvalidateChildBounds`, with [`EMPTY`].
    fn set_child_bounds(&self, child: usize, bounds: &AABox) {
        let v = values(bounds);
        debug_assert!(v.iter().all(|v| v.abs() <= LARGE_FLOAT), "{bounds:?}");
        for i in 0..6 {
            Self::update_bound(&self.bounds[i][child / 2], child, |_| Some(v[i]));
        }
    }

    /// Makes the box of a child larger, true if it changed.
    fn encapsulate_child_bounds(&self, child: usize, bounds: &AABox) -> bool {
        let v = values(bounds);
        let mut changed = false;
        for i in 0..6 {
            changed |= Self::update_bound(&self.bounds[i][child / 2], child, |old| {
                (if i < 3 { old > v[i] } else { old < v[i] }).then_some(v[i])
            });
        }
        changed
    }

    #[inline(always)]
    fn load_child_bounds(&self) -> AABox4 {
        let load = |i: usize| {
            // As one vector: the compiler makes slower vectors of 2 components from two pairs
            let [x, y, z, w] =
                Lanes::from([self.bounds[i][0].load(Relaxed), self.bounds[i][1].load(Relaxed)]).to_array();
            Vec4::new(x, y, z, w)
        };
        AABox4 { min: from_fn(load), max: from_fn(|i| load(i + 3)) }
    }

    /// Acquire: a query must see the contents of a child node that was just added. Pairs with `try_insert_leaf`. C++ relies
    /// on the address dependency of the CPU.
    #[inline(always)]
    fn load_children(&self) -> [u32; 4] {
        from_fn(|i| self.children[i].load(Acquire))
    }

    /// The boxes of the 4 children.
    fn get_child_bounds(&self) -> [AABox; 4] {
        let AABox4 { min, max } = self.load_child_bounds();
        from_fn(|c| AABox::new(Vec3::new(min[0][c], min[1][c], min[2][c]), Vec3::new(max[0][c], max[1][c], max[2][c])))
    }

    /// The box around all children.
    fn get_node_bounds(&self) -> AABox {
        let [mut bounds, others @ ..] = self.get_child_bounds();
        others.iter().for_each(|b| bounds.encapsulate_box(b));
        bounds
    }

    /// The load avoids writes to a cache line that other threads read. Relaxed: only an update acts on it, after a lock.
    fn mark_changed(&self) -> bool {
        let is_new = self.is_changed.load(Relaxed) == 0;
        if is_new {
            self.is_changed.store(1, Relaxed);
        }
        is_new
    }
}

/// What a query still has to visit. When `local` is full, all of it moves to the heap. The caller has the number of
/// elements in `local`: as a field the compiler would keep it in memory, and that is slow.
struct Stack<T> {
    local: [T; 32],
    older: Vec<T>,
}

impl<T: Copy> Stack<T> {
    /// With 1 element.
    #[inline(always)]
    fn new(first: T) -> Self {
        Self { local: [first; 32], older: Vec::new() }
    }

    /// Adds the first `n` of `values` and returns the new length.
    #[inline(always)]
    fn push(&mut self, mut len: usize, values: [T; 4], n: usize) -> usize {
        if len + 4 > self.local.len() {
            self.older.extend_from_slice(&self.local[..len]);
            len = 0;
        }
        self.local[len..len + 4].copy_from_slice(&values);
        len + n
    }

    #[inline(always)]
    fn pop(&mut self, len: &mut usize) -> Option<T> {
        let Some(last) = len.checked_sub(1) else { return self.older.pop() };
        *len = last;
        Some(self.local[last])
    }
}

/// Nodes that become free together.
#[derive(Default)]
struct NodeBatch {
    nodes: Batch,
    len: u32,
}

/// The nodes for the trees of all layers.
///
/// Bodies can be added while fewer nodes are in use than C++ has, where the program ends without a node. An update can
/// use the rest, so it never fails and frees the nodes of removed bodies. The rest is enough. With `n` bodies a tree has at
/// least `(n - 1) / 3` nodes, a new one at most `max(1, (2 n - 1) / 3)`, and after some updates it has at most
/// `max(1, n - 1)`, because each node has 2 children or more. So without new bodies all trees together grow by at most
/// `2 / 3` of the number of bodies, and one new tree for each of them needs the same again. That is less than `2 * num_nodes`.
pub struct QuadTreeAllocator {
    nodes: FixedSizeFreeList<QuadTreeNode>,
    /// Never less than the number of nodes in use.
    num_used: AtomicU32,
    max_used_to_add: u32,
}

impl QuadTreeAllocator {
    /// The number of nodes in use, for tests.
    #[doc(hidden)]
    pub fn num_used(&self) -> u32 {
        self.num_used.load(Relaxed)
    }

    fn get(&self, index: u32) -> &QuadTreeNode {
        self.nodes.get(index)
    }

    fn allocate(&self, is_update: bool) -> Result<u32, OutOfNodes> {
        let node = if self.num_used.fetch_add(1, Relaxed) < self.max_used_to_add || is_update {
            self.nodes.construct_object()
        } else {
            None
        };
        node.ok_or_else(|| {
            self.num_used.fetch_sub(1, Relaxed);
            OutOfNodes
        })
    }

    fn add_to_batch(&self, batch: &mut NodeBatch, node: u32) {
        self.nodes.add_object_to_batch(&mut batch.nodes, node);
        batch.len += 1;
    }

    fn free(&self, batch: NodeBatch) {
        self.nodes.destruct_object_batch(batch.nodes);
        self.num_used.fetch_sub(batch.len, Relaxed);
    }
}

/// The tree of one broad phase layer.
pub struct QuadTree {
    allocator: Arc<QuadTreeAllocator>,
    /// The current and the next root.
    roots: [AtomicU32; 2],
    root_index: AtomicU32,
    /// The nodes of the old tree.
    free_nodes: Mutex<NodeBatch>,
    changes: Changes,
}

/// In its own cache line, because many threads write it while others read the rest.
#[repr(align(64))]
struct Changes {
    num_bodies: AtomicU32,
    is_dirty: AtomicBool,
    /// If a tree that [`QuadTree::rebuild_prepare`] makes now can differ from this one. Not in C++.
    is_out_of_order: AtomicBool,
}

/// The new root of [`QuadTree::update_prepare`].
pub struct QuadTreeUpdateState {
    root: u32,
    new_nodes: Vec<u32>,
    /// The nodes of the current tree that are not in the new one.
    old_nodes: Vec<u32>,
    full_rebuild: bool,
    in_order: bool,
}

/// The tree of [`QuadTree::add_bodies_prepare`]: one body or a node.
#[derive(Clone, Copy)]
pub struct QuadTreeAddState {
    leaf: u32,
    leaf_bounds: AABox,
}

/// Changes the bits of a float to an integer with the same order, and back. The minimum of integers is one instruction,
/// that of floats is more: see [`sse_min`](rustyjolt_math::sse_min).
fn order(bits: u32) -> i32 {
    bits as i32 ^ (bits as i32 >> 31 & i32::MAX)
}

/// Divides the IDs into 2 groups by the centers of their boxes, and returns the start of the second.
fn partition<T>(ids: &mut [T], centers: &mut [Vec4]) -> usize {
    let n = ids.len();
    if n <= 4 {
        return n / 2;
    }
    let (mut min, mut max) = ([order(LARGE_FLOAT.to_bits()); 4], [order((-LARGE_FLOAT).to_bits()); 4]);
    for center in &*centers {
        let center = center.reinterpret_as_int().store_int4().map(order);
        (min, max) = (from_fn(|i| min[i].min(center[i])), from_fn(|i| max[i].max(center[i])));
    }
    // All 4 components are used, because the compiler makes slow code for 3
    let [mut min, mut max] = black_box([min, max]).map(|v| {
        let [x, y, z, w] = v.map(|v| f32::from_bits(order(v as u32) as u32));
        Vec4::new(x, y, z, w)
    });
    if Vec3::from(max - min).is_nan() {
        // Only the minimum of floats treats NaN as C++ does
        (min, max) = centers
            .iter()
            .fold((Vec4::replicate(LARGE_FLOAT), Vec4::replicate(-LARGE_FLOAT)), |(min, max), &center| {
                (Vec4::min(min, center), Vec4::max(max, center))
            });
    }
    let dimension = Vec3::from(max - min).get_highest_component_index();
    let split = 0.5 * (min + max)[dimension];

    let (mut start, mut end) = (0, n);
    while start < end {
        while start < end && centers[start][dimension] < split {
            start += 1;
        }
        while start < end && centers[end - 1][dimension] >= split {
            end -= 1;
        }
        if start < end {
            ids.swap(start, end - 1);
            centers.swap(start, end - 1);
            start += 1;
            end -= 1;
        }
    }
    // When all are on one side, divide them by number
    if start > 0 && start < n { start } else { n / 2 }
}

/// Divides the IDs into 4 groups: group `i` is from element `i` of the result up to the next.
fn partition4<T>(ids: &mut [T], centers: &mut [Vec4]) -> [usize; 5] {
    let middle = partition(ids, centers);
    let ((ids1, ids2), (centers1, centers2)) = (ids.split_at_mut(middle), centers.split_at_mut(middle));
    [0, partition(ids1, centers1), middle, middle + partition(ids2, centers2), ids1.len() + ids2.len()]
}

/// The arguments of `build_node` that stay the same.
struct Build<'a, F> {
    tree: &'a QuadTree,
    arrays: &'a BodyArrays,
    tracking: &'a [Tracking],
    /// From an element of the list to the ID of a body or node.
    get_id: F,
    /// Can use the nodes for updates.
    is_update: bool,
    /// The nodes of so many levels are marked as changed.
    max_depth_mark_changed: u32,
    /// All nodes that were made.
    new_nodes: Vec<u32>,
}

impl<F> Build<'_, F> {
    fn build_tree<T: Copy>(&mut self, ids: &mut [T]) -> Result<(u32, AABox), OutOfNodes>
    where
        F: Fn(T) -> u32,
    {
        let get_bounds = |id: &T| self.tree.get_node_or_body_bounds(self.arrays, (self.get_id)(*id));
        if let [id] = ids {
            return Ok(((self.get_id)(*id), get_bounds(id)));
        }
        let mut centers: Vec<_> = ids.iter().map(|id| Vec4::from_vec3(get_bounds(id).get_center(), 0.0)).collect();
        self.build_node(ids, &mut centers, 0)
    }

    /// C++ has a stack of 32 levels and writes behind its end when the bodies need more.
    fn build_node<T: Copy>(
        &mut self,
        ids: &mut [T],
        centers: &mut [Vec4],
        depth: u32,
    ) -> Result<(u32, AABox), OutOfNodes>
    where
        F: Fn(T) -> u32,
    {
        let index = self.tree.allocator.allocate(self.is_update)?;
        self.new_nodes.push(index);
        let split = partition4(ids, centers);
        let (mut children, mut bounds, mut node_bounds) = ([INVALID; 4], [EMPTY; 4], EMPTY);
        for c in 0..4 {
            let group = split[c]..split[c + 1];
            (children[c], bounds[c]) = match group.len() {
                0 => continue,
                1 => {
                    let id = (self.get_id)(ids[group.start]);
                    (id, self.tree.get_node_or_body_bounds(self.arrays, id))
                }
                _ => self.build_node(&mut ids[group.clone()], &mut centers[group], depth + 1)?,
            };
            node_bounds.encapsulate_box(&bounds[c]);
        }
        self.tree.allocator.get(index).set(depth < self.max_depth_mark_changed, children, &bounds);
        self.tree.link_children(self.tracking, index);
        Ok((index | IS_NODE, node_bounds))
    }
}

/// `tracking` is by body index, and `ids` are of bodies in the layer of the tree.
///
/// Add, remove, notify and query can run at the same time, but two of them not on the same body. Between `update_prepare`
/// and `update_finalize` only queries, `add_bodies_prepare` and `add_bodies_abort` can run. The nodes belong to the allocator: a tree that is dropped does not
/// free them, because all trees of a broad phase are dropped together with it.
impl QuadTree {
    /// Enough nodes for all trees. C++ calculates the number in `BroadPhaseQuadTree::Init`.
    pub fn new_allocator(max_bodies: u32) -> QuadTreeAllocator {
        let num_leaves = max_bodies.div_ceil(2).max(1); // Half full
        let num_nodes = num_leaves + num_leaves.div_ceil(3); // The sum of all levels
        // Twice, because an update builds a new tree while the old one exists. In whole pages as C++.
        let max_used_to_add = (2 * num_nodes).next_multiple_of(if cfg!(loom) { 1 } else { 256 });
        let nodes = FixedSizeFreeList::new(max_used_to_add + 2 * num_nodes, 1, QuadTreeNode::new);
        let allocator = QuadTreeAllocator { nodes, num_used: AtomicU32::new(0), max_used_to_add };
        #[cfg(not(loom))]
        debug_assert!(std::ptr::from_ref(allocator.get(1)).addr().is_multiple_of(64));
        allocator
    }

    /// An empty tree. Panics when there is no node for its root.
    pub fn new(allocator: Arc<QuadTreeAllocator>) -> Self {
        let root = allocator.allocate(false).expect("there is no node for the root of the tree");
        allocator.get(root).set(false, [INVALID; 4], &[EMPTY; 4]);
        Self {
            allocator,
            roots: [AtomicU32::new(root), AtomicU32::new(INVALID)],
            root_index: AtomicU32::new(0),
            free_nodes: Mutex::default(),
            changes: Changes {
                num_bodies: AtomicU32::new(0),
                is_dirty: AtomicBool::new(false),
                is_out_of_order: AtomicBool::new(false),
            },
        }
    }

    /// Acquire: pairs with the Release in `update_finalize`.
    fn get_current_root(&self) -> &AtomicU32 {
        &self.roots[self.root_index.load(Acquire) as usize]
    }

    /// Acquire: pairs with the exchange in `try_create_new_root`.
    fn get_root_node(&self) -> u32 {
        self.get_current_root().load(Acquire)
    }

    fn free_nodes(&self) -> MutexGuard<'_, NodeBatch> {
        self.free_nodes.lock().unwrap_or_else(PoisonError::into_inner)
    }

    fn free(&self, nodes: impl IntoIterator<Item = u32>) {
        let mut batch = NodeBatch::default();
        nodes.into_iter().for_each(|node| self.allocator.add_to_batch(&mut batch, node));
        self.allocator.free(batch);
    }

    fn get_body_location(&self, tracking: &[Tracking], id: BodyID) -> (u32, usize) {
        let location = tracking[id.get_index() as usize].body_location.load(Relaxed);
        debug_assert!(location != INVALID, "{id:?} is not in the tree");
        let (node, child) = (location & 0x3fff_ffff, location >> 30);
        debug_assert_eq!(
            self.allocator.get(node).children[child as usize].load(Relaxed),
            id.get_index_and_sequence_number()
        );
        (node, child as usize)
    }

    /// Tells a body or node where it is in the tree.
    fn set_parent(&self, tracking: &[Tracking], id: u32, node: u32, child: usize) {
        if id & IS_NODE != 0 {
            // Release: a thread that walks up from the child must see the contents of the parent
            self.allocator.get(id & !IS_NODE).parent.store(node, Release);
        } else {
            let location = node | (child as u32) << 30;
            tracking[BodyID::new(id).get_index() as usize].body_location.store(location, Relaxed);
        }
    }

    /// Tells the children of a node where they are.
    fn link_children(&self, tracking: &[Tracking], node: u32) {
        let children = self.allocator.get(node).load_children();
        for (c, id) in children.into_iter().enumerate().filter(|&(_, id)| id != INVALID) {
            self.set_parent(tracking, id, node, c);
        }
    }

    fn get_node_or_body_bounds(&self, arrays: &BodyArrays, id: u32) -> AABox {
        if id & IS_NODE != 0 {
            self.allocator.get(id & !IS_NODE).get_node_bounds()
        } else {
            arrays.get_bounds(BodyID::new(id).get_index())
        }
    }

    /// If there are bodies.
    pub fn has_bodies(&self) -> bool {
        self.changes.num_bodies.load(Relaxed) != 0
    }

    /// If something changed after the last update.
    pub fn is_dirty(&self) -> bool {
        self.changes.is_dirty.load(Relaxed)
    }

    /// If a tree that [`rebuild_prepare`](Self::rebuild_prepare) makes now can differ from this one. Not in C++.
    pub fn is_out_of_order(&self) -> bool {
        self.changes.is_out_of_order.load(Relaxed)
    }

    /// After a change of a box, also of one that got smaller.
    fn set_changed(&self, is_dirty: bool) {
        for (flag, set) in [(&self.changes.is_dirty, is_dirty), (&self.changes.is_out_of_order, true)] {
            // Many threads read the flags, so they are written only once
            if set && !flag.load(Relaxed) {
                flag.store(true, Relaxed);
            }
        }
    }

    /// If the old tree of the last update was freed.
    pub fn can_be_updated(&self) -> bool {
        self.free_nodes().len == 0
    }

    /// The bounding box of all bodies.
    pub fn get_bounds(&self) -> AABox {
        self.allocator.get(self.get_root_node()).get_node_bounds()
    }

    /// Frees the old tree. No query may run on it.
    pub fn discard_old_tree(&self) {
        self.roots[self.root_index.load(Relaxed) as usize ^ 1].store(INVALID, Relaxed);
        self.allocator.free(std::mem::take(&mut *self.free_nodes()));
    }

    /// Builds a new tree. Without `full_rebuild` it keeps the nodes that did not change. After an error the tree is as
    /// before.
    pub fn update_prepare(
        &self,
        arrays: &BodyArrays,
        tracking: &[Tracking],
        full_rebuild: bool,
    ) -> Result<QuadTreeUpdateState, OutOfNodes> {
        self.prepare(arrays, tracking, full_rebuild, false)
    }

    /// As `update_prepare` with `full_rebuild`, but the new tree depends only on the IDs and the boxes of the bodies, not on
    /// the tree before. Not in C++.
    pub fn rebuild_prepare(
        &self,
        arrays: &BodyArrays,
        tracking: &[Tracking],
    ) -> Result<QuadTreeUpdateState, OutOfNodes> {
        self.prepare(arrays, tracking, true, true)
    }

    fn prepare(
        &self,
        arrays: &BodyArrays,
        tracking: &[Tracking],
        full_rebuild: bool,
        in_order: bool,
    ) -> Result<QuadTreeUpdateState, OutOfNodes> {
        /// These levels, at most 1024 nodes, are built again by each update: a balance between the time of the update and the
        /// quality of the tree.
        const MAX_DEPTH_MARK_CHANGED: u32 = 5;

        debug_assert!(self.can_be_updated(), "call discard_old_tree first");
        self.changes.is_dirty.store(false, Relaxed);
        let root = self.get_root_node();
        // Step listeners run now: C++ compares no layer in this check
        self.validate_tree(arrays, tracking, root, !full_rebuild, false);

        // Collect all bodies and the nodes that did not change
        let mut ids = Vec::with_capacity(self.changes.num_bodies.load(Relaxed) as usize);
        let mut old_nodes = Vec::new();
        let mut stack = vec![root | IS_NODE];
        while let Some(id) = stack.pop() {
            if id & IS_NODE != 0 {
                let node = self.allocator.get(id & !IS_NODE);
                if full_rebuild || node.is_changed.load(Relaxed) != 0 {
                    stack.extend(node.load_children().into_iter().filter(|&id| id != INVALID));
                    old_nodes.push(id & !IS_NODE);
                    continue;
                }
            }
            ids.push(id);
        }
        if in_order {
            quick_sort(&mut ids, |a, b| a < b);
        }

        let (get_id, new_nodes) = (|id| id, Vec::new());
        let max_depth_mark_changed = MAX_DEPTH_MARK_CHANGED;
        let mut build =
            Build { tree: self, arrays, tracking, get_id, is_update: true, max_depth_mark_changed, new_nodes };
        let root = match ids[..] {
            [] => Ok((INVALID, EMPTY)),
            _ => build.build_tree(&mut ids),
        }
        .and_then(|(id, bounds)| {
            if id != INVALID && id & IS_NODE != 0 {
                self.allocator.get(id & !IS_NODE).parent.store(INVALID, Relaxed);
                return Ok(id & !IS_NODE);
            }
            // The root must be a node
            let root = self.allocator.allocate(true)?;
            build.new_nodes.push(root);
            let (children, bounds) = ([id, INVALID, INVALID, INVALID], [bounds, EMPTY, EMPTY, EMPTY]);
            self.allocator.get(root).set(false, children, &bounds);
            self.link_children(tracking, root);
            Ok(root)
        });
        let (new_root, new_nodes) = (root.unwrap_or(INVALID), build.new_nodes);
        let state = QuadTreeUpdateState { root: new_root, new_nodes, old_nodes, full_rebuild, in_order };
        if root.is_err() {
            self.discard_update(tracking, state);
            return Err(OutOfNodes);
        }
        Ok(state)
    }

    /// Uses the new tree.
    pub fn update_finalize(&self, arrays: &BodyArrays, tracking: &[Tracking], state: QuadTreeUpdateState) {
        {
            let mut free_nodes = self.free_nodes();
            state.old_nodes.iter().for_each(|&node| self.allocator.add_to_batch(&mut free_nodes, node));
        }
        // Queries that run now can use the old tree until `discard_old_tree`
        let new_root_index = self.root_index.load(Relaxed) ^ 1;
        debug_assert_eq!(self.roots[new_root_index as usize].load(Relaxed), INVALID);
        self.roots[new_root_index as usize].store(state.root, Relaxed);
        // Release: a query that sees the new index sees the root and all its nodes
        self.root_index.store(new_root_index, Release);
        self.changes.is_out_of_order.store(!state.in_order, Relaxed);
        self.validate_tree(arrays, tracking, state.root, !state.full_rebuild, true);
    }

    /// Frees the new tree, after a panic in the step. Then the tree is as before the update. Not in C++.
    pub fn discard_update(&self, tracking: &[Tracking], state: QuadTreeUpdateState) {
        self.free(state.new_nodes);
        // The bodies and the nodes that did not change were moved to the new tree
        let root = self.get_root_node();
        let mut stack = vec![root];
        while let Some(node) = stack.pop() {
            self.link_children(tracking, node);
            let children = self.allocator.get(node).load_children();
            let is_node = |id: &u32| *id != INVALID && id & IS_NODE != 0;
            stack.extend(children.into_iter().filter(is_node).map(|id| id & !IS_NODE));
        }
        self.set_changed(true);
    }

    /// Builds a tree of new bodies.
    pub fn add_bodies_prepare(
        &self,
        arrays: &BodyArrays,
        tracking: &[Tracking],
        ids: &mut [BodyID],
    ) -> Result<QuadTreeAddState, OutOfNodes> {
        debug_assert!(!ids.is_empty());
        // No node is marked as changed. So they stay together, and the next update is faster.
        let (get_id, new_nodes) = (BodyID::get_index_and_sequence_number, Vec::new());
        let mut build =
            Build { tree: self, arrays, tracking, get_id, is_update: false, max_depth_mark_changed: 0, new_nodes };
        match build.build_tree(ids) {
            Ok((leaf, leaf_bounds)) => Ok(QuadTreeAddState { leaf, leaf_bounds }),
            Err(error) => {
                self.free(build.new_nodes);
                for id in ids {
                    tracking[id.get_index() as usize].body_location.store(INVALID, Relaxed);
                }
                Err(error)
            }
        }
    }

    /// Adds that tree. After an error the caller must abort with the same bodies.
    pub fn add_bodies_finalize(
        &self,
        tracking: &[Tracking],
        num_bodies: u32,
        state: QuadTreeAddState,
    ) -> Result<(), OutOfNodes> {
        self.set_changed(true);
        let root = self.get_current_root();
        loop {
            let old = root.load(Acquire);
            if self.try_insert_leaf(tracking, old, &state) || self.try_create_new_root(tracking, root, old, &state)? {
                break;
            }
        }
        self.changes.num_bodies.fetch_add(num_bodies, Relaxed);
        Ok(())
    }

    /// Puts the leaf in a free place of a node.
    fn try_insert_leaf(&self, tracking: &[Tracking], index: u32, state: &QuadTreeAddState) -> bool {
        let QuadTreeAddState { leaf, leaf_bounds } = state;
        if leaf & IS_NODE != 0 {
            self.set_parent(tracking, *leaf, index, 0); // No other thread knows the leaf
        }
        // Release: publishes the nodes below the leaf. Acquire: pairs with `remove_bodies`, so that the new box comes
        // after the empty one.
        let node = self.allocator.get(index);
        let claim = |c: &usize| node.children[*c].compare_exchange(INVALID, *leaf, AcqRel, Relaxed).is_ok();
        let Some(child) = (0..4).find(claim) else { return false };
        debug_assert_eq!(values(&node.get_child_bounds()[child]), values(&EMPTY), "a free place has an empty box");
        if leaf & IS_NODE == 0 {
            self.set_parent(tracking, *leaf, index, child);
        }
        // Now queries can find it
        node.set_child_bounds(child, leaf_bounds);
        self.widen_and_mark_node_and_parents_changed(index, leaf_bounds);
        true
    }

    /// Puts a new root above the leaf and the old root.
    fn try_create_new_root(
        &self,
        tracking: &[Tracking],
        root: &AtomicU32,
        old: u32,
        state: &QuadTreeAddState,
    ) -> Result<bool, OutOfNodes> {
        // The largest box for the old root, because other threads can change it now
        const EVERYTHING: AABox = AABox::new(Vec3::replicate(-LARGE_FLOAT), Vec3::replicate(LARGE_FLOAT));
        let QuadTreeAddState { leaf, leaf_bounds } = *state;
        let new = self.allocator.allocate(false)?;
        let children = [old | IS_NODE, leaf, INVALID, INVALID];
        self.allocator.get(new).set(true, children, &[EVERYTHING, leaf_bounds, EMPTY, EMPTY]);
        if leaf & IS_NODE != 0 {
            self.set_parent(tracking, leaf, new, 1);
        }
        // Release: publishes the new root and the nodes below the leaf
        if root.compare_exchange(old, new, Release, Relaxed).is_err() {
            self.free([new]);
            return Ok(false);
        }
        if leaf & IS_NODE == 0 {
            self.set_parent(tracking, leaf, new, 1);
        }
        self.set_parent(tracking, old | IS_NODE, new, 0);
        Ok(true)
    }

    /// Stops at the first changed node: the nodes above it are changed too.
    fn mark_node_and_parents_changed(&self, mut index: u32) {
        while index != INVALID && self.allocator.get(index).mark_changed() {
            index = self.allocator.get(index).parent.load(Acquire);
        }
    }

    /// Stops at a parent that is large enough. Another thread may have made it larger and not yet the one above it. So
    /// a query is sure to find the new box only after all these calls have ended, as in C++.
    fn widen_and_mark_node_and_parents_changed(&self, mut index: u32, bounds: &AABox) {
        loop {
            let node = self.allocator.get(index);
            node.mark_changed();
            // Acquire: pairs with `set_parent`
            let parent = node.parent.load(Acquire);
            if parent == INVALID {
                return;
            }
            let parent_node = self.allocator.get(parent);
            let child = parent_node.children.iter().position(|id| id.load(Relaxed) == index | IS_NODE);
            let child = child.expect("a node stays in its parent until the tree is updated");
            if !parent_node.encapsulate_child_bounds(child, bounds) {
                return self.mark_node_and_parents_changed(parent);
            }
            index = parent;
        }
    }

    /// Frees that tree.
    pub fn add_bodies_abort(&self, tracking: &[Tracking], state: QuadTreeAddState) {
        let (mut nodes, mut stack) = (Vec::new(), vec![state.leaf]);
        while let Some(id) = stack.pop() {
            if id & IS_NODE == 0 {
                tracking[BodyID::new(id).get_index() as usize].body_location.store(INVALID, Relaxed);
            } else {
                let children = self.allocator.get(id & !IS_NODE).load_children();
                stack.extend(children.into_iter().filter(|&id| id != INVALID));
                nodes.push(id & !IS_NODE);
            }
        }
        self.free(nodes);
    }

    /// Removes bodies.
    pub fn remove_bodies(&self, tracking: &[Tracking], ids: &[BodyID]) {
        self.set_changed(true);
        for &id in ids {
            let (index, child) = self.get_body_location(tracking, id);
            tracking[id.get_index() as usize].body_location.store(INVALID, Relaxed);
            let node = self.allocator.get(index);
            node.set_child_bounds(child, &EMPTY);
            // Release: gives the place, with the empty box, to the next `try_insert_leaf`
            node.children[child].store(INVALID, Release);
            // The boxes above stay as they are, until an update
            self.mark_node_and_parents_changed(index);
        }
        self.changes.num_bodies.fetch_sub(ids.len() as u32, Relaxed);
    }

    /// Makes the boxes of the nodes larger.
    pub fn notify_bodies_aabb_changed(&self, arrays: &BodyArrays, tracking: &[Tracking], ids: &[BodyID]) {
        for &id in ids {
            let bounds = arrays.get_bounds(id.get_index());
            let (index, child) = self.get_body_location(tracking, id);
            let grows = self.allocator.get(index).encapsulate_child_bounds(child, &bounds);
            self.set_changed(grows);
            if grows {
                self.widen_and_mark_node_and_parents_changed(index, &bounds);
            }
        }
    }

    /// C++ `WalkTree` for the queries without a fraction. `test` gives the boxes that the query hits.
    #[inline(always)]
    fn collide(
        &self,
        collector: &mut CollideShapeBodyCollector,
        filter: &dyn ObjectLayerFilter,
        tracking: &[Tracking],
        test: impl Fn(&AABox4) -> UVec4,
    ) {
        let (mut stack, mut len) = (Stack::new(self.get_root_node() | IS_NODE), 1);
        while let Some(id) = stack.pop(&mut len) {
            if id & IS_NODE == 0 {
                let id = BodyID::new(id);
                // The body is not locked: when it is being removed, it has no layer
                let layer = tracking[id.get_index() as usize].object_layer();
                if layer != OBJECT_LAYER_INVALID && filter.should_collide(layer) {
                    collector.add_hit(&id);
                    if collector.should_early_out() {
                        return;
                    }
                }
            } else if id != INVALID {
                let node = self.allocator.get(id & !IS_NODE);
                let hits = test(&node.load_child_bounds());
                let children = UVec4::load_int4(&node.load_children());
                len = stack.push(len, UVec4::sort4_true(hits, children).store_int4(), hits.count_trues() as usize);
            }
        }
    }

    /// C++ `WalkTree` for casts, the closest box first. `test` gives the fraction of the hit with each box.
    #[inline(always)]
    fn cast<T: CollisionCollectorTraits>(
        &self,
        collector: &mut (dyn CollisionCollector<BroadPhaseCastResult, T> + '_),
        get_early_out_fraction: impl Fn(&(dyn CollisionCollector<BroadPhaseCastResult, T> + '_)) -> f32,
        filter: &dyn ObjectLayerFilter,
        tracking: &[Tracking],
        test: impl Fn(&AABox4) -> Vec4,
    ) {
        let (mut stack, mut len) = (Stack::new((self.get_root_node() | IS_NODE, f32::NEG_INFINITY)), 1);
        // Only a hit changes it
        let mut early_out_fraction = get_early_out_fraction(collector);
        while let Some((id, fraction)) = stack.pop(&mut len) {
            let is_closer = fraction < early_out_fraction; // Not for NaN
            if !is_closer {
                continue;
            }
            if id & IS_NODE == 0 {
                let body_id = BodyID::new(id);
                let layer = tracking[body_id.get_index() as usize].object_layer();
                if layer != OBJECT_LAYER_INVALID && filter.should_collide(layer) {
                    collector.add_hit(&BroadPhaseCastResult { body_id, fraction });
                    if collector.should_early_out() {
                        return;
                    }
                    early_out_fraction = get_early_out_fraction(collector);
                }
            } else if id != INVALID {
                let node = self.allocator.get(id & !IS_NODE);
                let mut fractions = test(&node.load_child_bounds());
                let limit = Vec4::replicate(early_out_fraction);
                let hits = Vec4::less(fractions, limit);
                let num_hits = hits.count_trues() as usize;
                if num_hits == 0 {
                    continue;
                }
                let mut children = UVec4::load_int4(&node.load_children());
                // Most nodes have 1 hit, which needs no sorting. With a NaN, C++ can take another child than the hit.
                if num_hits == 1 && Vec4::greater_or_equal(fractions, limit).count_trues() == 3 {
                    let i = hits.get_trues().trailing_zeros() as usize % 4;
                    // Not from `store_float4`, whose index is a `match`
                    let fraction = f32::from_bits(fractions.reinterpret_as_int().store_int4()[i]);
                    len = stack.push(len, [(children.store_int4()[i], fraction); 4], 1);
                    continue;
                }
                // C++ `SortReverseAndStore`: from high to low, without those that are too far
                Vec4::sort4_reverse(&mut fractions, &mut children);
                let children = children.shift_components4_minus(num_hits).store_int4();
                let fractions = fractions.reinterpret_as_int().shift_components4_minus(num_hits).store_int4();
                len = stack.push(len, from_fn(|i| (children[i], f32::from_bits(fractions[i]))), num_hits);
            }
        }
    }

    /// See [`BroadPhaseQuery::cast_ray`].
    pub fn cast_ray(
        &self,
        ray: &RayCast,
        collector: &mut RayCastBodyCollector,
        filter: &dyn ObjectLayerFilter,
        tracking: &[Tracking],
    ) {
        let inv_direction = RayInvDirection::new(ray.direction);
        self.cast(
            collector,
            |c| c.get_early_out_fraction(),
            filter,
            tracking,
            |b| ray_aabox4(ray.origin, &inv_direction, b),
        );
    }

    /// See [`BroadPhaseQuery::collide_aabox`].
    pub fn collide_aabox(
        &self,
        box_: &AABox,
        collector: &mut CollideShapeBodyCollector,
        filter: &dyn ObjectLayerFilter,
        tracking: &[Tracking],
    ) {
        self.collide(collector, filter, tracking, |b| aabox4_vs_box(box_, b));
    }

    /// See [`BroadPhaseQuery::collide_sphere`].
    pub fn collide_sphere(
        &self,
        center: Vec3,
        radius: f32,
        collector: &mut CollideShapeBodyCollector,
        filter: &dyn ObjectLayerFilter,
        tracking: &[Tracking],
    ) {
        let radius_sq = square(radius);
        self.collide(collector, filter, tracking, |b| aabox4_vs_sphere(center, radius_sq, b));
    }

    /// See [`BroadPhaseQuery::collide_point`].
    pub fn collide_point(
        &self,
        point: Vec3,
        collector: &mut CollideShapeBodyCollector,
        filter: &dyn ObjectLayerFilter,
        tracking: &[Tracking],
    ) {
        self.collide(collector, filter, tracking, |b| aabox4_vs_point(point, b));
    }

    /// See [`BroadPhaseQuery::collide_oriented_box`].
    pub fn collide_oriented_box(
        &self,
        box_: &OrientedBox,
        collector: &mut CollideShapeBodyCollector,
        filter: &dyn ObjectLayerFilter,
        tracking: &[Tracking],
    ) {
        self.collide(collector, filter, tracking, |b| aabox4_vs_oriented_box(box_, b, 1.0e-6));
    }

    /// See [`BroadPhaseQuery::cast_aabox`].
    pub fn cast_aabox(
        &self,
        box_: &AABoxCast,
        collector: &mut CastShapeBodyCollector,
        filter: &dyn ObjectLayerFilter,
        tracking: &[Tracking],
    ) {
        let (origin, extent) = (box_.box_.get_center(), box_.box_.get_extent());
        let inv_direction = RayInvDirection::new(box_.direction);
        self.cast(
            collector,
            |c| c.get_positive_early_out_fraction(),
            filter,
            tracking,
            |b| ray_aabox4(origin, &inv_direction, &aabox4_enlarge_with_extent(extent, b)),
        );
    }

    /// See [`BroadPhase::find_colliding_pairs`].
    pub fn find_colliding_pairs(
        &self,
        bodies: Bodies,
        active_ids: &[BodyID],
        speculative_contact_distance: f32,
        filter: &dyn ObjectLayerPairFilter,
        collector: &mut BodyPairCollector,
    ) {
        let (root, arrays) = (self.get_root_node(), bodies.arrays());
        let has_filter = |id: BodyID| arrays.get_flag(id.get_index(), body_flags::HAS_GROUP_FILTER);
        let (mut stack, mut len) = (Stack::new(INVALID), 0);
        for &body_a in active_ids {
            let body1 = bodies.get(body_a.get_index());
            let has_filter1 = has_filter(body_a);
            let (layer1, mut bounds) = (body1.get_object_layer(), body1.get_world_space_bounds());
            bounds.expand_by(Vec3::replicate(speculative_contact_distance));
            len = stack.push(len, [root | IS_NODE; 4], 1);
            while let Some(id) = stack.pop(&mut len) {
                if id & IS_NODE == 0 {
                    let body_b = BodyID::new(id);
                    let index = body_b.get_index();
                    // The box in the tree can be larger than that of the body. C++ tests it last. Here it comes before the cold
                    // data of the body, which is far away in memory, if there is no group filter that could see it.
                    let overlaps = || bounds.overlaps(&arrays.get_bounds(index));
                    if body_a != body_b
                        && filter.should_collide(layer1, arrays.get_object_layer(index))
                        && (has_filter1 || has_filter(body_b) || overlaps())
                        && body1.find_colliding_pairs_can_collide(bodies.get(index))
                        && overlaps()
                    {
                        collector.add_hit(&BodyPair { body_a, body_b });
                    }
                } else if id != INVALID {
                    let node = self.allocator.get(id & !IS_NODE);
                    let hits = aabox4_vs_box(&bounds, &node.load_child_bounds());
                    // Also without a hit: the CPU cannot guess a branch here
                    let children = UVec4::load_int4(&node.load_children());
                    let num_hits = hits.store_int4().iter().fold(0, |n: u32, &hit| n.wrapping_sub(hit));
                    len = stack.push(len, UVec4::sort4_true(hits, children).store_int4(), num_hits as usize);
                }
            }
        }
        debug_assert_eq!(self.get_root_node(), root, "the tree was updated during the search");
    }

    /// In debug builds: the links, boxes and layers of a tree that no thread changes are correct.
    /// `check_bodies` is false in a full rebuild: then other threads can change bodies, and tell the tree later.
    /// `check_layers` is false when a step listener can have changed the object layer of a body and not yet the
    /// tracked one.
    fn validate_tree(
        &self,
        arrays: &BodyArrays,
        tracking: &[Tracking],
        root: u32,
        check_bodies: bool,
        check_layers: bool,
    ) {
        if !cfg!(all(debug_assertions, not(loom))) {
            return;
        }
        let (mut num_bodies, mut stack) = (0, vec![(root, INVALID)]);
        while let Some((index, parent)) = stack.pop() {
            let node = self.allocator.get(index);
            assert_eq!(node.parent.load(Relaxed), parent);
            let is_changed = |index| self.allocator.get(index).is_changed.load(Relaxed) != 0;
            assert!(parent == INVALID || is_changed(parent) || !is_changed(index), "the parent must be changed too");
            let children = node.load_children().into_iter().zip(node.get_child_bounds());
            for (c, (id, bounds)) in children.enumerate().filter(|(_, (id, _))| *id != INVALID) {
                let child_bounds = self.get_node_or_body_bounds(arrays, id);
                if id & IS_NODE != 0 {
                    stack.push((id & !IS_NODE, index));
                    // The box is not valid when all children were removed
                    assert!(bounds.contains_box(&child_bounds) || !child_bounds.is_valid());
                } else {
                    let id = BodyID::new(id);
                    num_bodies += 1;
                    assert_eq!(self.get_body_location(tracking, id), (index, c));
                    if check_bodies {
                        let layer = tracking[id.get_index() as usize].object_layer();
                        assert!(!check_layers || layer == arrays.get_object_layer(id.get_index()), "{id:?}");
                        assert!(bounds.contains_box(&child_bounds), "{id:?} moved without notify_bodies_aabb_changed");
                    }
                }
            }
        }
        assert_eq!(num_bodies, self.changes.num_bodies.load(Relaxed));
    }

    /// All nodes of the current tree, for the comparison with C++: index, parent, is changed, children, and the
    /// bounds as bits.
    #[doc(hidden)]
    pub fn dump(&self) -> Vec<[u32; 31]> {
        let (mut nodes, mut stack) = (Vec::new(), vec![self.get_root_node() | IS_NODE]);
        while let Some(id) = stack.pop() {
            if id == INVALID || id & IS_NODE == 0 {
                continue;
            }
            let node = self.allocator.get(id & !IS_NODE);
            let AABox4 { min, max } = node.load_child_bounds();
            let children = node.load_children();
            let mut words = vec![id & !IS_NODE, node.parent.load(Relaxed), node.is_changed.load(Relaxed)];
            words.extend(children);
            words.extend(min.iter().chain(&max).flat_map(|v| v.reinterpret_as_int().store_int4()));
            nodes.push(from_fn(|i| words[i]));
            stack.extend(children);
        }
        nodes
    }
}

#[cfg(all(test, not(loom)))]
mod tests {
    use super::*;
    use crate::sort_reverse_and_store::sort_reverse_and_store;
    use rustyjolt_core::hash_combine;
    use rustyjolt_testkit::{Golden, In, Out, Random};

    struct World {
        arrays: BodyArrays,
        tracking: Vec<Tracking>,
        tree: QuadTree,
    }

    impl World {
        /// The nodes are for `max_bodies / divisor` bodies.
        fn new(max_bodies: u32, divisor: u32) -> Self {
            let arrays = BodyArrays::new(max_bodies);
            let tracking: Vec<_> = (0..max_bodies).map(|_| Tracking::default()).collect();
            for (b, tracking) in (0..).zip(&tracking) {
                arrays.set_layers(b, ObjectLayer(0), BroadPhaseLayer(0));
                tracking.set_layers(BroadPhaseLayer(0), ObjectLayer(0));
                arrays.set_bounds(b, &AABox::from_center_and_radius(10.0 * b as f32 * Vec3::one(), 1.0));
            }
            Self { arrays, tracking, tree: QuadTree::new(Arc::new(QuadTree::new_allocator(max_bodies / divisor))) }
        }

        fn add(&self, bodies: std::ops::Range<u32>) -> Result<(), OutOfNodes> {
            let mut ids: Vec<_> = bodies.map(id).collect();
            let state = self.tree.add_bodies_prepare(&self.arrays, &self.tracking, &mut ids)?;
            let result = self.tree.add_bodies_finalize(&self.tracking, ids.len() as u32, state);
            if result.is_err() {
                self.tree.add_bodies_abort(&self.tracking, state);
            }
            result
        }

        fn update(&self, full_rebuild: bool) -> Result<QuadTreeUpdateState, OutOfNodes> {
            self.tree.discard_old_tree();
            self.tree.update_prepare(&self.arrays, &self.tracking, full_rebuild)
        }

        fn finalize(&self, state: QuadTreeUpdateState) {
            self.tree.update_finalize(&self.arrays, &self.tracking, state);
        }

        /// Each body is found at its place, and only if it is in the tree.
        fn check(&self, bodies: std::ops::Range<u32>) {
            self.tree.validate_tree(&self.arrays, &self.tracking, self.tree.get_root_node(), true, true);
            assert_eq!(self.tree.has_bodies(), !bodies.is_empty());
            for b in 0..self.arrays.len() {
                let mut hits = AllHitCollisionCollector::<BodyID, CollisionCollectorTraitsCollideShape>::default();
                self.tree.collide_aabox(&self.arrays.get_bounds(b), &mut hits, &(), &self.tracking);
                assert_eq!(hits.hits.contains(&id(b)), bodies.contains(&b), "body {b}");
                let location = self.tracking[b as usize].body_location.load(Relaxed);
                assert_eq!(location != INVALID, bodies.contains(&b));
            }
        }

        /// How many nodes can be allocated.
        fn num_free_nodes(&self) -> usize {
            let nodes: Vec<_> = std::iter::from_fn(|| self.tree.allocator.allocate(false).ok()).collect();
            self.tree.free(nodes.iter().copied());
            nodes.len()
        }
    }

    fn id(index: u32) -> BodyID {
        BodyID::with_sequence_number(index, 1)
    }

    /// See `sPairs` in `oracle/src/PhysQuadTree.cpp`. It is here because only this crate can give a body its ID.
    fn pairs(i: &mut In, o: &mut Out) {
        #[derive(Default)]
        struct Hits(u64, u32);

        impl CollisionCollector<BodyPair, CollisionCollectorTraitsCollideShape> for Hits {
            // The search ignores it
            fn get_early_out_fraction(&self) -> f32 {
                -f32::MAX
            }
            fn reset_early_out_fraction(&mut self, _: f32) {}
            fn set_context(&mut self, _: Option<&TransformedShape>) {}
            fn get_context(&self) -> Option<&TransformedShape> {
                None
            }
            fn add_hit(&mut self, hit: &BodyPair) {
                hash_combine(&mut self.0, &hit.body_a.get_index_and_sequence_number());
                hash_combine(&mut self.0, &hit.body_b.get_index_and_sequence_number());
                self.1 += 1;
            }
        }

        struct NotSum;

        impl ObjectLayerPairFilter for NotSum {
            fn should_collide(&self, layer1: ObjectLayer, layer2: ObjectLayer) -> bool {
                layer1.0 + layer2.0 != 3
            }
        }

        fn range3(random: &mut Random, min: f32, max: f32) -> Vec3 {
            let [x, y, z] = [(); 3].map(|()| min + (max - min) * ((random.bits() >> 8) as f32 / 16_777_216.0));
            Vec3::new(x, y, z)
        }

        let random = &mut Random::new(i.u32());
        let (num_bodies, space) = [(1, 6.0), (10, 13.0), (300, 40.0), (3000, 87.0)][i.u32() as usize];
        let world = World::new(num_bodies, 1);
        let World { arrays, tracking, tree } = &world;
        let set_bounds = |random: &mut Random, b: u32| {
            let (center, half) = (range3(random, 0.0, space), range3(random, 0.5, 3.0));
            arrays.set_bounds(b, &AABox::new(center - half, center + half));
        };
        let (mut cold, mut active) = (Vec::new(), Vec::new());
        for b in 0..num_bodies {
            let r = random.bits();
            arrays.set_flag(b, body_flags::HAS_MOTION_PROPERTIES, true);
            arrays.set_motion_type(
                b,
                [EMotionType::Static, EMotionType::Kinematic, EMotionType::Dynamic][r as usize % 3],
            );
            let layer = ObjectLayer(((r >> 2) % 4) as _);
            arrays.set_layers(b, layer, BroadPhaseLayer(0));
            tracking[b as usize].set_layers(BroadPhaseLayer(0), layer);
            arrays.set_flag(b, body_flags::IS_SENSOR, (r >> 4).is_multiple_of(8));
            arrays.set_flag(b, body_flags::COLLIDE_KINEMATIC_VS_NON_DYNAMIC, (r >> 4) % 8 == 1);
            cold.push(Some(ColdBody { id: id(b), ..ColdBody::new(SphereShape::new(1.0, None).unwrap().into()) }));
            set_bounds(random, b);
            if !r.is_multiple_of(3) && !(r >> 8).is_multiple_of(4) {
                active.push(id(b));
            }
        }
        for a in (1..active.len()).rev() {
            active.swap(a, random.bits() as usize % (a + 1));
        }
        let mut order: Vec<_> = (0..num_bodies).map(id).collect();
        let state = tree.add_bodies_prepare(arrays, tracking, &mut order).unwrap();
        tree.add_bodies_finalize(tracking, num_bodies, state).unwrap();
        if active.is_empty() {
            return;
        }
        (0..).zip(&active).for_each(|(a, id)| arrays.set_index_in_active_bodies(id.get_index(), a));
        let cold = ColdShards::new(vec![cold]);

        let mut hash = 0;
        order.iter().for_each(|id| hash_combine(&mut hash, &id.get_index_and_sequence_number()));
        for step in 0..4 {
            let mut hits = Hits(hash, 0);
            tree.find_colliding_pairs(Bodies::new(arrays, &cold), &active, 0.02 * step as f32, &NotSum, &mut hits);
            hash = hits.0;
            o.u32(hits.1);
            o.u64(hash);
            for id in &active {
                if random.bits().is_multiple_of(4) {
                    set_bounds(random, id.get_index());
                    tree.notify_bodies_aabb_changed(arrays, tracking, &[*id]);
                }
            }
            if step == 1 {
                world.finalize(world.update(false).unwrap());
            }
        }
    }

    #[test]
    fn golden_pairs() {
        Golden::load("physics.quad_tree_pairs").check("pairs", pairs);
    }

    #[test]
    fn number_of_nodes() {
        // 1500 leaves and 500 nodes above them, twice, in pages of 256
        let world = World::new(3000, 1);
        assert_eq!(world.num_free_nodes(), 4096 - 1);
        assert_eq!(World::new(0, 1).num_free_nodes(), 256 - 1);
    }

    /// C++ writes behind the end of its stack when a tree has more than 32 levels.
    #[test]
    fn tree_with_many_levels() {
        let world = World::new(300, 1);
        for b in 0..300 {
            let mut center = Vec3::zero();
            center.set_component(b as usize % 3, f32::from_bits((b / 3 + 70) << 23)); // Powers of 2
            world.arrays.set_bounds(b, &AABox::new(center, center));
        }
        world.add(0..300).unwrap();
        world.check(0..300);
        world.finalize(world.update(true).unwrap());
        world.check(0..300);
    }

    /// A cast visits the children in the order of `sort_reverse_and_store`, also with equal fractions and NaN.
    #[test]
    fn order_of_cast() {
        const FRACTIONS: [f32; 5] = [f32::NAN, 0.25, 0.5, 0.75, 2.0];
        type Hits = AllHitCollisionCollector<BroadPhaseCastResult, CollisionCollectorTraitsCastRay>;
        let world = World::new(4, 1);
        world.add(0..4).unwrap();
        world.finalize(world.update(true).unwrap()); // Puts them in one node
        let root = world.tree.allocator.get(world.tree.get_root_node());
        for i in 0..5_usize.pow(4) {
            let fractions: [f32; 4] = from_fn(|child| FRACTIONS[i / 5_usize.pow(child as u32) % 5]);
            let [x, y, z, w] = fractions;
            let (mut children, mut sorted) = (UVec4::load_int4(&root.load_children()), [0.0; 4]);
            let n = sort_reverse_and_store(Vec4::new(x, y, z, w), 1.0, &mut children, &mut sorted);
            let children = children.store_int4();
            // The walk skips NaN
            let expected: Vec<_> = (0..n).rev().map(|i| (children[i], sorted[i])).filter(|hit| hit.1 < 1.0).collect();

            let mut hits = Hits::default();
            world.tree.cast(&mut hits, |_| 1.0, &(), &world.tracking, |_| Vec4::new(x, y, z, w));
            let hits: Vec<_> =
                hits.hits.iter().map(|hit| (hit.body_id.get_index_and_sequence_number(), hit.fraction)).collect();
            assert_eq!(hits, expected, "{fractions:?}");
        }
    }

    #[test]
    fn stack_that_is_full() {
        let (mut stack, mut len, mut expected, mut random) = (Stack::new(0), 1, vec![0], Random::default());
        for round in 0..2000 {
            let n = random.bits() as usize % 5;
            let values: [u32; 4] = from_fn(|i| 4 * round + i as u32);
            len = stack.push(len, values, n);
            expected.extend(&values[..n]);
            // First it grows, then it shrinks
            for _ in 0..if round < 1000 { 1 } else { 4 } {
                assert_eq!(stack.pop(&mut len), expected.pop());
            }
        }
        while let Some(v) = expected.pop() {
            assert_eq!(stack.pop(&mut len), Some(v));
        }
        assert_eq!(stack.pop(&mut len), None);
    }

    /// `_mm_min_ps` forgets all values before a NaN. The golden files have no NaN, because C++ differs on arm64.
    #[test]
    fn partition_with_nan() {
        let mut centers = [0.0, 1.0, f32::NAN, 10.0, 13.0, 11.0, 12.0].map(|x| Vec4::new(x, 0.0, 0.0, 0.0));
        let mut ids = [0, 1, 2, 3, 4, 5, 6];
        // At 11.5, and NaN is on neither side
        assert_eq!((partition(&mut ids, &mut centers), ids), (4, [0, 1, 5, 3, 4, 2, 6]));
    }

    /// Bodies can move during a full rebuild.
    #[test]
    fn move_during_full_rebuild() {
        let world = World::new(10, 1);
        world.add(0..10).unwrap();
        let state = world.update(true).unwrap();
        world.arrays.set_bounds(3, &AABox::from_center_and_radius(500.0 * Vec3::one(), 1.0));
        world.finalize(state);
        world.tree.notify_bodies_aabb_changed(&world.arrays, &world.tracking, &[id(3)]);
        world.check(0..10);
    }

    /// In C++ the program stops.
    #[test]
    fn out_of_nodes() {
        // 256 nodes
        let world = World::new(2000, 100);
        let mut n = 0;
        while world.num_free_nodes() > 10 {
            world.add(n..n + 1).unwrap();
            n += 1;
        }
        // A batch and an update need more nodes than there are. They change nothing.
        let nodes = world.tree.dump();
        assert_eq!(world.add(n..2000), Err(OutOfNodes));
        assert_eq!(world.update(true).err(), Some(OutOfNodes));
        assert_eq!(world.update(false).err(), Some(OutOfNodes));
        assert!(world.tree.is_dirty() && world.tree.can_be_updated());
        assert_eq!((world.tree.dump(), world.num_free_nodes()), (nodes, 10));
        world.check(0..n);
        // The same for a new root
        while world.add(n..n + 1).is_ok() {
            n += 1;
        }
        assert_eq!(world.num_free_nodes(), 0);
        world.check(0..n);
        // Places of removed bodies can be used
        world.tree.remove_bodies(&world.tracking, &[id(n - 1)]);
        world.check(0..n - 1);
        world.add(n - 1..n).unwrap();
        world.check(0..n);
    }

    /// A step that panics between the two functions gives the new tree back.
    #[test]
    fn discarded_update() {
        let world = World::new(1000, 1);
        world.add(0..600).unwrap();
        world.finalize(world.update(true).unwrap());
        world.tree.discard_old_tree();
        for full_rebuild in [false, true] {
            // Now there are changed nodes and others
            let n = if full_rebuild { 1000 } else { 800 };
            world.add(n - 200..n).unwrap();
            world.tree.remove_bodies(&world.tracking, &[id(3)]);
            world.add(3..4).unwrap();
            let (nodes, num_free_nodes) = (world.tree.dump(), world.num_free_nodes());
            let state = world.update(full_rebuild).unwrap();
            assert_eq!(state.old_nodes.len() == nodes.len(), full_rebuild);
            world.tree.discard_update(&world.tracking, state);
            assert_eq!((world.tree.dump(), world.num_free_nodes()), (nodes, num_free_nodes));
            assert!(world.tree.is_dirty());
            world.check(0..n);
            world.finalize(world.update(false).unwrap());
            world.check(0..n);
            world.tree.discard_old_tree();
        }
    }

    /// The new root is the old root when nothing changed, and an empty tree has a root too.
    #[test]
    fn update_without_changes() {
        let world = World::new(300, 1);
        for n in [0, 300] {
            if n > 0 {
                world.add(0..n).unwrap();
            }
            for _ in 0..3 {
                world.finalize(world.update(false).unwrap());
                world.check(0..n);
                let state = world.update(false).unwrap();
                world.tree.discard_update(&world.tracking, state);
                world.check(0..n);
            }
        }
        world.tree.remove_bodies(&world.tracking, &(0..300).map(id).collect::<Vec<_>>());
        world.check(0..0);
        world.finalize(world.update(false).unwrap());
        world.tree.discard_old_tree();
        assert_eq!(world.num_free_nodes(), 512 - 1);
    }

    /// A query can find a body that another thread removes: then it has no layer.
    #[test]
    fn body_without_layer() {
        let world = World::new(2, 1);
        world.add(0..2).unwrap();
        world.tracking[0].set_layers(BROAD_PHASE_LAYER_INVALID, OBJECT_LAYER_INVALID);
        let everywhere = AABox::from_center_and_radius(Vec3::zero(), 100.0);
        let mut hits = AllHitCollisionCollector::<BodyID, CollisionCollectorTraitsCollideShape>::default();
        world.tree.collide_aabox(&everywhere, &mut hits, &(), &world.tracking);
        assert_eq!(hits.hits, [id(1)]);
        let mut hits = AllHitCollisionCollector::<BroadPhaseCastResult, CollisionCollectorTraitsCastRay>::default();
        let ray = RayCast { origin: -Vec3::one() * 5.0, direction: Vec3::one() * 50.0 };
        world.tree.cast_ray(&ray, &mut hits, &(), &world.tracking);
        assert_eq!(hits.hits.iter().map(|hit| hit.body_id).collect::<Vec<_>>(), [id(1)]);
    }
}
