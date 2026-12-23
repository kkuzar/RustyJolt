// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::base::invalid;
use super::compound_shape::*;
use super::compound_shape_visitors::*;
use super::rotated_translated_shape::ROTATION_TOLERANCE;
use crate::sort_reverse_and_store::{count_and_sort_trues, sort_reverse_and_store};
use crate::*;
use rustyjolt_geometry::{AABox, AABox4, OrientedBox, RayInvDirection, aabox4_vs_box, aabox4_vs_oriented_box};
use rustyjolt_math::half_float_conversion::{RoundingMode, from_float, to_float};
use rustyjolt_math::*;
use rustyjolt_stream::{BinaryState, StreamIn, rtti};
use std::array::from_fn;
use std::borrow::Cow;
use std::io::{Result, Write};

/// Creates a shape that consists of other shapes and does not change. The children are in [`CompoundShapeSettings`].
///
/// With one child the result is the child, or a [`RotatedTranslatedShape`] when it has a position or a rotation. As in C++,
/// these do not get the user data of the settings.
#[derive(Clone, Default)]
pub struct StaticCompoundShapeSettings {
    /// The base class of C++.
    pub base: CompoundShapeSettings,
}

rtti!(StaticCompoundShapeSettings, "StaticCompoundShapeSettings": dyn ShapeSettings { ..base });

impl ShapeSettings for StaticCompoundShapeSettings {
    fn create(&self) -> ShapeResult {
        self.base.base.cached(|| self.create_with_tolerance(ROTATION_TOLERANCE))
    }

    fn base(&self) -> &ShapeSettingsBase {
        &self.base.base
    }

    fn base_mut(&mut self) -> &mut ShapeSettingsBase {
        &mut self.base.base
    }
}

impl StaticCompoundShapeSettings {
    /// [`ShapeSettings::create`] for rotations that are not exact, see [`Shape::scale_shape`].
    pub(super) fn create_with_tolerance(&self, tolerance: f32) -> ShapeResult {
        match &self.base.sub_shapes[..] {
            [] => Err(ShapeError("Compound needs a sub shape!".into())),
            [s] if s.position == Vec3::zero() && s.rotation == Quat::identity() => {
                s.shape.get().unwrap_or(Err(ShapeError("Sub shape is null!".into())))
            }
            [s] => {
                let settings = RotatedTranslatedShapeSettings::new(s.position, s.rotation, s.shape.clone());
                RotatedTranslatedShape::with_tolerance(&settings, tolerance).map(Shape::from)
            }
            _ => StaticCompoundShape::with_tolerance(self, tolerance).map(Shape::from),
        }
    }
}

/// When this bit of a child of a node is set, the others are the number of a sub shape, else of a node.
const IS_SUB_SHAPE: u32 = 0x8000_0000;
/// No child.
const INVALID_NODE: u32 = 0x7fff_ffff;

/// The room for nodes that wait in a walk.
const STACK_SIZE: usize = 128;
/// A node leaves 3 others on the stack and needs 4 places.
const MAX_LEVELS: u32 = (STACK_SIZE as u32 - 1) / 3;

/// 4 parts of the tree. C++ stores the bounds as half floats, and so do the saved data. Here they are converted once and not
/// at each visit, because without an instruction for half floats that takes too long.
#[derive(Clone, Copy)]
struct Node {
    bounds: AABox4,
    children: [u32; 4],
}

impl Node {
    /// The half floats are min X of the 4 children, then min Y, min Z, max X, max Y and max Z.
    fn new(bounds: [[HalfFloat; 4]; 6], children: [u32; 4]) -> Self {
        let convert = |i: usize| {
            let [x, y, z, w] = bounds[i].map(u32::from);
            to_float(UVec4::new(x | y << 16, z | w << 16, 0, 0))
        };
        Self { bounds: AABox4 { min: from_fn(convert), max: from_fn(|i| convert(i + 3)) }, children }
    }
}

impl Default for Node {
    fn default() -> Self {
        Self::new([[HALF_FLT_MAX; 4]; 6], [INVALID_NODE; 4])
    }
}

impl BinaryState for Node {
    fn save_binary_state(&self, stream: &mut dyn Write) -> Result<()> {
        // Nothing is rounded here
        let half = |v: f32| from_float(v, RoundingMode::ToNearest);
        for v in self.bounds.min.iter().chain(&self.bounds.max) {
            [v[0], v[1], v[2], v[3]].map(half).save_binary_state(stream)?;
        }
        self.children.save_binary_state(stream)
    }

    fn restore_binary_state(&mut self, stream: &mut StreamIn) -> Result<()> {
        let (mut bounds, mut children) = ([[0; 4]; 6], [0; 4]);
        bounds.restore_binary_state(stream)?;
        children.restore_binary_state(stream)?;
        *self = Self::new(bounds, children);
        Ok(())
    }
}

/// The bounds and the number of a sub shape.
type Item = (AABox, u32);

/// Divides the items into 2 groups that are next to each other. Returns where the second one starts.
fn partition(items: &mut [Item]) -> usize {
    if items.len() <= 4 {
        return items.len() / 2;
    }

    // The bounds of the centers
    let (mut center_min, mut center_max) = (Vec3::replicate(f32::MAX), Vec3::replicate(-f32::MAX));
    for (bounds, _) in items.iter() {
        let center = bounds.get_center();
        center_min = Vec3::min(center_min, center);
        center_max = Vec3::max(center_max, center);
    }
    let dimension = (center_max - center_min).get_highest_component_index();
    let split = 0.5 * (center_min + center_max)[dimension];

    let (mut start, mut end) = (0, items.len());
    while start < end {
        // The first item on the right side of the split plane, and the last one on the left side
        while start < end && items[start].0.get_center()[dimension] < split {
            start += 1;
        }
        while start < end && items[end - 1].0.get_center()[dimension] >= split {
            end -= 1;
        }
        if start < end {
            items.swap(start, end - 1);
            start += 1;
            end -= 1;
        }
    }

    // When all are on one side, take the half
    if start > 0 && start < items.len() { start } else { items.len() / 2 }
}

/// Divides the items into 4 groups. Group i is from the i-th to the next value.
fn partition4(items: &mut [Item]) -> [usize; 5] {
    let split2 = partition(items);
    let split1 = partition(&mut items[..split2]);
    let split3 = split2 + partition(&mut items[split2..]);
    [0, split1, split2, split3, items.len()]
}

/// Adds the node for these items and then those below it. Returns its number and bounds.
fn build_node(nodes: &mut Vec<Node>, items: &mut [Item], level: u32) -> std::result::Result<(u32, AABox), ShapeError> {
    if level > MAX_LEVELS {
        // C++ has no test: a walk writes behind the end of its stack
        return Err(ShapeError(TOO_MANY_BITS.into()));
    }
    let index = nodes.len();
    nodes.push(Node::default());

    let split = partition4(items);
    let (mut half_floats, mut children) = ([[HALF_FLT_MAX; 4]; 6], [INVALID_NODE; 4]);
    let mut node_bounds = AABox::default();
    for i in 0..4 {
        let bounds;
        (children[i], bounds) = match &mut items[split[i]..split[i + 1]] {
            [] => continue,
            [(bounds, sub_shape)] => (*sub_shape | IS_SUB_SHAPE, *bounds),
            items => build_node(nodes, items, level + 1)?,
        };
        for axis in 0..3 {
            half_floats[axis][i] = from_float(bounds.min[axis], RoundingMode::ToNegInf);
            half_floats[axis + 3][i] = from_float(bounds.max[axis], RoundingMode::ToPosInf);
        }
        node_bounds.encapsulate_box(&bounds);
    }
    nodes[index] = Node::new(half_floats, children);
    Ok((index as u32, node_bounds))
}

/// Tests that a walk ends and finds each node and sub shape once. A child comes after its parent, or its level is still 0.
fn is_valid_tree(nodes: &[Node], num_sub_shapes: usize) -> bool {
    let (mut levels, mut found) = (vec![0; nodes.len()], vec![false; num_sub_shapes]);
    if let Some(level) = levels.first_mut() {
        *level = 1;
    }
    for (index, node) in nodes.iter().enumerate() {
        let level = levels[index];
        if level == 0 || level > MAX_LEVELS || node.bounds.min.iter().chain(&node.bounds.max).any(|v| v.is_nan()) {
            return false;
        }
        for child in node.children.into_iter().filter(|&child| child != INVALID_NODE) {
            let is_new = if child & IS_SUB_SHAPE == 0 {
                levels.get_mut(child as usize).is_some_and(|l| std::mem::replace(l, level + 1) == 0)
            } else {
                found.get_mut((child ^ IS_SUB_SHAPE) as usize).is_some_and(|found| !std::mem::replace(found, true))
            };
            if !is_new {
                return false;
            }
        }
    }
    found.into_iter().all(|found| found)
}

/// A shape that consists of other shapes, which do not change. They are in a tree, so that queries are fast.
pub struct StaticCompoundShape {
    base: ShapeBase,
    data: CompoundData,
    nodes: Vec<Node>,
}

impl StaticCompoundShape {
    /// The value before it is restored.
    pub(super) fn empty() -> Self {
        Self { base: ShapeBase::default(), data: CompoundData::empty(), nodes: Vec::new() }
    }

    /// A shape with at least 2 children.
    ///
    /// The errors that C++ does not have: a rotation that is not normalized, numbers that overflow, more than 100 shapes in
    /// shapes or 2^24 shapes in total, and children that are so unequal in distance that the tree gets too many levels.
    pub fn from_settings(settings: &StaticCompoundShapeSettings) -> std::result::Result<Self, ShapeError> {
        Self::with_tolerance(settings, ROTATION_TOLERANCE)
    }

    fn with_tolerance(settings: &StaticCompoundShapeSettings, tolerance: f32) -> std::result::Result<Self, ShapeError> {
        if settings.base.sub_shapes.len() < 2 {
            return Err(ShapeError(
                "Compound needs at least 2 sub shapes, otherwise you should use a RotatedTranslatedShape!".into(),
            ));
        }
        let mut data = CompoundData::from_settings(&settings.base, tolerance)?;
        let bounds = |(s, i): (&SubShape, u32)| {
            let transform = Mat44::rotation_translation(s.get_rotation(), s.get_position_com());
            (s.shape.get_world_space_bounds(transform, Vec3::one()), i)
        };
        let mut items: Vec<Item> = data.sub_shapes.iter().zip(0..).map(bounds).collect();
        for (bounds, _) in &items {
            data.local_bounds.encapsulate_box(bounds);
        }
        data.validate()?;
        let mut nodes = Vec::new();
        build_node(&mut nodes, &mut items, 1)?;
        nodes.shrink_to_fit();
        Ok(Self { base: ShapeBase::new(settings.base.base.user_data), data, nodes })
    }

    pub(super) fn data(&self) -> &CompoundData {
        &self.data
    }

    /// The children.
    pub fn get_sub_shapes(&self) -> &[SubShape] {
        &self.data.sub_shapes
    }

    /// Sets [`SubShape::get_user_data`] of a child. Panics when there is no child with this number.
    pub fn set_compound_user_data(&mut self, index: usize, user_data: u32) {
        self.data.sub_shapes[index].user_data = user_data;
    }

    /// The number of the child on the path `id`, and what remains of the path. `None` when the path is wrong. C++ also has
    /// `IsSubShapeIDValid`.
    pub fn get_sub_shape_index_from_id(&self, id: SubShapeID) -> Option<(usize, SubShapeID)> {
        self.data.get_sub_shape_from_id(id).map(|(_, index, remainder)| (index as usize, remainder))
    }

    /// The path to a child. `parent` is the path to this shape.
    pub fn get_sub_shape_id_from_index(&self, index: usize, parent: SubShapeIDCreator) -> SubShapeIDCreator {
        parent.push_id(index as u32, self.data.get_sub_shape_id_bits())
    }

    /// Finds the children whose bounds overlap a box, which is relative to the center of mass. Returns how many numbers it
    /// wrote to `indices`; it stops when there is no more room.
    pub fn get_intersecting_sub_shapes(&self, bounds: &AABox, indices: &mut [u32]) -> usize {
        self.find_sub_shapes(|b| aabox4_vs_box(bounds, b), indices)
    }

    /// As [`Self::get_intersecting_sub_shapes`], for a box with a rotation.
    pub fn get_intersecting_sub_shapes_oriented(&self, bounds: &OrientedBox, indices: &mut [u32]) -> usize {
        self.find_sub_shapes(|b| aabox4_vs_oriented_box(bounds, b, ORIENTED_BOX_EPSILON), indices)
    }

    fn find_sub_shapes(&self, test: impl Fn(&AABox4) -> UVec4, indices: &mut [u32]) -> usize {
        let mut visitor = GetIntersectingSubShapesVisitor { test, indices, num_results: 0 };
        self.walk_tree(&mut visitor);
        visitor.num_results
    }

    #[inline(always)]
    fn walk_tree(&self, visitor: &mut impl CompoundShapeVisitor) {
        // The first one is the root
        let (mut node_stack, mut distance_stack) = ([0; STACK_SIZE], [0.0; STACK_SIZE]);
        let mut top = 0;
        loop {
            let child = node_stack[top % STACK_SIZE];
            // A very large box finds the places without a child too
            if child != INVALID_NODE {
                if child & IS_SUB_SHAPE == 0 {
                    // All three are always `Some`
                    let (Some(node), Some(nodes), Some(distances)) = (
                        self.nodes.get(child as usize),
                        node_stack[top % STACK_SIZE..].first_chunk_mut(),
                        distance_stack[top % STACK_SIZE..].first_chunk_mut(),
                    ) else {
                        return;
                    };
                    let mut children = UVec4::load_int4(&node.children);
                    top += match visitor.test_bounds(&node.bounds) {
                        BoundsTest::Hits(hits) => count_and_sort_trues(hits, &mut children),
                        BoundsTest::Distances(values, max) => {
                            sort_reverse_and_store(values, max, &mut children, distances)
                        }
                    };
                    *nodes = children.store_int4();
                } else {
                    let index = child ^ IS_SUB_SHAPE;
                    if let Some(sub_shape) = self.data.sub_shapes.get(index as usize) {
                        visitor.visit_shape(sub_shape, index);
                    }
                }
                if visitor.should_abort() {
                    return;
                }
            }
            // The next node that the visitor wants to see
            loop {
                if top == 0 {
                    return;
                }
                top -= 1;
                if visitor.should_visit(distance_stack[top % STACK_SIZE]) {
                    break;
                }
            }
        }
    }

    fn collide_compound_vs_shape(
        shape1: &Shape,
        shape2: &Shape,
        scale1: Vec3,
        scale2: Vec3,
        center_of_mass_transform1: &Mat44,
        center_of_mass_transform2: &Mat44,
        id1: SubShapeIDCreator,
        id2: SubShapeIDCreator,
        settings: &CollideShapeSettings,
        collector: &mut CollideShapeCollector,
        filter: ShapeFilterArg,
    ) {
        let Shape::StaticCompound(compound) = shape1 else { return };
        let collider1 =
            Collider { shape: shape1, scale: scale1, center_of_mass_transform: *center_of_mass_transform1, id: id1 };
        let collider2 =
            Collider { shape: shape2, scale: scale2, center_of_mass_transform: *center_of_mass_transform2, id: id2 };
        compound.walk_tree(&mut CollideShapeVisitor::<true>::new(
            &compound.data,
            collider1,
            collider2,
            settings,
            collector,
            filter,
        ));
    }

    fn collide_shape_vs_compound(
        shape1: &Shape,
        shape2: &Shape,
        scale1: Vec3,
        scale2: Vec3,
        center_of_mass_transform1: &Mat44,
        center_of_mass_transform2: &Mat44,
        id1: SubShapeIDCreator,
        id2: SubShapeIDCreator,
        settings: &CollideShapeSettings,
        collector: &mut CollideShapeCollector,
        filter: ShapeFilterArg,
    ) {
        let Shape::StaticCompound(compound) = shape2 else { return };
        let collider1 =
            Collider { shape: shape1, scale: scale1, center_of_mass_transform: *center_of_mass_transform1, id: id1 };
        let collider2 =
            Collider { shape: shape2, scale: scale2, center_of_mass_transform: *center_of_mass_transform2, id: id2 };
        compound.walk_tree(&mut CollideShapeVisitor::<false>::new(
            &compound.data,
            collider2,
            collider1,
            settings,
            collector,
            filter,
        ));
    }

    fn cast_shape_vs_compound(
        cast: &ShapeCast,
        settings: &ShapeCastSettings,
        shape: &Shape,
        scale: Vec3,
        filter: ShapeFilterArg,
        center_of_mass_transform2: &Mat44,
        id1: SubShapeIDCreator,
        id2: SubShapeIDCreator,
        collector: &mut CastShapeCollector,
    ) {
        let Shape::StaticCompound(compound) = shape else { return };
        compound.walk_tree(&mut CastShapeVisitor::new(
            cast,
            settings,
            &compound.data,
            scale,
            filter,
            center_of_mass_transform2,
            id1,
            id2,
            collector,
        ));
    }

    pub(crate) fn register(dispatch: &mut CollisionDispatch) {
        use EShapeSubType::StaticCompound;
        for s in EShapeSubType::ALL {
            dispatch.register_collide_shape(StaticCompound, s, Self::collide_compound_vs_shape);
            dispatch.register_collide_shape(s, StaticCompound, Self::collide_shape_vs_compound);
            dispatch.register_cast_shape(s, StaticCompound, Self::cast_shape_vs_compound);
        }
    }
}

impl CustomShape for StaticCompoundShape {
    compound_functions!(StaticCompound);

    fn compound_sub_shapes(&self) -> Cow<'_, [SubShape]> {
        Cow::Borrowed(&self.data.sub_shapes)
    }

    fn get_stats(&self) -> Stats {
        let size_bytes = size_of::<Self>() + size_of_val(&self.data.sub_shapes[..]) + size_of_val(&self.nodes[..]);
        Stats { size_bytes, num_triangles: 0 }
    }

    fn cast_ray(&self, ray: &RayCast, id: SubShapeIDCreator, hit: &mut RayCastResult) -> bool {
        let (inv_direction, bits) = (RayInvDirection::new(ray.direction), self.data.get_sub_shape_id_bits());
        let mut visitor = CastRayVisitor { ray, inv_direction, id, bits, hit, is_hit: false };
        self.walk_tree(&mut visitor);
        visitor.is_hit
    }

    fn cast_ray_all(
        &self,
        this: &Shape,
        ray: &RayCast,
        settings: &RayCastSettings,
        id: SubShapeIDCreator,
        collector: &mut CastRayCollector,
        filter: ShapeFilterArg,
    ) {
        if filter.should_collide(this, id.get_id()) {
            let (inv_direction, bits) = (RayInvDirection::new(ray.direction), self.data.get_sub_shape_id_bits());
            self.walk_tree(&mut CastRayAllVisitor { ray, inv_direction, settings, id, bits, collector, filter });
        }
    }

    /// As in C++, the filter gets only the children.
    fn collide_point(
        &self,
        _this: &Shape,
        point: Vec3,
        id: SubShapeIDCreator,
        collector: &mut CollidePointCollector,
        filter: ShapeFilterArg,
    ) {
        let bits = self.data.get_sub_shape_id_bits();
        self.walk_tree(&mut CollidePointVisitor { point, id, bits, collector, filter });
    }

    fn collect_transformed_shapes(
        &self,
        this: &Shape,
        bounds: &AABox,
        position_com: Vec3,
        rotation: Quat,
        scale: Vec3,
        id: SubShapeIDCreator,
        collector: &mut TransformedShapeCollector,
        filter: ShapeFilterArg,
    ) {
        if filter.should_collide(this, id.get_id()) {
            self.walk_tree(&mut CollectTransformedShapesVisitor::new(
                bounds,
                &self.data,
                position_com,
                rotation,
                scale,
                id,
                collector,
                filter,
            ));
        }
    }

    fn save_binary_state(&self, stream: &mut dyn Write) -> Result<()> {
        self.base.save_binary_state(self.get_sub_type(), stream)?;
        self.data.save_binary_state(stream)?;
        self.nodes.save_binary_state(stream)
    }

    fn restore_binary_state(&mut self, stream: &mut StreamIn) -> Result<()> {
        self.base.restore_binary_state(stream)?;
        self.data.restore_binary_state(stream)?;
        // Not so for a mutable compound, whose edits can make bounds that are not finite, as in C++
        self.data.validate().map_err(invalid)?;
        self.nodes.restore_binary_state(stream)?;
        if self.data.sub_shapes.len() < 2 || !is_valid_tree(&self.nodes, self.data.sub_shapes.len()) {
            return Err(invalid("The tree of the compound is damaged"));
        }
        Ok(())
    }

    fn restore_sub_shape_state(&mut self, sub_shapes: &[Option<Shape>]) -> Result<()> {
        self.data.restore_sub_shape_state(sub_shapes)
    }
}
