// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::base::{TOO_DEEP, invalid};
use super::compound_shape::*;
use super::compound_shape_visitors::*;
use super::rotated_translated_shape::ROTATION_TOLERANCE;
use crate::*;
use rustyjolt_core::sync::{AtomicU32, Mutex, Ordering, RwLock};
use rustyjolt_geometry::{AABox, AABox4, OrientedBox, RayInvDirection, aabox4_vs_box, aabox4_vs_oriented_box};
use rustyjolt_math::*;
use rustyjolt_stream::{BinaryState, StreamIn, rtti};
use std::collections::BTreeMap;
use std::io::{Result, Write};
use std::ops::Deref;
use std::sync::{Arc, LazyLock, PoisonError};

/// Creates a shape that consists of other shapes, which can change later. The children are in [`CompoundShapeSettings`].
#[derive(Clone, Default)]
pub struct MutableCompoundShapeSettings {
    /// The base class of C++.
    pub base: CompoundShapeSettings,
}

rtti!(MutableCompoundShapeSettings, "MutableCompoundShapeSettings": dyn ShapeSettings { ..base });

impl ShapeSettings for MutableCompoundShapeSettings {
    fn create(&self) -> ShapeResult {
        self.base.base.cached(|| MutableCompoundShape::from_settings(self).map(Shape::from))
    }

    fn base(&self) -> &ShapeSettingsBase {
        &self.base.base
    }

    fn base_mut(&mut self) -> &mut ShapeSettingsBase {
        &mut self.base.base
    }
}

/// The values that change, which a query takes all at once.
#[derive(Clone)]
pub(super) struct MutableData {
    compound: CompoundData,
    /// The bounds of the children, 4 in each element. A place without a child repeats the one before it.
    bounds: Vec<AABox4>,
}

impl Deref for MutableData {
    type Target = CompoundData;

    fn deref(&self) -> &CompoundData {
        &self.compound
    }
}

impl MutableData {
    /// Calculates the bounds of the blocks with the `number` children from `start` on, then those of the compound.
    fn update(&mut self, start: usize, number: usize) {
        let compound = &mut self.compound;
        let zero = AABox4 { min: [Vec4::zero(); 3], max: [Vec4::zero(); 3] };
        self.bounds.resize(compound.sub_shapes.len().div_ceil(4), zero);
        for block in (start & !3..start + number).step_by(4) {
            let (mut min, mut max) = ([[0.0; 4]; 3], [[0.0; 4]; 3]);
            let mut bounds = AABox::default();
            for column in 0..4 {
                if let Some(s) = compound.sub_shapes.get(block + column) {
                    let transform = Mat44::rotation_translation(s.get_rotation(), s.get_position_com());
                    bounds = s.shape.get_world_space_bounds(transform, Vec3::one());
                }
                for axis in 0..3 {
                    (min[axis][column], max[axis][column]) = (bounds.min[axis], bounds.max[axis]);
                }
            }
            let load = |v: [f32; 4]| Vec4::new(v[0], v[1], v[2], v[3]);
            self.bounds[block / 4] = AABox4 { min: min.map(load), max: max.map(load) };
        }

        compound.local_bounds = AABox::new(Vec3::zero(), Vec3::zero());
        if let Some((first, rest)) = self.bounds.split_first() {
            let (mut min, mut max) = (first.min, first.max);
            for block in rest {
                for axis in 0..3 {
                    min[axis] = lanes::min(min[axis], block.min[axis]);
                    max[axis] = lanes::max(max[axis], block.max[axis]);
                }
            }
            let [x, y, z] = min.map(Vec4::reduce_min);
            compound.local_bounds.min = Vec3::new(x, y, z);
            let [x, y, z] = max.map(Vec4::reduce_max);
            compound.local_bounds.max = Vec3::new(x, y, z);
        }

        let radii = compound.sub_shapes.iter().map(|s| s.shape.get_inner_radius());
        compound.inner_radius = radii.fold(f32::MAX, std_min);
    }
}

/// Only one edit that adds a shape at a time, in all mutable compounds, so that two threads cannot make a cycle together.
fn lock_shape_edits() -> impl Drop {
    static SHAPE_EDITS: LazyLock<Mutex<()>> = LazyLock::new(Mutex::default);
    SHAPE_EDITS.lock().unwrap_or_else(PoisonError::into_inner)
}

fn no_sub_shape() -> ShapeError {
    ShapeError("No sub shape with this index".into())
}

/// A shape that consists of other shapes, which can be added, removed and changed. It is faster to change and slower to
/// query than [`StaticCompoundShape`].
///
/// The children are around the center of mass, which only [`Self::adjust_center_of_mass`] updates.
///
/// Other threads can query and save while one edits: each function sees the shape before or after an edit. So 2 functions
/// can see 2 states, and a [`SubShapeID`] from before an edit can name another child or none. A save takes each mutable
/// compound at one moment, but not all at the same one: do not move shapes between compounds during a save.
///
/// Edit between the steps of a simulation, not during one. A debug build panics when a step uses a body whose shape
/// changed without a notification, when a query gets the [`SubShapeID`] of a child that is gone, and when a path needs more
/// than 32 bits. A path can get that long when a child is edited after it was added.
///
/// A shape knows how many shapes it has had above it, so that there are never more than 100 shapes in shapes. A removal
/// does not lower that number. As in C++, the time of queries doubles for each level when a compound has a child twice.
///
/// After an edit call [`BodyInterface::notify_shape_changed`] for the bodies with this shape. A compound that contains this
/// one does not see the edit: its bounds and the bits of its [`SubShapeID`]s stay as they were, as in C++.
pub struct MutableCompoundShape {
    base: ShapeBase,
    data: RwLock<Arc<MutableData>>,
    /// The greatest number of shapes above this one, when it was added to mutable compounds.
    above: AtomicU32,
}

impl MutableCompoundShape {
    fn new(user_data: u64, data: MutableData) -> Self {
        Self { base: ShapeBase::new(user_data), data: RwLock::new(Arc::new(data)), above: AtomicU32::new(0) }
    }

    /// The value before it is restored.
    pub(super) fn empty() -> Self {
        Self::new(0, MutableData { compound: CompoundData::empty(), bounds: Vec::new() })
    }

    /// A shape with any number of children, also none.
    ///
    /// The errors that C++ does not have: a rotation that is not normalized, numbers that overflow, more than 100 shapes in
    /// shapes or 2^24 shapes in total.
    pub fn from_settings(settings: &MutableCompoundShapeSettings) -> std::result::Result<Self, ShapeError> {
        let mut data = MutableData {
            compound: CompoundData::from_settings(&settings.base, ROTATION_TOLERANCE)?,
            bounds: Vec::new(),
        };
        data.update(0, data.sub_shapes.len());
        data.validate()?;
        let children: Vec<_> = data.sub_shapes.iter().map(|s| s.get_shape().clone()).collect();
        let shape = Self::new(settings.base.base.user_data, data);
        let _edit = lock_shape_edits();
        shape.adopt(&children)?;
        Ok(shape)
    }

    /// The present values. No lock is held after this, so callbacks can edit the shape.
    pub(super) fn data(&self) -> Arc<MutableData> {
        self.data.read().unwrap_or_else(PoisonError::into_inner).clone()
    }

    /// Gives the values to `change`, which must test all of its input before it changes something. Queries wait until it
    /// returns, and those that started before keep the old values.
    fn edit<T>(&self, change: impl FnOnce(&mut MutableData) -> T) -> T {
        change(Arc::make_mut(&mut self.data.write().unwrap_or_else(PoisonError::into_inner)))
    }

    /// Tests that the shapes can be children: a shape in itself would recurse without end, and too many shapes in shapes
    /// overflow the stack. C++ has no tests. Then tells each mutable compound in them how many shapes are above it. The
    /// caller holds [`lock_shape_edits`].
    fn adopt(&self, children: &[Shape]) -> std::result::Result<(), ShapeError> {
        let above = self.above.load(Ordering::Relaxed) + 1;
        let mut todo: Vec<_> = children.iter().map(|shape| (shape.clone(), above)).collect();
        // Each shape with the greatest number above it
        let mut found = BTreeMap::new();
        while let Some((shape, above)) = todo.pop() {
            if shape.as_mutable_compound().is_some_and(|compound| std::ptr::eq(&**compound, self)) {
                return Err(ShapeError("A compound cannot contain itself".into()));
            }
            if above >= StreamIn::MAX_DEPTH {
                return Err(ShapeError(TOO_DEEP.into()));
            }
            if found.get(&shape.as_ptr()).is_none_or(|&(old, _)| old < above) {
                todo.extend(shape.save_sub_shape_state().into_iter().flatten().map(|child| (child, above + 1)));
                found.insert(shape.as_ptr(), (above, shape));
            }
        }
        for (above, shape) in found.into_values() {
            if let Some(compound) = shape.as_mutable_compound() {
                compound.above.store(above.max(compound.above.load(Ordering::Relaxed)), Ordering::Relaxed);
            }
        }
        Ok(())
    }

    /// A shape with the same values that can change on its own. The children are not copied. C++ calls it `Clone`.
    pub fn clone_shape(&self) -> Self {
        // The first edit of one of them makes a copy
        let base = ShapeBase::new(self.base.get_user_data());
        Self { base, data: RwLock::new(self.data()), above: AtomicU32::new(0) }
    }

    /// A copy of the list of the children.
    pub fn get_sub_shapes(&self) -> Vec<SubShape> {
        self.data().sub_shapes.clone()
    }

    /// A copy of one child.
    pub fn get_sub_shape(&self, index: usize) -> Option<SubShape> {
        self.data().sub_shapes.get(index).cloned()
    }

    /// Adds a child before the child `index`, or at the end when there is none. Returns its index.
    pub fn add_shape(
        &self,
        position: Vec3,
        rotation: Quat,
        shape: Shape,
        user_data: u32,
        index: usize,
    ) -> std::result::Result<usize, ShapeError> {
        let _edit = lock_shape_edits();
        self.adopt(std::slice::from_ref(&shape))?;
        self.edit(|data| {
            let index = index.min(data.sub_shapes.len());
            let sub_shape =
                SubShape::new(shape, position, rotation, user_data, data.center_of_mass, ROTATION_TOLERANCE)?;
            data.compound.sub_shapes.insert(index, sub_shape);
            if let Err(error) = data.compound.update_totals() {
                data.compound.sub_shapes.remove(index);
                return Err(error);
            }
            data.update(index, data.sub_shapes.len() - index);
            Ok(index)
        })
    }

    /// Removes a child. Those after it move up.
    pub fn remove_shape(&self, index: usize) -> std::result::Result<(), ShapeError> {
        self.edit(|data| {
            if index >= data.sub_shapes.len() {
                return Err(no_sub_shape());
            }
            data.compound.sub_shapes.remove(index);
            data.compound.sum_totals();
            data.update(index, data.sub_shapes.len() - index);
            Ok(())
        })
    }

    /// Moves a child, and replaces its shape when there is one.
    pub fn modify_shape(
        &self,
        index: usize,
        position: Vec3,
        rotation: Quat,
        shape: Option<Shape>,
    ) -> std::result::Result<(), ShapeError> {
        self.modify_shapes(index, &[(position, rotation)], shape.as_ref().map(std::slice::from_ref))
    }

    /// Moves the children from `start` on, and replaces their shapes when there are any. This is faster than one call for
    /// each child. C++ takes arrays with strides.
    pub fn modify_shapes(
        &self,
        start: usize,
        transforms: &[(Vec3, Quat)],
        shapes: Option<&[Shape]>,
    ) -> std::result::Result<(), ShapeError> {
        let _edit = match shapes {
            Some(shapes) => {
                if shapes.len() != transforms.len() {
                    return Err(ShapeError("Wrong number of shapes".into()));
                }
                let lock = lock_shape_edits();
                self.adopt(shapes)?;
                Some(lock)
            }
            None => None,
        };
        self.edit(|data| {
            let end = start.checked_add(transforms.len()).filter(|&end| end <= data.sub_shapes.len());
            let end = end.ok_or_else(no_sub_shape)?;
            for &(position, rotation) in transforms {
                SubShape::check_transform(position, rotation, data.center_of_mass, ROTATION_TOLERANCE)?;
            }
            if let Some(shapes) = shapes {
                let old = data.sub_shapes[start..end].to_vec();
                for (sub_shape, shape) in data.compound.sub_shapes[start..end].iter_mut().zip(shapes) {
                    sub_shape.shape = shape.clone();
                }
                if let Err(error) = data.compound.update_totals() {
                    data.compound.sub_shapes[start..end].clone_from_slice(&old);
                    return Err(error);
                }
            }
            let center_of_mass = data.center_of_mass;
            for (sub_shape, &(position, rotation)) in data.compound.sub_shapes[start..end].iter_mut().zip(transforms) {
                sub_shape.set_transform(position, rotation, center_of_mass);
            }
            data.update(start, transforms.len());
            Ok(())
        })
    }

    /// Makes the center of mass that of the children and moves them around it, which a dynamic body needs after large
    /// edits. Then call [`BodyInterface::notify_shape_changed`] with the old center of mass.
    pub fn adjust_center_of_mass(&self) -> std::result::Result<(), ShapeError> {
        self.edit(|data| {
            let (mut mass, mut center_of_mass) = (0.0, Vec3::zero());
            for s in &data.sub_shapes {
                let child = s.shape.get_mass_properties();
                mass += child.mass;
                center_of_mass += s.get_position_com() * child.mass;
            }
            if mass > 0.0 {
                center_of_mass /= mass;
            }
            for s in &data.sub_shapes {
                SubShape::check_transform(s.get_position_com(), Quat::identity(), center_of_mass, ROTATION_TOLERANCE)?;
            }

            let compound = &mut data.compound;
            for s in &mut compound.sub_shapes {
                s.set_position_com(s.get_position_com() - center_of_mass);
            }
            let shift = [center_of_mass.get_x(), center_of_mass.get_y(), center_of_mass.get_z()].map(Vec4::replicate);
            for block in &mut data.bounds {
                for axis in 0..3 {
                    block.min[axis] -= shift[axis];
                    block.max[axis] -= shift[axis];
                }
            }
            compound.local_bounds.translate(-center_of_mass);
            compound.center_of_mass += center_of_mass;
            Ok(())
        })
    }

    /// Sets [`SubShape::get_user_data`] of a child.
    pub fn set_compound_user_data(&self, index: usize, user_data: u32) -> std::result::Result<(), ShapeError> {
        self.edit(|data| {
            data.compound.sub_shapes.get_mut(index).ok_or_else(no_sub_shape)?.user_data = user_data;
            Ok(())
        })
    }

    /// The number of the child on the path `id`, and what remains of the path. `None` when the path is wrong. C++ also has
    /// `IsSubShapeIDValid`.
    pub fn get_sub_shape_index_from_id(&self, id: SubShapeID) -> Option<(usize, SubShapeID)> {
        self.data().get_sub_shape_from_id(id).map(|(_, index, remainder)| (index as usize, remainder))
    }

    /// The path to a child. `parent` is the path to this shape.
    pub fn get_sub_shape_id_from_index(&self, index: usize, parent: SubShapeIDCreator) -> SubShapeIDCreator {
        parent.push_id(index as u32, self.data().get_sub_shape_id_bits())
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
        walk(&self.data(), &mut visitor);
        visitor.num_results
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
        let Shape::MutableCompound(compound) = shape1 else { return };
        let data = compound.data();
        let collider1 =
            Collider { shape: shape1, scale: scale1, center_of_mass_transform: *center_of_mass_transform1, id: id1 };
        let collider2 =
            Collider { shape: shape2, scale: scale2, center_of_mass_transform: *center_of_mass_transform2, id: id2 };
        let visitor = CollideShapeVisitor::<true>::new(&data, collider1, collider2, settings, collector, filter);
        walk(&data, &mut { visitor });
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
        let Shape::MutableCompound(compound) = shape2 else { return };
        let data = compound.data();
        let collider1 =
            Collider { shape: shape1, scale: scale1, center_of_mass_transform: *center_of_mass_transform1, id: id1 };
        let collider2 =
            Collider { shape: shape2, scale: scale2, center_of_mass_transform: *center_of_mass_transform2, id: id2 };
        let visitor = CollideShapeVisitor::<false>::new(&data, collider2, collider1, settings, collector, filter);
        walk(&data, &mut { visitor });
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
        let Shape::MutableCompound(compound) = shape else { return };
        let data = compound.data();
        let visitor =
            CastShapeVisitor::new(cast, settings, &data, scale, filter, center_of_mass_transform2, id1, id2, collector);
        walk(&data, &mut { visitor });
    }

    pub(crate) fn register(dispatch: &mut CollisionDispatch) {
        use EShapeSubType::MutableCompound;
        for s in EShapeSubType::ALL {
            dispatch.register_collide_shape(MutableCompound, s, Self::collide_compound_vs_shape);
            dispatch.register_collide_shape(s, MutableCompound, Self::collide_shape_vs_compound);
            dispatch.register_cast_shape(s, MutableCompound, Self::cast_shape_vs_compound);
        }
    }
}

/// Visits the children whose bounds pass. As in C++, a visitor that wants to stop only leaves the block of 4 children.
#[inline(always)]
fn walk(data: &MutableData, visitor: &mut impl CompoundShapeVisitor) {
    for (block, (children, bounds)) in data.sub_shapes.chunks(4).zip(&data.bounds).enumerate() {
        let result = visitor.test_bounds(bounds);
        // Most blocks have nothing to visit
        let hits = match result {
            BoundsTest::Hits(hits) => hits,
            BoundsTest::Distances(distances, max) => lanes::greater(Vec4::replicate(max), distances),
        };
        if lanes::get_trues(hits) == 0 {
            continue;
        }
        for (column, sub_shape) in children.iter().enumerate() {
            // A distance is tested again, because there can be a closer hit now
            let visit = match result {
                BoundsTest::Hits(hits) => hits[column] != 0,
                BoundsTest::Distances(distances, _) => visitor.should_visit(distances[column]),
            };
            if visit {
                visitor.visit_shape(sub_shape, (4 * block + column) as u32);
                if visitor.should_abort() {
                    break;
                }
            }
        }
    }
}

impl CustomShape for MutableCompoundShape {
    compound_functions!(MutableCompound);

    fn get_stats(&self) -> Stats {
        let data = self.data();
        let size_bytes = size_of::<Self>() + size_of_val(&data.sub_shapes[..]) + size_of_val(&data.bounds[..]);
        Stats { size_bytes, num_triangles: 0 }
    }

    fn cast_ray(&self, ray: &RayCast, id: SubShapeIDCreator, hit: &mut RayCastResult) -> bool {
        let data = self.data();
        let (inv_direction, bits) = (RayInvDirection::new(ray.direction), data.get_sub_shape_id_bits());
        let mut visitor = CastRayVisitor { ray, inv_direction, id, bits, hit, is_hit: false };
        walk(&data, &mut visitor);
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
            let data = self.data();
            let (inv_direction, bits) = (RayInvDirection::new(ray.direction), data.get_sub_shape_id_bits());
            walk(&data, &mut CastRayAllVisitor { ray, inv_direction, settings, id, bits, collector, filter });
        }
    }

    fn collide_point(
        &self,
        this: &Shape,
        point: Vec3,
        id: SubShapeIDCreator,
        collector: &mut CollidePointCollector,
        filter: ShapeFilterArg,
    ) {
        if filter.should_collide(this, id.get_id()) {
            let data = self.data();
            let bits = data.get_sub_shape_id_bits();
            walk(&data, &mut CollidePointVisitor { point, id, bits, collector, filter });
        }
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
            let data = self.data();
            let visitor = CollectTransformedShapesVisitor::new(
                bounds,
                &data,
                position_com,
                rotation,
                scale,
                id,
                collector,
                filter,
            );
            walk(&data, &mut { visitor });
        }
    }

    fn save_binary_state(&self, stream: &mut dyn Write) -> Result<()> {
        let data = self.data();
        self.base.save_binary_state(self.get_sub_type(), stream)?;
        data.save_binary_state(stream)?;
        for block in &data.bounds {
            block.min.save_binary_state(stream)?;
            block.max.save_binary_state(stream)?;
        }
        Ok(())
    }

    fn restore_binary_state(&mut self, stream: &mut StreamIn) -> Result<()> {
        self.base.restore_binary_state(stream)?;
        let data = Arc::make_mut(self.data.get_mut().unwrap_or_else(PoisonError::into_inner));
        data.compound.restore_binary_state(stream)?;
        // The blocks grow with what was read
        for _ in 0..data.compound.sub_shapes.len().div_ceil(4) {
            let mut block = AABox4 { min: [Vec4::zero(); 3], max: [Vec4::zero(); 3] };
            block.min.restore_binary_state(stream)?;
            block.max.restore_binary_state(stream)?;
            data.bounds.push(block);
        }
        Ok(())
    }

    fn restore_sub_shape_state(&mut self, sub_shapes: &[Option<Shape>]) -> Result<()> {
        let data = self.data.get_mut().unwrap_or_else(PoisonError::into_inner);
        Arc::make_mut(data).compound.restore_sub_shape_state(sub_shapes)?;
        let _edit = lock_shape_edits();
        let children: Vec<_> = sub_shapes.iter().flatten().cloned().collect();
        self.adopt(&children).map_err(invalid)
    }
}
