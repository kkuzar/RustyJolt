// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::base::{TOO_DEEP, invalid};
use super::decorated_shape::is_finite;
use crate::shape::scale_helpers::*;
use crate::*;
use rustyjolt_geometry::{AABox, Plane};
use rustyjolt_math::*;
use rustyjolt_stream::{BinaryState, StreamIn, rtti};
use std::io::{Result, Write};

/// A child in the settings of a compound shape.
#[derive(Clone)]
pub struct SubShapeSettings {
    /// The shape.
    /// C++: `SubShapeSettings::mShapePtr`.
    pub shape: ShapeSource,
    /// The position.
    pub position: Vec3,
    /// The rotation.
    pub rotation: Quat,
    /// For the application. Not the same as [`ShapeSettingsBase::user_data`].
    pub user_data: u32,
}

rtti!(SubShapeSettings, "CompoundShapeSettings::SubShapeSettings" {
    "mShape": shape.settings, "mPosition": position, "mRotation": rotation, "mUserData": user_data
});

impl Default for SubShapeSettings {
    fn default() -> Self {
        Self { shape: ShapeSource::default(), position: Vec3::zero(), rotation: Quat::identity(), user_data: 0 }
    }
}

/// The values that all settings of compound shapes have.
#[derive(Clone, Default)]
pub struct CompoundShapeSettings {
    /// The base class of C++.
    pub base: ShapeSettingsBase,
    /// The children.
    pub sub_shapes: Vec<SubShapeSettings>,
}

rtti!(CompoundShapeSettings, "CompoundShapeSettings" { ..base, "mSubShapes": sub_shapes });

impl CompoundShapeSettings {
    /// Adds a child. The user data is 0 by default in C++.
    pub fn add_shape(&mut self, position: Vec3, rotation: Quat, shape: impl Into<ShapeSource>, user_data: u32) {
        self.sub_shapes.push(SubShapeSettings { shape: shape.into(), position, rotation, user_data });
    }
}

/// A child of a compound shape.
#[derive(Clone)]
pub struct SubShape {
    pub(super) shape: Shape,
    position_com: Float3,
    /// See [`Quat::load_float3`].
    rotation: Float3,
    pub(super) user_data: u32,
    is_rotation_identity: bool,
}

impl SubShape {
    fn from_settings(settings: &SubShapeSettings, tolerance: f32) -> std::result::Result<Self, ShapeError> {
        let shape = settings.shape.get().ok_or(ShapeError("Sub shape is null!".into()))??;
        // The center of mass is not known yet
        Self::new(shape, settings.position, settings.rotation, settings.user_data, Vec3::zero(), tolerance)
    }

    /// A child at this place, see [`Self::check_transform`].
    pub(super) fn new(
        shape: Shape,
        position: Vec3,
        rotation: Quat,
        user_data: u32,
        center_of_mass: Vec3,
        tolerance: f32,
    ) -> std::result::Result<Self, ShapeError> {
        let (position_com, is_rotation_identity) = (Float3::default(), true);
        let mut sub_shape = Self { shape, position_com, rotation: Float3::default(), user_data, is_rotation_identity };
        Self::check_transform(position, rotation, center_of_mass, tolerance)?;
        sub_shape.set_transform(position, rotation, center_of_mass);
        Ok(sub_shape)
    }

    /// C++ only asserts that the rotation is normalized. The position is relative to `center_of_mass`.
    pub(super) fn check_transform(
        position: Vec3,
        rotation: Quat,
        center_of_mass: Vec3,
        tolerance: f32,
    ) -> std::result::Result<(), ShapeError> {
        if !rotation.is_normalized(tolerance) {
            return Err(ShapeError("Rotation needs to be normalized!".into()));
        }
        // The square of a position, because the inertia needs it
        let valid = (position - center_of_mass).length_sq().is_finite();
        if valid { Ok(()) } else { Err(ShapeError(NOT_FINITE.into())) }
    }

    /// Moves the child. `center_of_mass` is that of the compound.
    pub(super) fn set_transform(&mut self, position: Vec3, rotation: Quat, center_of_mass: Vec3) {
        self.position_com = (position - center_of_mass + rotation * self.shape.get_center_of_mass()).store_float3();
        self.is_rotation_identity =
            rotation.is_close(Quat::identity(), 1.0e-12) || rotation.is_close(-Quat::identity(), 1.0e-12);
        self.rotation = if self.is_rotation_identity { Float3::default() } else { rotation.store_float3() };
    }

    /// The shape.
    pub fn get_shape(&self) -> &Shape {
        &self.shape
    }

    /// See [`SubShapeSettings::user_data`].
    /// C++: `CompoundShape::GetCompoundUserData`.
    pub fn get_user_data(&self) -> u32 {
        self.user_data
    }

    /// The position of its center of mass, relative to that of the compound.
    #[inline(always)]
    pub fn get_position_com(&self) -> Vec3 {
        self.position_com.into()
    }

    #[inline(always)]
    pub(super) fn set_position_com(&mut self, position_com: Vec3) {
        self.position_com = position_com.store_float3();
    }

    /// The rotation.
    #[inline(always)]
    pub fn get_rotation(&self) -> Quat {
        if self.is_rotation_identity { Quat::identity() } else { Quat::load_float3(self.rotation) }
    }

    /// The transform for a scale of the compound. The child also gets the scale [`Self::transform_scale`].
    #[inline(always)]
    pub fn get_local_transform_no_scale(&self, scale: Vec3) -> Mat44 {
        debug_assert!(self.is_valid_scale(scale));
        Mat44::rotation_translation(self.get_rotation(), scale * self.get_position_com())
    }

    /// Tests if the rotation allows this scale of the compound. It does not test the child.
    #[inline]
    pub fn is_valid_scale(&self, scale: Vec3) -> bool {
        self.is_rotation_identity || is_uniform_scale(scale) || can_scale_be_rotated(self.get_rotation(), scale)
    }

    /// Brings a scale of the compound to the space of the child.
    #[inline]
    pub fn transform_scale(&self, scale: Vec3) -> Vec3 {
        if self.is_rotation_identity || is_uniform_scale(scale) {
            scale
        } else {
            rotate_scale(self.get_rotation(), scale)
        }
    }
}

/// What a compound shape stores about all children together, because children can be shared: without it the time doubles
/// for each level.
#[derive(Clone, Copy)]
struct Totals {
    depth: u32,
    sub_shape_id_bits: u32,
    /// The number of ways to a shape without children.
    num_leaves: u64,
}

impl Totals {
    /// More are an error, because most functions visit each one. With shared children a small file can have 2^32.
    const MAX_LEAVES: u64 = 1 << 24;

    fn new<'a>(sub_shapes: impl ExactSizeIterator<Item = &'a Shape>) -> std::result::Result<Self, ShapeError> {
        let totals = Self::sum(sub_shapes);
        if totals.depth > StreamIn::MAX_DEPTH || totals.num_leaves > Self::MAX_LEAVES {
            return Err(ShapeError(TOO_DEEP.into()));
        }
        if totals.sub_shape_id_bits > SubShapeID::MAX_BITS {
            return Err(ShapeError(TOO_MANY_BITS.into()));
        }
        Ok(totals)
    }

    /// [`Self::new`] without the limits.
    fn sum<'a>(sub_shapes: impl ExactSizeIterator<Item = &'a Shape>) -> Self {
        fn count(shape: &Shape) -> u64 {
            match shape {
                Shape::StaticCompound(shape) => shape.data().totals.num_leaves,
                // Empty ones count too, else shared ones have no limit
                Shape::MutableCompound(shape) => shape.data().totals.num_leaves.max(1),
                Shape::Custom(_) => 1,
                _ => shape.save_sub_shape_state().iter().flatten().map(count).sum::<u64>().max(1),
            }
        }

        let own_bits = get_sub_shape_id_bits(sub_shapes.len());
        let mut totals = Self { depth: 1, sub_shape_id_bits: own_bits, num_leaves: 0 };
        for shape in sub_shapes {
            // Most children: no more calls
            if shape.get_type() == EShapeType::Convex {
                (totals.depth, totals.num_leaves) = (totals.depth.max(2), totals.num_leaves + 1);
                continue;
            }
            totals.depth = totals.depth.max(shape.get_depth() + 1);
            totals.sub_shape_id_bits = totals.sub_shape_id_bits.max(own_bits + shape.get_sub_shape_id_bits_recursive());
            totals.num_leaves += count(shape);
        }
        totals
    }
}

pub(super) const TOO_MANY_BITS: &str =
    "Compound hierarchy is too deep and exceeds the amount of available sub shape ID bits";

/// The bits for a number from 0 to `num_sub_shapes - 1`. No child takes 32 bits.
fn get_sub_shape_id_bits(num_sub_shapes: usize) -> u32 {
    u32::BITS - (num_sub_shapes as u32).wrapping_sub(1).leading_zeros()
}

/// The values and functions that all compound shapes have. C++ calls it `CompoundShape`.
#[derive(Clone)]
pub(super) struct CompoundData {
    pub(super) center_of_mass: Vec3,
    pub(super) local_bounds: AABox,
    /// The smallest one of the children.
    pub(super) inner_radius: f32,
    pub(super) sub_shapes: Vec<SubShape>,
    totals: Totals,
}

impl CompoundData {
    /// The value before it is restored.
    pub(super) fn empty() -> Self {
        Self {
            center_of_mass: Vec3::zero(),
            local_bounds: AABox::new(Vec3::zero(), Vec3::zero()),
            inner_radius: f32::MAX,
            sub_shapes: Vec::new(),
            totals: Totals { depth: 1, sub_shape_id_bits: get_sub_shape_id_bits(0), num_leaves: 0 },
        }
    }

    /// The children, moved so that the center of mass is the origin. The bounds are still those of [`Self::empty`].
    /// `tolerance` is that of the rotations.
    pub(super) fn from_settings(
        settings: &CompoundShapeSettings,
        tolerance: f32,
    ) -> std::result::Result<Self, ShapeError> {
        let sub_shapes = settings.sub_shapes.iter().map(|s| SubShape::from_settings(s, tolerance));
        let sub_shapes: Vec<_> = sub_shapes.collect::<std::result::Result<_, _>>()?;
        let mut data = Self { totals: Totals::new(sub_shapes.iter().map(|s| &s.shape))?, sub_shapes, ..Self::empty() };

        let mut mass = 0.0;
        for sub_shape in &data.sub_shapes {
            let child = sub_shape.shape.get_mass_properties();
            mass += child.mass;
            data.center_of_mass += sub_shape.get_position_com() * child.mass;
            data.inner_radius = std_min(data.inner_radius, sub_shape.shape.get_inner_radius());
        }
        if mass > 0.0 {
            data.center_of_mass /= mass;
        }
        for sub_shape in &mut data.sub_shapes {
            sub_shape.position_com = (sub_shape.get_position_com() - data.center_of_mass).store_float3();
        }
        if !f32::is_finite(mass) {
            return Err(ShapeError(NOT_FINITE.into())); // C++ would move the center of mass to 0
        }
        data.validate()?;
        Ok(data)
    }

    /// Tests that all numbers are finite. C++ has no test.
    pub(super) fn validate(&self) -> std::result::Result<(), ShapeError> {
        // The square of a position, because the inertia needs it
        let valid = is_finite(self.center_of_mass)
            && is_finite(self.local_bounds.get_size())
            && self.local_bounds.is_valid()
            && self.inner_radius.is_finite()
            && self.sub_shapes.iter().all(|s| s.get_position_com().length_sq().is_finite());
        if valid { Ok(()) } else { Err(ShapeError(NOT_FINITE.into())) }
    }

    /// [`Self::update_totals`] without the limits, for a removal, which C++ cannot refuse.
    pub(super) fn sum_totals(&mut self) {
        self.totals = Totals::sum(self.sub_shapes.iter().map(|s| &s.shape));
    }

    /// Calculates the [`Totals`] again, after the children changed. After an error they are the old ones.
    pub(super) fn update_totals(&mut self) -> std::result::Result<(), ShapeError> {
        self.totals = Totals::new(self.sub_shapes.iter().map(|s| &s.shape))?;
        Ok(())
    }

    pub(super) fn get_sub_shape_id_bits(&self) -> u32 {
        get_sub_shape_id_bits(self.sub_shapes.len())
    }

    /// The child on the path `id`, its number and what remains of the path. `None` when the path is wrong.
    pub(super) fn get_sub_shape_from_id(&self, id: SubShapeID) -> Option<(&SubShape, u32, SubShapeID)> {
        let (index, remainder) = id.pop_id(self.get_sub_shape_id_bits());
        Some((self.sub_shapes.get(index as usize)?, index, remainder))
    }

    pub(super) fn get_depth(&self) -> u32 {
        self.totals.depth
    }

    pub(super) fn get_sub_shape_id_bits_recursive(&self) -> u32 {
        self.totals.sub_shape_id_bits
    }

    pub(super) fn must_be_static(&self) -> bool {
        self.sub_shapes.iter().any(|s| s.shape.must_be_static())
    }

    pub(super) fn get_volume(&self) -> f32 {
        self.sub_shapes.iter().fold(0.0, |volume, s| volume + s.shape.get_volume())
    }

    pub(super) fn get_mass_properties(&self) -> MassProperties {
        let mut p = MassProperties { mass: 0.0, inertia: Mat44::zero() };
        for sub_shape in &self.sub_shapes {
            let mut child = sub_shape.shape.get_mass_properties();
            // An overflow stays infinite: the product of matrices asserts against it
            if (0..3).all(|c| is_finite(child.inertia.get_column3(c))) {
                child.rotate(Mat44::rotation(sub_shape.get_rotation()));
            }
            child.translate(sub_shape.get_position_com());
            p.mass += child.mass;
            p.inertia += child.inertia;
        }
        // The sum changed the bottom right element
        p.inertia.set_column4(3, Vec4::new(0.0, 0.0, 0.0, 1.0));
        p
    }

    pub(super) fn get_world_space_bounds(&self, center_of_mass_transform: Mat44, scale: Vec3) -> AABox {
        if self.sub_shapes.is_empty() {
            // Only a mutable compound can be empty. An invalid box would overflow in the broad phase.
            let position = center_of_mass_transform.get_translation();
            AABox::new(position, position)
        } else if self.sub_shapes.len() <= 10 {
            let mut bounds = AABox::default();
            for s in &self.sub_shapes {
                let transform = center_of_mass_transform * s.get_local_transform_no_scale(scale);
                bounds.encapsulate_box(&s.shape.get_world_space_bounds(transform, s.transform_scale(scale)));
            }
            bounds
        } else {
            // A little larger, but faster
            self.local_bounds.scaled(scale).transformed(center_of_mass_transform)
        }
    }

    pub(super) fn get_leaf_shape(&self, id: SubShapeID) -> Option<(Shape, SubShapeID)> {
        let (sub_shape, _, remainder) = self.get_sub_shape_from_id(id)?;
        sub_shape.shape.get_leaf_shape(remainder)
    }

    pub(super) fn get_material(&self, id: SubShapeID) -> PhysicsMaterialRef {
        self.get_sub_shape_from_id(id).map_or_else(
            || default_physics_material().clone(),
            |(sub_shape, _, remainder)| sub_shape.shape.get_material(remainder),
        )
    }

    pub(super) fn get_surface_normal(&self, id: SubShapeID, local_surface_position: Vec3) -> Vec3 {
        let Some((sub_shape, _, remainder)) = self.get_sub_shape_from_id(id) else { return Vec3::zero() };
        let transform = Mat44::inverse_rotation_translation(sub_shape.get_rotation(), sub_shape.get_position_com());
        let normal = sub_shape.shape.get_surface_normal(remainder, transform * local_surface_position);
        transform.multiply_3x3_transposed(normal)
    }

    pub(super) fn get_supporting_face(
        &self,
        id: SubShapeID,
        direction: Vec3,
        scale: Vec3,
        center_of_mass_transform: Mat44,
        vertices: &mut Face,
    ) {
        let Some((sub_shape, _, remainder)) = self.get_sub_shape_from_id(id) else { return };
        let transform = sub_shape.get_local_transform_no_scale(scale);
        let direction = transform.multiply_3x3_transposed(direction);
        let scale = sub_shape.transform_scale(scale);
        let transform = center_of_mass_transform * transform;
        sub_shape.shape.get_supporting_face(remainder, direction, scale, transform, vertices);
    }

    pub(super) fn get_sub_shape_user_data(&self, id: SubShapeID) -> u64 {
        let sub_shape = self.get_sub_shape_from_id(id);
        sub_shape.map_or(0, |(sub_shape, _, remainder)| sub_shape.shape.get_sub_shape_user_data(remainder))
    }

    /// Without a shape when the path is wrong.
    pub(super) fn get_sub_shape_transformed_shape(
        &self,
        id: SubShapeID,
        position_com: Vec3,
        rotation: Quat,
        scale: Vec3,
    ) -> (TransformedShape, SubShapeID) {
        let Some((sub_shape, _, remainder)) = self.get_sub_shape_from_id(id) else { return Default::default() };
        let position = position_com + rotation * (scale * sub_shape.get_position_com());
        let rotation = rotation * sub_shape.get_rotation();
        (sub_shape.shape.transformed(position, rotation, sub_shape.transform_scale(scale)), remainder)
    }

    pub(super) fn get_submerged_volume(
        &self,
        center_of_mass_transform: Mat44,
        scale: Vec3,
        surface: &Plane,
    ) -> SubmergedVolume {
        let mut total = SubmergedVolume::default();
        for s in &self.sub_shapes {
            let transform = center_of_mass_transform * s.get_local_transform_no_scale(scale);
            let volume = s.shape.get_submerged_volume(transform, s.transform_scale(scale), surface);
            total.total_volume += volume.total_volume;
            total.submerged_volume += volume.submerged_volume;
            total.center_of_buoyancy += volume.submerged_volume * volume.center_of_buoyancy;
        }
        if total.submerged_volume > 0.0 {
            total.center_of_buoyancy /= total.submerged_volume;
        }
        #[cfg(feature = "debug-renderer")]
        crate::draw::submerged_center(total.center_of_buoyancy);
        total
    }

    pub(super) fn collide_soft_body_vertices(
        &self,
        center_of_mass_transform: Mat44,
        scale: Vec3,
        vertices: &mut [CollideSoftBodyVertex],
        colliding_shape_index: i32,
    ) {
        for s in &self.sub_shapes {
            let transform = center_of_mass_transform * s.get_local_transform_no_scale(scale);
            s.shape.collide_soft_body_vertices(transform, s.transform_scale(scale), vertices, colliding_shape_index);
        }
    }

    pub(super) fn transform_shape(&self, center_of_mass_transform: Mat44, collector: &mut TransformedShapeCollector) {
        for s in &self.sub_shapes {
            let transform = Mat44::rotation_translation(s.get_rotation(), s.get_position_com());
            s.shape.transform_shape(center_of_mass_transform * transform, collector);
        }
    }

    pub(super) fn is_valid_scale(&self, scale: Vec3) -> bool {
        !is_zero_scale(scale)
            && self
                .sub_shapes
                .iter()
                .all(|s| s.is_valid_scale(scale) && s.shape.is_valid_scale(s.transform_scale(scale)))
    }

    pub(super) fn make_scale_valid(&self, scale: Vec3) -> Vec3 {
        let scale = make_non_zero_scale(scale);
        if self.is_valid_scale(scale) {
            return scale;
        }
        let abs_uniform_scale = make_uniform_scale(scale.abs());
        let uniform_scale = scale.get_sign() * abs_uniform_scale;
        if self.is_valid_scale(uniform_scale) {
            return uniform_scale;
        }
        sign(scale.get_x()) * abs_uniform_scale
    }

    pub(super) fn save_binary_state(&self, stream: &mut dyn Write) -> Result<()> {
        [self.center_of_mass, self.local_bounds.min, self.local_bounds.max].save_binary_state(stream)?;
        self.inner_radius.save_binary_state(stream)?;
        (self.sub_shapes.len() as u32).save_binary_state(stream)?;
        for s in &self.sub_shapes {
            s.user_data.save_binary_state(stream)?;
            [s.position_com, s.rotation].save_binary_state(stream)?;
        }
        Ok(())
    }

    /// Restores the children as empty shapes until [`Self::restore_sub_shape_state`]. The caller can [`Self::validate`].
    pub(super) fn restore_binary_state(&mut self, stream: &mut StreamIn) -> Result<()> {
        self.center_of_mass.restore_binary_state(stream)?;
        self.local_bounds.min.restore_binary_state(stream)?;
        self.local_bounds.max.restore_binary_state(stream)?;
        self.inner_radius.restore_binary_state(stream)?;

        let shape = Shape::from(EmptyShape::empty());
        let mut num_sub_shapes = 0_u32;
        num_sub_shapes.restore_binary_state(stream)?;
        // The memory grows with the children that were read, because the number can be wrong
        self.sub_shapes.clear();
        for _ in 0..num_sub_shapes {
            let (mut user_data, mut transform) = (0, [Float3::default(); 2]);
            user_data.restore_binary_state(stream)?;
            transform.restore_binary_state(stream)?;
            let [position_com, rotation] = transform;
            // Only a test for finite values: as in C++, it can be inexact, because `Shape::scale_shape` makes such shapes
            if !Quat::load_float3(rotation).is_normalized(f32::MAX) {
                return Err(invalid("Rotation needs to be normalized!"));
            }
            let is_rotation_identity = rotation == Float3::default();
            self.sub_shapes.push(SubShape {
                shape: shape.clone(),
                position_com,
                rotation,
                user_data,
                is_rotation_identity,
            });
        }
        self.totals = Totals::new(self.sub_shapes.iter().map(|s| &s.shape)).map_err(invalid)?;
        Ok(())
    }

    pub(super) fn save_sub_shape_state(&self) -> Vec<Option<Shape>> {
        self.sub_shapes.iter().map(|s| Some(s.shape.clone())).collect()
    }

    pub(super) fn restore_sub_shape_state(&mut self, sub_shapes: &[Option<Shape>]) -> Result<()> {
        let shapes: Vec<&Shape> = sub_shapes.iter().flatten().collect();
        if shapes.len() != sub_shapes.len() || shapes.len() != self.sub_shapes.len() {
            return Err(invalid("Wrong number of children"));
        }
        self.totals = Totals::new(shapes.iter().copied()).map_err(invalid)?;
        for (sub_shape, shape) in self.sub_shapes.iter_mut().zip(shapes) {
            sub_shape.shape = shape.clone();
        }
        Ok(())
    }
}

/// What a restore computes for a shape, from the children of one save. [`Totals`] can be older: a child can change later.
#[derive(Clone, Copy)]
pub(super) struct Restored {
    depth: u32,
    sub_shape_id_bits: u32,
    num_leaves: u64,
}

impl Restored {
    /// An error when a restore refuses the shape.
    pub(super) fn new(shape: &Shape, children: &[Self]) -> std::result::Result<Self, ShapeError> {
        let compound = shape.get_type() == EShapeType::Compound;
        let mut restored = match shape {
            Shape::Custom(_) => Self { depth: shape.get_depth(), sub_shape_id_bits: 0, num_leaves: 1 },
            _ => Self { depth: 1, sub_shape_id_bits: 0, num_leaves: 0 },
        };
        for child in children {
            restored.depth = restored.depth.max(child.depth + 1);
            restored.sub_shape_id_bits = restored.sub_shape_id_bits.max(child.sub_shape_id_bits);
            restored.num_leaves = restored.num_leaves.saturating_add(child.num_leaves);
        }
        restored.num_leaves = restored.num_leaves.max(1);
        if compound {
            restored.sub_shape_id_bits += get_sub_shape_id_bits(children.len());
        } else if children.is_empty() {
            restored.sub_shape_id_bits = shape.get_sub_shape_id_bits_recursive();
        }
        if restored.depth > StreamIn::MAX_DEPTH || compound && restored.num_leaves > Totals::MAX_LEAVES {
            return Err(ShapeError(TOO_DEEP.into()));
        }
        if compound && restored.sub_shape_id_bits > SubShapeID::MAX_BITS {
            return Err(ShapeError(TOO_MANY_BITS.into()));
        }
        Ok(restored)
    }
}

const NOT_FINITE: &str = "The compound is not finite";

/// The functions of [`CustomShape`] that are the same for all compound shapes. `self.data()` gives the [`CompoundData`].
macro_rules! compound_functions {
    ($sub_type:ident) => {
        fn get_type(&self) -> EShapeType {
            EShapeType::Compound
        }

        fn get_sub_type(&self) -> EShapeSubType {
            EShapeSubType::$sub_type
        }

        fn base(&self) -> &ShapeBase {
            &self.base
        }

        fn base_mut(&mut self) -> &mut ShapeBase {
            &mut self.base
        }

        fn must_be_static(&self) -> bool {
            self.data().must_be_static()
        }

        fn get_center_of_mass(&self) -> Vec3 {
            self.data().center_of_mass
        }

        fn get_depth(&self) -> u32 {
            self.data().get_depth()
        }

        fn get_local_bounds(&self) -> AABox {
            self.data().local_bounds
        }

        fn get_sub_shape_id_bits_recursive(&self) -> u32 {
            self.data().get_sub_shape_id_bits_recursive()
        }

        fn get_world_space_bounds(&self, center_of_mass_transform: Mat44, scale: Vec3) -> AABox {
            self.data().get_world_space_bounds(center_of_mass_transform, scale)
        }

        fn get_inner_radius(&self) -> f32 {
            self.data().inner_radius
        }

        fn get_volume(&self) -> f32 {
            self.data().get_volume()
        }

        fn get_mass_properties(&self) -> MassProperties {
            self.data().get_mass_properties()
        }

        fn get_leaf_shape(&self, _this: &Shape, id: SubShapeID) -> Option<(Shape, SubShapeID)> {
            self.data().get_leaf_shape(id)
        }

        fn get_material(&self, id: SubShapeID) -> PhysicsMaterialRef {
            self.data().get_material(id)
        }

        fn get_surface_normal(&self, id: SubShapeID, local_surface_position: Vec3) -> Vec3 {
            self.data().get_surface_normal(id, local_surface_position)
        }

        fn get_supporting_face(
            &self,
            id: SubShapeID,
            direction: Vec3,
            scale: Vec3,
            center_of_mass_transform: Mat44,
            vertices: &mut Face,
        ) {
            self.data().get_supporting_face(id, direction, scale, center_of_mass_transform, vertices);
        }

        fn get_sub_shape_user_data(&self, id: SubShapeID) -> u64 {
            self.data().get_sub_shape_user_data(id)
        }

        fn get_sub_shape_transformed_shape(
            &self,
            _this: &Shape,
            id: SubShapeID,
            position_com: Vec3,
            rotation: Quat,
            scale: Vec3,
        ) -> (TransformedShape, SubShapeID) {
            self.data().get_sub_shape_transformed_shape(id, position_com, rotation, scale)
        }

        fn get_submerged_volume(
            &self,
            center_of_mass_transform: Mat44,
            scale: Vec3,
            surface: &rustyjolt_geometry::Plane,
        ) -> SubmergedVolume {
            self.data().get_submerged_volume(center_of_mass_transform, scale, surface)
        }

        fn collide_soft_body_vertices(
            &self,
            center_of_mass_transform: Mat44,
            scale: Vec3,
            vertices: &mut [CollideSoftBodyVertex],
            colliding_shape_index: i32,
        ) {
            self.data().collide_soft_body_vertices(center_of_mass_transform, scale, vertices, colliding_shape_index);
        }

        fn transform_shape(
            &self,
            _this: &Shape,
            center_of_mass_transform: Mat44,
            collector: &mut TransformedShapeCollector,
        ) {
            self.data().transform_shape(center_of_mass_transform, collector);
        }

        fn get_triangles_start<'a>(&'a self, _: &AABox, _: Vec3, _: Quat, _: Vec3) -> GetTrianglesContext<'a> {
            debug_assert!(false, "Use collect_transformed_shapes to get the shapes without children first");
            GetTrianglesContext::default()
        }

        fn is_valid_scale(&self, scale: Vec3) -> bool {
            self.data().is_valid_scale(scale)
        }

        fn make_scale_valid(&self, scale: Vec3) -> Vec3 {
            self.data().make_scale_valid(scale)
        }

        fn save_sub_shape_state(&self) -> Vec<Option<Shape>> {
            self.data().save_sub_shape_state()
        }
    };
}

pub(super) use compound_functions;

/// The functions of `CompoundShape` that need no value of the class.
pub(crate) struct CompoundShape;

impl CompoundShape {
    pub(crate) fn register(dispatch: &mut CollisionDispatch) {
        for s1 in EShapeSubType::COMPOUND {
            for s2 in EShapeSubType::ALL {
                dispatch.register_cast_shape(s1, s2, Self::cast_compound_vs_shape);
            }
        }
    }

    fn cast_compound_vs_shape(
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
        let snapshot;
        let data: &CompoundData = match cast.shape {
            Shape::StaticCompound(compound) => compound.data(),
            Shape::MutableCompound(compound) => {
                snapshot = compound.data();
                &snapshot
            }
            _ => return,
        };
        let bits = data.get_sub_shape_id_bits();
        for (index, s) in data.sub_shapes.iter().enumerate() {
            let start = cast.center_of_mass_start * s.get_local_transform_no_scale(cast.scale);
            CollisionDispatch::cast_shape_vs_shape_local_space(
                &ShapeCast::new(&s.shape, s.transform_scale(cast.scale), start, cast.direction),
                settings,
                shape,
                scale,
                filter,
                center_of_mass_transform2,
                id1.push_id(index as u32, bits),
                id2,
                collector,
            );
            if collector.should_early_out() {
                break;
            }
        }
    }
}
