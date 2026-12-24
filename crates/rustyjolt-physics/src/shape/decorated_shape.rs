// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::base::TOO_DEEP;
use crate::*;
use rustyjolt_math::Vec3;
use rustyjolt_stream::{StreamIn, rtti};
use std::cell::Cell;
use std::sync::Arc;

/// A child of a shape in the settings of the shape. When both are set, the shape is used. Only the settings are saved with
/// the ObjectStream.
#[derive(Clone, Default)]
pub struct ShapeSource {
    /// The settings of the child.
    pub settings: Option<Arc<dyn ShapeSettings>>,
    /// The child.
    pub shape: Option<Shape>,
}

impl From<Shape> for ShapeSource {
    fn from(shape: Shape) -> Self {
        Self { settings: None, shape: Some(shape) }
    }
}

impl From<Arc<dyn ShapeSettings>> for ShapeSource {
    fn from(settings: Arc<dyn ShapeSettings>) -> Self {
        Self { settings: Some(settings), shape: None }
    }
}

impl<T: ShapeSettings> From<T> for ShapeSource {
    fn from(settings: T) -> Self {
        Self::from(Arc::new(settings) as Arc<dyn ShapeSettings>)
    }
}

thread_local! {
    /// How many calls of [`ShapeSource::get`] are active: each one can be in the `create` of another.
    static DEPTH: Cell<u32> = const { Cell::new(0) };
}

/// Subtracts what [`ShapeSource::get`] added to [`DEPTH`], also after a panic.
struct Nested;

impl Drop for Nested {
    fn drop(&mut self) {
        DEPTH.set(DEPTH.get() - 1);
    }
}

impl ShapeSource {
    /// The shape, created from its settings if necessary. `None` when there is neither.
    ///
    /// An error when there are more than [`StreamIn::MAX_DEPTH`] settings in settings. All settings on the way keep this
    /// error, as every result of `create`: later they also fail alone, until `clear_cached_result`.
    pub fn get(&self) -> Option<ShapeResult> {
        if let Some(shape) = &self.shape {
            return Some(Ok(shape.clone()));
        }
        let settings = self.settings.as_ref()?;
        if DEPTH.get() >= StreamIn::MAX_DEPTH {
            return Some(Err(ShapeError(TOO_DEEP.into())));
        }
        DEPTH.set(DEPTH.get() + 1);
        let _nested = Nested;
        Some(settings.create())
    }
}

/// The values that all settings of shapes that change one other shape have.
#[derive(Clone, Default)]
pub struct DecoratedShapeSettings {
    /// The base class of C++.
    pub base: ShapeSettingsBase,
    /// The shape to change.
    /// C++: `DecoratedShapeSettings::mInnerShapePtr`.
    pub inner: ShapeSource,
}

rtti!(DecoratedShapeSettings, "DecoratedShapeSettings" { ..base, "mInnerShape": inner.settings });

impl DecoratedShapeSettings {
    /// The settings.
    pub fn new(inner: impl Into<ShapeSource>) -> Self {
        Self { base: ShapeSettingsBase::default(), inner: inner.into() }
    }
}

/// The values that all shapes that change one other shape have.
pub(super) struct DecoratedShape {
    pub(super) base: ShapeBase,
    pub(super) inner: Shape,
}

impl DecoratedShape {
    /// The value before it is restored.
    pub(super) fn empty() -> Self {
        Self { base: ShapeBase::default(), inner: EmptyShape::empty().into() }
    }

    pub(super) fn new(inner: Shape) -> Result<Self, ShapeError> {
        if inner.get_depth() >= StreamIn::MAX_DEPTH {
            return Err(ShapeError(TOO_DEEP.into()));
        }
        Ok(Self { base: ShapeBase::default(), inner })
    }

    pub(super) fn from_settings(settings: &DecoratedShapeSettings) -> Result<Self, ShapeError> {
        let inner = settings.inner.get().ok_or(ShapeError("Inner shape is null!".into()))??;
        Ok(Self { base: ShapeBase::new(settings.base.user_data), ..Self::new(inner)? })
    }
}

pub(super) fn is_finite(v: Vec3) -> bool {
    (0..3).all(|i| v[i].is_finite())
}

/// `create` of the settings of a [`DecoratedShape`], from `from_settings` of the shape.
macro_rules! decorated_settings {
    ($settings:ident, $shape:ident) => {
        impl ShapeSettings for $settings {
            fn create(&self) -> ShapeResult {
                self.base.base.cached(|| $shape::from_settings(self).map(Shape::from))
            }

            fn base(&self) -> &ShapeSettingsBase {
                &self.base.base
            }

            fn base_mut(&mut self) -> &mut ShapeSettingsBase {
                &mut self.base.base
            }
        }
    };
}

/// The functions of [`CustomShape`] that are the same for each shape with a [`DecoratedShape`]. The shape has these
/// functions, which bring a value to the space of the inner shape:
/// - `to_inner`: a scale and the transform of the center of mass
/// - `ray_to_inner` and `point_to_inner`
/// - `cast_to_inner`: a shape cast against this shape, which has a scale
/// - `validate`: tests the values, also with a new inner shape
macro_rules! decorated_functions {
    ($sub_type:ident) => {
        fn get_type(&self) -> EShapeType {
            EShapeType::Decorated
        }

        fn get_sub_type(&self) -> EShapeSubType {
            EShapeSubType::$sub_type
        }

        fn base(&self) -> &ShapeBase {
            &self.base.base
        }

        fn base_mut(&mut self) -> &mut ShapeBase {
            &mut self.base.base
        }

        fn must_be_static(&self) -> bool {
            self.base.inner.must_be_static()
        }

        fn get_depth(&self) -> u32 {
            self.base.inner.get_depth() + 1
        }

        fn get_sub_shape_id_bits_recursive(&self) -> u32 {
            self.base.inner.get_sub_shape_id_bits_recursive()
        }

        fn get_world_space_bounds(&self, center_of_mass_transform: Mat44, scale: Vec3) -> AABox {
            let (scale, transform) = self.to_inner(scale, center_of_mass_transform);
            self.base.inner.get_world_space_bounds(transform, scale)
        }

        fn get_stats(&self) -> Stats {
            Stats { size_bytes: size_of::<Self>(), num_triangles: 0 }
        }

        fn get_leaf_shape(&self, _this: &Shape, id: SubShapeID) -> Option<(Shape, SubShapeID)> {
            self.base.inner.get_leaf_shape(id)
        }

        fn get_material(&self, id: SubShapeID) -> PhysicsMaterialRef {
            self.base.inner.get_material(id)
        }

        fn get_sub_shape_user_data(&self, id: SubShapeID) -> u64 {
            self.base.inner.get_sub_shape_user_data(id)
        }

        fn get_submerged_volume(
            &self,
            center_of_mass_transform: Mat44,
            scale: Vec3,
            surface: &Plane,
        ) -> SubmergedVolume {
            let (scale, transform) = self.to_inner(scale, center_of_mass_transform);
            self.base.inner.get_submerged_volume(transform, scale, surface)
        }

        fn cast_ray(&self, ray: &RayCast, id: SubShapeIDCreator, hit: &mut RayCastResult) -> bool {
            self.base.inner.cast_ray(&self.ray_to_inner(ray), id, hit)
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
                self.base.inner.cast_ray_all(&self.ray_to_inner(ray), settings, id, collector, filter);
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
                self.base.inner.collide_point(self.point_to_inner(point), id, collector, filter);
            }
        }

        fn collide_soft_body_vertices(
            &self,
            center_of_mass_transform: Mat44,
            scale: Vec3,
            vertices: &mut [CollideSoftBodyVertex],
            colliding_shape_index: i32,
        ) {
            let (scale, transform) = self.to_inner(scale, center_of_mass_transform);
            self.base.inner.collide_soft_body_vertices(transform, scale, vertices, colliding_shape_index);
        }

        fn get_triangles_start<'a>(&'a self, _: &AABox, _: Vec3, _: Quat, _: Vec3) -> GetTrianglesContext<'a> {
            debug_assert!(false, "Use collect_transformed_shapes to get the shapes without children first");
            GetTrianglesContext::default()
        }

        fn save_sub_shape_state(&self) -> Vec<Option<Shape>> {
            vec![Some(self.base.inner.clone())]
        }

        fn restore_sub_shape_state(&mut self, sub_shapes: &[Option<Shape>]) -> Result<()> {
            let [Some(inner)] = sub_shapes else { return Err(invalid("The shape needs one child")) };
            self.base.inner = inner.clone();
            self.validate().map_err(invalid)
        }
    };
}

/// Registers the functions that replace a shape with a [`DecoratedShape`] by the inner shape.
macro_rules! register_decorated {
    ($dispatch:ident, $sub_type:ident, $as_type:ident) => {
        for s in EShapeSubType::ALL {
            $dispatch.register_collide_shape(
                EShapeSubType::$sub_type,
                s,
                |shape1, shape2, scale1, scale2, transform1, transform2, id1, id2, settings, collector, filter| {
                    let Some(shape1) = shape1.$as_type() else { return };
                    let (scale1, transform1) = shape1.to_inner(scale1, *transform1);
                    let shape1 = &shape1.base.inner;
                    CollisionDispatch::collide_shape_vs_shape(
                        shape1,
                        shape2,
                        scale1,
                        scale2,
                        &transform1,
                        transform2,
                        id1,
                        id2,
                        settings,
                        collector,
                        filter,
                    );
                },
            );
            $dispatch.register_collide_shape(
                s,
                EShapeSubType::$sub_type,
                |shape1, shape2, scale1, scale2, transform1, transform2, id1, id2, settings, collector, filter| {
                    let Some(shape2) = shape2.$as_type() else { return };
                    let (scale2, transform2) = shape2.to_inner(scale2, *transform2);
                    let shape2 = &shape2.base.inner;
                    CollisionDispatch::collide_shape_vs_shape(
                        shape1,
                        shape2,
                        scale1,
                        scale2,
                        transform1,
                        &transform2,
                        id1,
                        id2,
                        settings,
                        collector,
                        filter,
                    );
                },
            );
            $dispatch.register_cast_shape(
                EShapeSubType::$sub_type,
                s,
                |cast, settings, shape, scale, filter, transform2, id1, id2, collector| {
                    let Some(shape1) = cast.shape.$as_type() else { return };
                    let (scale1, start) = shape1.to_inner(cast.scale, cast.center_of_mass_start);
                    let cast = ShapeCast::new(&shape1.base.inner, scale1, start, cast.direction);
                    CollisionDispatch::cast_shape_vs_shape_local_space(
                        &cast, settings, shape, scale, filter, transform2, id1, id2, collector,
                    );
                },
            );
            $dispatch.register_cast_shape(
                s,
                EShapeSubType::$sub_type,
                |cast, settings, shape, scale, filter, transform2, id1, id2, collector| {
                    let Some(shape) = shape.$as_type() else { return };
                    let cast = shape.cast_to_inner(cast, scale);
                    let (scale, transform2) = shape.to_inner(scale, *transform2);
                    let shape = &shape.base.inner;
                    CollisionDispatch::cast_shape_vs_shape_local_space(
                        &cast,
                        settings,
                        shape,
                        scale,
                        filter,
                        &transform2,
                        id1,
                        id2,
                        collector,
                    );
                },
            );
        }
    };
}

pub(super) use {decorated_functions, decorated_settings, register_decorated};
