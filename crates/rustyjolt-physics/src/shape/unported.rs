// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Shapes that are not ported yet. The author of a shape replaces its file; the last one removes this file.

use crate::ShapeError;

pub(super) const NOT_PORTED: ShapeError = ShapeError(std::borrow::Cow::Borrowed("not ported yet"));

/// Defines a shape that cannot be created or restored, and `create` of its settings.
macro_rules! unported_shape {
    ($shape:ident, $type:ident, $sub_type:ident, $settings:ident($($base:ident).+)) => {
        /// Not ported yet: nothing creates it.
        pub struct $shape {
            base: ShapeBase,
        }

        impl $shape {
            /// The value before it is restored. Not public and not `Default`, because such a shape collides with nothing.
            pub(super) fn empty() -> Self {
                Self { base: ShapeBase::default() }
            }
        }

        impl ShapeSettings for $settings {
            fn create(&self) -> ShapeResult {
                self.$($base).+.cached(|| Err(crate::shape::unported::NOT_PORTED))
            }

            fn base(&self) -> &ShapeSettingsBase {
                &self.$($base).+
            }

            fn base_mut(&mut self) -> &mut ShapeSettingsBase {
                &mut self.$($base).+
            }
        }

        const _: () = {
            use rustyjolt_geometry::{AABox, Plane};
            use rustyjolt_math::{Mat44, Quat, Vec3};

            impl CustomShape for $shape {
                fn get_type(&self) -> EShapeType {
                    EShapeType::$type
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

                fn get_local_bounds(&self) -> AABox {
                    AABox::new(Vec3::zero(), Vec3::zero())
                }

                fn get_sub_shape_id_bits_recursive(&self) -> u32 {
                    0
                }

                fn get_inner_radius(&self) -> f32 {
                    0.0
                }

                fn get_volume(&self) -> f32 {
                    0.0
                }

                fn get_mass_properties(&self) -> MassProperties {
                    MassProperties::default()
                }

                fn get_stats(&self) -> Stats {
                    Stats { size_bytes: size_of::<Self>(), num_triangles: 0 }
                }

                fn get_material(&self, _: SubShapeID) -> PhysicsMaterialRef {
                    default_physics_material().clone()
                }

                fn get_surface_normal(&self, _: SubShapeID, _: Vec3) -> Vec3 {
                    Vec3::zero()
                }

                fn get_submerged_volume(&self, _: Mat44, _: Vec3, _: &Plane) -> SubmergedVolume {
                    SubmergedVolume::default()
                }

                fn cast_ray(&self, _: &RayCast, _: SubShapeIDCreator, _: &mut RayCastResult) -> bool {
                    false
                }

                fn cast_ray_all(
                    &self,
                    _: &Shape,
                    _: &RayCast,
                    _: &RayCastSettings,
                    _: SubShapeIDCreator,
                    _: &mut CastRayCollector,
                    _: ShapeFilterArg,
                ) {
                }

                fn collide_point(
                    &self,
                    _: &Shape,
                    _: Vec3,
                    _: SubShapeIDCreator,
                    _: &mut CollidePointCollector,
                    _: ShapeFilterArg,
                ) {
                }

                fn collide_soft_body_vertices(&self, _: Mat44, _: Vec3, _: &mut [CollideSoftBodyVertex], _: i32) {}

                fn get_triangles_start<'a>(&'a self, _: &AABox, _: Vec3, _: Quat, _: Vec3) -> GetTrianglesContext<'a> {
                    GetTrianglesContext::default()
                }

                fn restore_binary_state(&mut self, _: &mut rustyjolt_stream::StreamIn) -> std::io::Result<()> {
                    Err(super::base::invalid(crate::shape::unported::NOT_PORTED))
                }
            }
        };
    };
}

/// Defines parts of [`crate::ConvexSupport`] that cannot exist yet.
macro_rules! unported_support {
    ($($name:ident $(<$a:lifetime>)?),+) => {$(
        /// Not ported yet: there is no value of this type.
        #[derive(Clone, Copy)]
        pub struct $name $(<$a>)? (std::convert::Infallible $(, std::marker::PhantomData<&$a ()>)?);

        impl $(<$a>)? $name $(<$a>)? {
            pub(super) fn get_convex_radius(&self) -> f32 {
                match self.0 {}
            }

            #[inline(always)]
            pub(super) fn get_support(&self, _direction: rustyjolt_math::Vec3) -> rustyjolt_math::Vec3 {
                match self.0 {}
            }
        }
    )+};
}

/// Defines a part of [`crate::GetTrianglesContext`] that cannot exist yet.
macro_rules! unported_triangles {
    ($name:ident) => {
        pub(super) struct $name<'a>(std::convert::Infallible, std::marker::PhantomData<&'a ()>);

        impl $name<'_> {
            /// See [`GetTrianglesContext::get_triangles_next`].
            pub(super) fn get_triangles_next(
                &mut self,
                _max_triangles: usize,
                _vertices: &mut [rustyjolt_math::Float3],
                _materials: Option<&mut [PhysicsMaterialRef]>,
            ) -> usize {
                match self.0 {}
            }
        }
    };
}

pub(super) use {unported_shape, unported_support, unported_triangles};
