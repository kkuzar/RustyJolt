// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![expect(unused_variables)] // Step 0: remove it with the last `todo!()` of this file

use crate::*;
use rustyjolt_geometry::{AABox, Plane, Support};
use rustyjolt_math::{Mat44, Quat, Vec3};
use rustyjolt_stream::{BinaryState, StreamIn, rtti};
use std::io::{Error, ErrorKind, Result, Write};

/// The values that all convex shapes have, and what they can use to implement [`CustomShape`].
pub struct ConvexShape {
    /// The base class of C++.
    pub base: ShapeBase,
    /// The material, see [`Self::get_material`].
    pub material: Option<PhysicsMaterialRef>,
    /// The density in kg/m³.
    pub density: f32,
}

impl Default for ConvexShape {
    fn default() -> Self {
        Self::new(None)
    }
}

impl From<&ConvexShapeSettings> for ConvexShape {
    fn from(s: &ConvexShapeSettings) -> Self {
        Self { base: ShapeBase::new(s.base.user_data), material: s.material.clone(), density: s.density }
    }
}

impl ConvexShape {
    /// The values with the default density.
    pub fn new(material: Option<PhysicsMaterialRef>) -> Self {
        Self { base: ShapeBase::default(), material, density: 1000.0 }
    }

    /// The material, or the default one.
    pub fn get_material(&self) -> &PhysicsMaterialRef {
        self.material.as_ref().unwrap_or_else(|| default_physics_material())
    }

    /// Saves the type, the user data and the density. [`CustomShape::save_binary_state`] calls it first.
    pub fn save_binary_state(&self, sub_type: EShapeSubType, stream: &mut dyn Write) -> Result<()> {
        self.base.save_binary_state(sub_type, stream)?;
        self.density.save_binary_state(stream)
    }

    /// Restores the user data and the density. [`CustomShape::restore_binary_state`] calls it first.
    pub fn restore_binary_state(&mut self, stream: &mut StreamIn) -> Result<()> {
        self.base.restore_binary_state(stream)?;
        self.density.restore_binary_state(stream)
    }

    /// Implements [`CustomShape::save_material_state`].
    pub fn save_material_state(&self) -> Vec<Option<PhysicsMaterialRef>> {
        vec![self.material.clone()]
    }

    /// Implements [`CustomShape::restore_material_state`].
    pub fn restore_material_state(&mut self, materials: &[Option<PhysicsMaterialRef>]) -> Result<()> {
        let [material] = materials else {
            return Err(Error::new(ErrorKind::InvalidData, "A convex shape has one material"));
        };
        self.material = material.clone();
        Ok(())
    }

    /// Implements [`CustomShape::cast_ray`] with the support function.
    pub fn cast_ray(
        shape: &(impl CustomShape + ?Sized),
        ray: &RayCast,
        id: SubShapeIDCreator,
        hit: &mut RayCastResult,
    ) -> bool {
        todo!()
    }

    /// Implements [`CustomShape::cast_ray_all`] with [`CustomShape::cast_ray`].
    pub fn cast_ray_all(
        this: &Shape,
        ray: &RayCast,
        settings: &RayCastSettings,
        id: SubShapeIDCreator,
        collector: &mut CastRayCollector,
        filter: ShapeFilterArg,
    ) {
        todo!()
    }

    /// Implements [`CustomShape::collide_point`] with the support function.
    pub fn collide_point(
        this: &Shape,
        point: Vec3,
        id: SubShapeIDCreator,
        collector: &mut CollidePointCollector,
        filter: ShapeFilterArg,
    ) {
        todo!()
    }

    /// Implements [`CustomShape::get_submerged_volume`] with the bounding box.
    pub fn get_submerged_volume(
        local_bounds: &AABox,
        center_of_mass_transform: Mat44,
        scale: Vec3,
        surface: &Plane,
    ) -> SubmergedVolume {
        todo!()
    }

    /// Implements [`CustomShape::get_triangles_start`] with the support function.
    pub fn get_triangles_start<'a>(
        shape: &'a dyn CustomShape,
        position_com: Vec3,
        rotation: Quat,
        scale: Vec3,
    ) -> GetTrianglesContext<'a> {
        todo!()
    }

    /// A [`CollideShape`] for all pairs of convex shapes.
    pub fn collide_convex_vs_convex(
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
        todo!()
    }

    /// A [`CastShape`] for all pairs of convex shapes.
    pub fn cast_convex_vs_convex(
        shape_cast: &ShapeCast,
        settings: &ShapeCastSettings,
        shape: &Shape,
        scale: Vec3,
        filter: ShapeFilterArg,
        center_of_mass_transform2: &Mat44,
        id1: SubShapeIDCreator,
        id2: SubShapeIDCreator,
        collector: &mut CastShapeCollector,
    ) {
        todo!()
    }

    pub(crate) fn register(dispatch: &mut CollisionDispatch) {
        for type1 in EShapeSubType::CONVEX {
            for type2 in EShapeSubType::CONVEX {
                dispatch.register_collide_shape(type1, type2, Self::collide_convex_vs_convex);
                dispatch.register_cast_shape(type1, type2, Self::cast_convex_vs_convex);
            }
        }
    }
}

/// The values that all settings of convex shapes have.
#[derive(Clone)]
pub struct ConvexShapeSettings {
    /// The base class of C++.
    pub base: ShapeSettingsBase,
    /// The material, `None` for the default one.
    pub material: Option<PhysicsMaterialRef>,
    /// The density in kg/m³.
    pub density: f32,
}

rtti!(ConvexShapeSettings, "ConvexShapeSettings" { ..base, "mDensity": density, "mMaterial": material });

impl Default for ConvexShapeSettings {
    fn default() -> Self {
        Self { base: ShapeSettingsBase::default(), material: None, density: 1000.0 }
    }
}

/// How a support function handles the convex radius.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ESupportMode {
    /// The shape is smaller, and [`ConvexSupport::get_convex_radius`] is what is missing. Shapes with sharp edges get
    /// round ones.
    ExcludeConvexRadius,
    /// The full shape. The convex radius is 0.
    IncludeConvexRadius,
    /// The shape that is most precise and fast together with the convex radius.
    Default,
}

/// Memory for the points of a [`ConvexSupport`]. It is on the stack of the caller of
/// [`Shape::get_support_function`].
#[derive(Default)]
pub struct SupportBuffer(Option<[Vec3; Self::MAX_POINTS]>);

impl SupportBuffer {
    /// The largest number of points, that of a convex hull.
    pub const MAX_POINTS: usize = 256;

    /// Stores the points. More than [`Self::MAX_POINTS`] are left out.
    pub fn fill(&mut self, points: impl Iterator<Item = Vec3>) -> &[Vec3] {
        let mut length = 0;
        let buffer = self.0.get_or_insert([Vec3::zero(); Self::MAX_POINTS]);
        for (to, point) in buffer.iter_mut().zip(points) {
            *to = point;
            length += 1;
        }
        &buffer[..length]
    }
}

/// The support function of a convex shape with a scale. In C++ `ConvexShape::Support`, a class for each shape.
#[derive(Clone, Copy)]
pub enum ConvexSupport<'a> {
    /// A sphere as a point with a convex radius.
    SphereNoConvex {
        /// The radius.
        radius: f32,
    },
    /// A sphere without convex radius.
    SphereWithConvex {
        /// The radius.
        radius: f32,
    },
    /// A box.
    Box {
        /// The box without the convex radius.
        bounds: AABox,
        /// The convex radius.
        convex_radius: f32,
    },
    /// The hull of points. The result is the zero vector when no point is further than `-f32::MAX`.
    Points {
        /// The points, for example from [`SupportBuffer::fill`].
        points: &'a [Vec3],
        /// The convex radius.
        convex_radius: f32,
    },
    /// A shape of the application.
    Custom {
        /// The function.
        shape: &'a dyn CustomSupport,
        /// The first parameter.
        mode: ESupportMode,
        /// The second parameter.
        scale: Vec3,
    },
}

/// The support function of a shape of the application, for [`ConvexSupport::Custom`].
pub trait CustomSupport {
    /// The point that is furthest in `direction`, which has any length and can be zero.
    fn get_support(&self, mode: ESupportMode, scale: Vec3, direction: Vec3) -> Vec3;

    /// The radius to add to the result of [`Self::get_support`].
    fn get_convex_radius(&self, mode: ESupportMode, scale: Vec3) -> f32;
}

impl ConvexSupport<'_> {
    /// The radius to add to the points.
    pub fn get_convex_radius(&self) -> f32 {
        match *self {
            Self::SphereNoConvex { radius } => radius,
            Self::SphereWithConvex { .. } => 0.0,
            Self::Box { convex_radius, .. } | Self::Points { convex_radius, .. } => convex_radius,
            Self::Custom { shape, mode, scale } => shape.get_convex_radius(mode, scale),
        }
    }
}

impl Support for ConvexSupport<'_> {
    fn get_support(&self, direction: Vec3) -> Vec3 {
        todo!()
    }
}
