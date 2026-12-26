// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::get_triangles_context::unit_sphere_triangles;
use crate::shape::scale_helpers::is_inside_out;
use crate::*;
use rustyjolt_geometry::*;
use rustyjolt_math::{Mat44, Quat, Vec3, std_min};
use rustyjolt_stream::{BinaryState, StreamIn, rtti};
use std::io::{Error, ErrorKind, Result, Write};

/// The values that all convex shapes have, and what they can use to implement [`CustomShape`].
pub struct ConvexShape {
    /// The base class of C++.
    pub base: ShapeBase,
    /// The material, see [`Self::get_material`].
    /// C++: `ConvexShape::SetMaterial`.
    pub material: Option<PhysicsMaterialRef>,
    /// The density in kg/m³.
    /// C++: `ConvexShape::SetDensity`.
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
        // This is a fallback, most convex shapes should implement a more performant version
        let mut buffer = SupportBuffer::default();
        let support = shape.get_support_function(ESupportMode::IncludeConvexRadius, &mut buffer, Vec3::one());
        let fraction = support.and_then(|support| {
            let mut gjk = GJKClosestPoint::default();
            gjk.cast_ray(ray.origin, ray.direction, DEFAULT_COLLISION_TOLERANCE, &support, hit.fraction)
        });
        if let Some(fraction) = fraction {
            hit.fraction = fraction;
            hit.sub_shape_id2 = id.get_id();
        }
        fraction.is_some()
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
        if !filter.should_collide(this, id.get_id()) {
            return;
        }

        // First do a normal raycast, limited to the early out fraction
        let mut hit = RayCastResult { fraction: collector.get_early_out_fraction(), ..Default::default() };
        if !this.cast_ray(ray, id, &mut hit) {
            return;
        }

        // Check front side
        if settings.treat_convex_as_solid || hit.fraction > 0.0 {
            hit.body_id = TransformedShape::get_body_id(collector.get_context());
            collector.add_hit(&hit);
        }

        // Check if we want back facing hits and the collector still accepts additional hits
        if settings.back_face_mode_convex == EBackFaceMode::CollideWithBackFaces && !collector.should_early_out() {
            // Invert the ray, going from the early out fraction back to the fraction where we found our forward hit
            let start_fraction = std_min(1.0, collector.get_early_out_fraction());
            let delta_fraction = hit.fraction - start_fraction;
            if delta_fraction < 0.0 {
                let inverted_ray = RayCast {
                    origin: ray.origin + start_fraction * ray.direction,
                    direction: delta_fraction * ray.direction,
                };
                let mut inverted_hit = RayCastResult { fraction: 1.0, ..Default::default() };

                // A hit with fraction 0 means that the ray ends inside the object, that is not a back facing hit
                if this.cast_ray(&inverted_ray, id, &mut inverted_hit) && inverted_hit.fraction > 0.0 {
                    // Invert fraction and rescale it to the fraction of the original ray
                    inverted_hit.fraction = hit.fraction + (inverted_hit.fraction - 1.0) * delta_fraction;
                    inverted_hit.body_id = TransformedShape::get_body_id(collector.get_context());
                    collector.add_hit(&inverted_hit);
                }
            }
        }
    }

    /// Implements [`CustomShape::collide_point`] with the support function.
    pub fn collide_point(
        this: &Shape,
        point: Vec3,
        id: SubShapeIDCreator,
        collector: &mut CollidePointCollector,
        filter: ShapeFilterArg,
    ) {
        if !filter.should_collide(this, id.get_id()) || !this.get_local_bounds().contains(point) {
            return;
        }
        let mut buffer = SupportBuffer::default();
        let support = this.get_support_function(ESupportMode::IncludeConvexRadius, &mut buffer, Vec3::one());
        let intersects = support.is_some_and(|support| {
            let mut gjk = GJKClosestPoint::default();
            gjk.intersects(&support, &PointConvexSupport(point), DEFAULT_COLLISION_TOLERANCE, &mut { point })
        });
        if intersects {
            let body_id = TransformedShape::get_body_id(collector.get_context());
            collector.add_hit(&CollidePointResult { body_id, sub_shape_id2: id.get_id() });
        }
    }

    /// Implements [`CustomShape::get_submerged_volume`] with the bounding box.
    pub fn get_submerged_volume(
        local_bounds: &AABox,
        center_of_mass_transform: Mat44,
        scale: Vec3,
        surface: &Plane,
    ) -> SubmergedVolume {
        let extent = local_bounds.get_extent() * scale.abs();
        let total_volume = 8.0 * extent.get_x() * extent.get_y() * extent.get_z();

        // Point i is at 1 for each set bit of i, else at -1
        let points = (0..8).map(|i| Vec3::new([-1.0, 1.0][i & 1], [-1.0, 1.0][i >> 1 & 1], [-1.0, 1.0][i >> 2]));
        let mut buffer = [PolyhedronSubmergedVolumeCalculatorPoint::default(); 8];
        let mut calculator = PolyhedronSubmergedVolumeCalculator::new(
            center_of_mass_transform * Mat44::scale(extent),
            points,
            surface,
            &mut buffer,
        );
        let (submerged_volume, center_of_buoyancy) = if calculator.are_all_above() {
            (0.0, Vec3::zero())
        } else if calculator.are_all_below() {
            (total_volume, center_of_mass_transform.get_translation())
        } else {
            let reference = calculator.get_reference_point_idx();
            let faces = [[0, 2, 3, 1], [4, 6, 2, 0], [4, 5, 7, 6], [1, 3, 7, 5], [2, 6, 7, 3], [0, 1, 5, 4]];
            for [a, b, c, d] in faces.into_iter().filter(|f| !f.contains(&reference)) {
                calculator.add_face(a, b, c);
                calculator.add_face(a, c, d);
            }
            calculator.get_result()
        };
        SubmergedVolume { total_volume, submerged_volume, center_of_buoyancy }
    }

    /// Implements [`CustomShape::get_triangles_start`] with the support function.
    pub fn get_triangles_start<'a>(
        shape: &'a dyn CustomShape,
        position_com: Vec3,
        rotation: Quat,
        scale: Vec3,
    ) -> GetTrianglesContext<'a> {
        GetTrianglesContext::new(
            Mat44::rotation_translation(rotation, position_com) * Mat44::scale(scale),
            is_inside_out(scale),
            unit_sphere_triangles(),
            Some(shape),
            shape.get_material(SubShapeID::default()),
        )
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
        _filter: ShapeFilterArg,
    ) {
        debug_assert!(shape1.get_type() == EShapeType::Convex && shape2.get_type() == EShapeType::Convex);

        let transform_2_to_1 = center_of_mass_transform1.inversed_rotation_translation() * *center_of_mass_transform2;

        // Check if the bounding boxes overlap
        let mut max_separation_distance = settings.max_separation_distance;
        let mut shape1_bbox = shape1.get_local_bounds().scaled(scale1);
        shape1_bbox.expand_by(Vec3::replicate(max_separation_distance));
        let shape2_bbox = shape2.get_local_bounds().scaled(scale2);
        if !OrientedBox::from_box(transform_2_to_1, &shape2_bbox).overlaps_box(&shape1_bbox, 1.0e-6) {
            return;
        }

        // Note: As we don't remember the penetration axis from the last iteration, and it is likely that shape2 is pushed
        // out of collision relative to shape1 by comparing their COM's, we use that as an initial penetration axis:
        // shape2.com - shape1.com. This has been seen to improve performance by approx. 1% over using a fixed axis like
        // (1, 0, 0).
        let mut penetration_axis = transform_2_to_1.get_translation();

        // Ensure that we do not pass in a near zero penetration axis
        if penetration_axis.is_near_zero(1.0e-12) {
            penetration_axis = Vec3::axis_x();
        }

        let mut pen_depth = EPAPenetrationDepth::default();
        let status = {
            let (mut buffer1, mut buffer2) = (SupportBuffer::default(), SupportBuffer::default());
            let mode = ESupportMode::ExcludeConvexRadius;
            let Some(support1) = shape1.get_support_function(mode, &mut buffer1, scale1) else { return };
            let Some(support2) = shape2.get_support_function(mode, &mut buffer2, scale2) else { return };

            // Perform GJK step in the space of shape 1
            if let (ConvexSupport::CapsuleNoConvex(a), ConvexSupport::CapsuleNoConvex(b)) = (&support1, &support2) {
                // The same with the type of the supports: for two capsules GJK is so short that the match in it takes time
                pen_depth.get_penetration_depth_step_gjk(
                    a,
                    support1.get_convex_radius() + max_separation_distance,
                    &TransformedConvexObject { transform: transform_2_to_1, object: b },
                    support2.get_convex_radius(),
                    settings.base.collision_tolerance,
                    &mut penetration_axis,
                )
            } else {
                pen_depth.get_penetration_depth_step_gjk(
                    &support1,
                    support1.get_convex_radius() + max_separation_distance,
                    &TransformedConvexObject { transform: transform_2_to_1, object: &support2 },
                    support2.get_convex_radius(),
                    settings.base.collision_tolerance,
                    &mut penetration_axis,
                )
            }
        };
        let (mut point1, mut point2) = match status {
            PenetrationStatus::Colliding(point1, point2) => (point1, point2),
            PenetrationStatus::NotColliding => return,
            PenetrationStatus::Indeterminate => {
                // We know we're overlapping at this point, so we can set the max separation distance to 0.
                // Numerically it is possible that GJK finds that the shapes are overlapping but EPA finds that they're
                // separated. In order to avoid this, we clamp the max separation distance to 1 so that we don't excessively
                // inflate the shape, but we still inflate it enough to avoid the case where EPA misses the collision.
                max_separation_distance = std_min(max_separation_distance, 1.0);

                let (mut buffer1, mut buffer2) = (SupportBuffer::default(), SupportBuffer::default());
                let mode = ESupportMode::IncludeConvexRadius;
                let Some(support1) = shape1.get_support_function(mode, &mut buffer1, scale1) else { return };
                let Some(support2) = shape2.get_support_function(mode, &mut buffer2, scale2) else { return };

                // Perform the expensive EPA step
                let points = pen_depth.get_penetration_depth_step_epa(
                    &AddConvexRadius { object: &support1, radius: max_separation_distance },
                    &TransformedConvexObject { transform: transform_2_to_1, object: &support2 },
                    settings.base.penetration_tolerance,
                    &mut penetration_axis,
                );
                let Some(points) = points else { return };
                points
            }
        };

        // Check if the penetration is bigger than the early out fraction
        let penetration_depth = (point2 - point1).length() - max_separation_distance;
        if -penetration_depth >= collector.get_early_out_fraction() {
            return;
        }

        // Correct point1 for the added separation distance
        let penetration_axis_len = penetration_axis.length();
        if penetration_axis_len > 0.0 {
            point1 -= penetration_axis * (max_separation_distance / penetration_axis_len);
        }

        // Convert to world space
        point1 = *center_of_mass_transform1 * point1;
        point2 = *center_of_mass_transform1 * point2;
        let mut result = CollideShapeResult::new(
            point1,
            point2,
            center_of_mass_transform1.multiply_3x3(penetration_axis),
            penetration_depth,
            id1.get_id(),
            id2.get_id(),
            TransformedShape::get_body_id(collector.get_context()),
        );

        // Gather faces
        if settings.base.collect_faces_mode == ECollectFacesMode::CollectFaces {
            shape1.get_supporting_face(
                SubShapeID::default(),
                -penetration_axis,
                scale1,
                *center_of_mass_transform1,
                &mut result.shape1_face,
            );
            shape2.get_supporting_face(
                SubShapeID::default(),
                transform_2_to_1.multiply_3x3_transposed(penetration_axis),
                scale2,
                *center_of_mass_transform2,
                &mut result.shape2_face,
            );
        }

        collector.add_hit(&result);
    }

    /// A [`CastShape`] for all pairs of convex shapes.
    pub fn cast_convex_vs_convex(
        shape_cast: &ShapeCast,
        settings: &ShapeCastSettings,
        shape: &Shape,
        scale: Vec3,
        _filter: ShapeFilterArg,
        center_of_mass_transform2: &Mat44,
        id1: SubShapeIDCreator,
        id2: SubShapeIDCreator,
        collector: &mut CastShapeCollector,
    ) {
        let cast_shape = shape_cast.shape;
        debug_assert!(cast_shape.get_type() == EShapeType::Convex && shape.get_type() == EShapeType::Convex);

        // Determine if we want to use the actual shape or a shrunken shape with convex radius
        let mode = if settings.use_shrunken_shape_and_convex_radius {
            ESupportMode::ExcludeConvexRadius
        } else {
            ESupportMode::Default
        };
        let (mut cast_buffer, mut target_buffer) = (SupportBuffer::default(), SupportBuffer::default());
        let Some(cast_support) = cast_shape.get_support_function(mode, &mut cast_buffer, shape_cast.scale) else {
            return;
        };
        let Some(target_support) = shape.get_support_function(mode, &mut target_buffer, scale) else { return };

        // Do a raycast against the result
        let mut pen_depth = EPAPenetrationDepth::default();
        pen_depth.set_continue_cast(settings.continue_cast);
        let hit = pen_depth.cast_shape(
            shape_cast.center_of_mass_start,
            shape_cast.direction,
            settings.base.collision_tolerance,
            settings.base.penetration_tolerance,
            &cast_support,
            &target_support,
            cast_support.get_convex_radius() + settings.extra_convex_radius,
            target_support.get_convex_radius(),
            settings.return_deepest_point,
            collector.get_early_out_fraction(),
        );
        let Some(CastShapeHit { lambda: fraction, point_a, point_b, axis: contact_normal }) = hit else { return };

        // Test if backfacing
        let is_front = contact_normal.dot(shape_cast.direction) >= 0.0;
        if settings.back_face_mode_convex == EBackFaceMode::IgnoreBackFaces && !is_front {
            return;
        }

        let mut result = ShapeCastResult::new(
            fraction,
            *center_of_mass_transform2 * point_a,
            *center_of_mass_transform2 * point_b,
            center_of_mass_transform2.multiply_3x3(contact_normal),
            false,
            id1.get_id(),
            id2.get_id(),
            TransformedShape::get_body_id(collector.get_context()),
        );

        // Early out if this hit is deeper than the collector's early out value
        if fraction == 0.0 && -result.base.penetration_depth >= collector.get_early_out_fraction() {
            return;
        }

        // Gather faces
        if settings.base.collect_faces_mode == ECollectFacesMode::CollectFaces {
            let mut transform_1_to_2 = shape_cast.center_of_mass_start;
            transform_1_to_2.set_translation(transform_1_to_2.get_translation() + fraction * shape_cast.direction);
            cast_shape.get_supporting_face(
                SubShapeID::default(),
                transform_1_to_2.multiply_3x3_transposed(-contact_normal),
                shape_cast.scale,
                *center_of_mass_transform2 * transform_1_to_2,
                &mut result.base.shape1_face,
            );
            shape.get_supporting_face(
                SubShapeID::default(),
                contact_normal,
                scale,
                *center_of_mass_transform2,
                &mut result.base.shape2_face,
            );
        }

        collector.add_hit(&result);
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
    /// C++: `ConvexShapeSettings::SetDensity`.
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
    /// A capsule as a line with a convex radius.
    CapsuleNoConvex(CapsuleNoConvex),
    /// A capsule without convex radius.
    CapsuleWithConvex(CapsuleWithConvex),
    /// A tapered capsule.
    TaperedCapsule(TaperedCapsuleSupport),
    /// A cylinder.
    Cylinder(CylinderSupport),
    /// A tapered cylinder.
    TaperedCylinder(TaperedCylinderSupport),
    /// A triangle with a convex radius.
    TriangleNoConvex(TriangleNoConvex),
    /// A triangle that includes the convex radius.
    TriangleWithConvex(TriangleWithConvex),
    /// A convex hull that includes the convex radius. Without it the hull uses [`Self::Points`].
    HullWithConvex(HullWithConvex<'a>),
    /// The same with a scale.
    HullWithConvexScaled(HullWithConvexScaled<'a>),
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
            Self::CapsuleNoConvex(s) => s.get_convex_radius(),
            Self::CapsuleWithConvex(s) => s.get_convex_radius(),
            Self::TaperedCapsule(s) => s.get_convex_radius(),
            Self::Cylinder(s) => s.get_convex_radius(),
            Self::TaperedCylinder(s) => s.get_convex_radius(),
            Self::TriangleNoConvex(s) => s.get_convex_radius(),
            Self::TriangleWithConvex(s) => s.get_convex_radius(),
            Self::HullWithConvex(s) => s.get_convex_radius(),
            Self::HullWithConvexScaled(s) => s.get_convex_radius(),
            Self::Box { convex_radius, .. } | Self::Points { convex_radius, .. } => convex_radius,
            Self::Custom { shape, mode, scale } => shape.get_convex_radius(mode, scale),
        }
    }
}

impl Support for ConvexSupport<'_> {
    // Inline, because a `Vec3` is returned in memory. The processor waits when the caller reads it with another size.
    #[inline(always)]
    fn get_support(&self, direction: Vec3) -> Vec3 {
        match *self {
            Self::SphereNoConvex { .. } => Vec3::zero(),
            Self::SphereWithConvex { radius } => {
                let length = direction.length();
                if length > 0.0 { (radius / length) * direction } else { Vec3::zero() }
            }
            Self::Box { ref bounds, .. } => bounds.get_support(direction),
            Self::CapsuleNoConvex(ref s) => s.get_support(direction),
            Self::CapsuleWithConvex(ref s) => s.get_support(direction),
            Self::TaperedCapsule(ref s) => s.get_support(direction),
            Self::Cylinder(ref s) => s.get_support(direction),
            Self::TaperedCylinder(ref s) => s.get_support(direction),
            Self::TriangleNoConvex(ref s) => s.get_support(direction),
            Self::TriangleWithConvex(ref s) => s.get_support(direction),
            Self::HullWithConvex(ref s) => s.get_support(direction),
            Self::HullWithConvexScaled(ref s) => s.get_support(direction),
            Self::Points { points, .. } => get_support_of_points(points, direction),
            Self::Custom { shape, mode, scale } => shape.get_support(mode, scale, direction),
        }
    }
}

impl Support for CapsuleNoConvex {
    #[inline(always)]
    fn get_support(&self, direction: Vec3) -> Vec3 {
        self.get_support(direction)
    }
}

/// The point that is furthest in `direction`.
fn get_support_of_points(points: &[Vec3], direction: Vec3) -> Vec3 {
    furthest(points, |point| point.dot(direction)).copied().unwrap_or(Vec3::zero())
}

/// The first point with the largest `distance`, none if no distance is larger than `-f32::MAX`.
#[inline(always)]
pub(super) fn furthest<T>(points: &[T], distance: impl Fn(&T) -> f32) -> Option<&T> {
    // The index instead of the point, so that the compiler does not make a branch that is hard to predict. The points with
    // an even and an odd index are separate, so that the processor does not wait for the comparison before.
    let mut best = [(points.len(), -f32::MAX); 2];
    let mut test = |lane: usize, i: usize, point: &T| {
        let distance = distance(point);
        if distance > best[lane].1 {
            best[lane] = (i, distance);
        }
    };
    let (pairs, last) = points.as_chunks::<2>();
    for (i, [even, odd]) in pairs.iter().enumerate() {
        test(0, 2 * i, even);
        test(1, 2 * i + 1, odd);
    }
    if let [last] = last {
        test(0, points.len() - 1, last);
    }
    // The first one of those with the same distance
    let [even, odd] = best;
    points.get(if odd.1 > even.1 || (odd.1 == even.1 && odd.0 < even.0) { odd.0 } else { even.0 })
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::Arc;

    #[test]
    fn invalid_sizes_are_errors() {
        let sphere = |radius| SphereShape::new(radius, None).map(drop).map_err(|e| e.to_string());
        let cube = |x, y, z, radius| BoxShape::new(Vec3::new(x, y, z), radius, None).map(|b| b.get_convex_radius());
        let invalid = |text: &'static str| Err(ShapeError(text.into()));
        assert_eq!(sphere(0.1), Ok(()));
        for radius in [0.0, -0.0, -1.0, f32::NAN] {
            assert_eq!(sphere(radius), Err("Invalid radius".into()));
        }
        assert_eq!(cube(0.0, 0.0, 0.0, 0.05), Ok(0.0));
        assert_eq!(cube(1.0, 0.02, 1.0, 0.05), Ok(0.02));
        for [x, y, z] in [[-1.0, 1.0, 1.0], [1.0, f32::NAN, 1.0], [1.0, 1.0, f32::NAN]] {
            assert_eq!(cube(x, y, z, 0.05), invalid("Invalid half extent"));
        }
        for radius in [-0.1, f32::NAN] {
            assert_eq!(cube(1.0, 1.0, 1.0, radius), invalid("Invalid convex radius"));
        }
    }

    #[test]
    fn restored_values_are_tested() {
        let restore = |shape: &mut dyn CustomShape, floats: &[f32]| {
            let mut bytes = vec![0; 8];
            floats.iter().for_each(|f| bytes.extend(f.to_le_bytes()));
            shape.restore_binary_state(&mut StreamIn::without_factory(&mut &bytes[..])).map_err(|e| e.to_string())
        };
        let mut sphere = SphereShape::empty();
        assert_eq!(restore(&mut sphere, &[500.0, 2.0]), Ok(()));
        assert_eq!((sphere.base.density, sphere.get_radius()), (500.0, 2.0));
        assert_eq!(restore(&mut sphere, &[500.0, 0.0]), Err("Invalid radius".into()));
        assert!(restore(&mut sphere, &[500.0]).is_err());

        let mut cube = BoxShape::empty();
        assert_eq!(restore(&mut cube, &[500.0, 1.0, 2.0, 3.0, 0.1]), Ok(()));
        assert_eq!((cube.get_half_extent(), cube.get_convex_radius()), (Vec3::new(1.0, 2.0, 3.0), 0.1));
        assert_eq!(restore(&mut cube, &[500.0, 1.0, -2.0, 3.0, 0.1]), Err("Invalid half extent".into()));
        assert_eq!(restore(&mut cube, &[500.0, 1.0, 2.0, 3.0, f32::NAN]), Err("Invalid convex radius".into()));

        // A radius that does not fit in the box would give a box with a negative size
        assert_eq!(restore(&mut cube, &[500.0, 1.0, 2.0, 3.0, 9.0]), Ok(()));
        assert_eq!(cube.get_convex_radius(), 1.0);
    }

    #[test]
    fn a_convex_shape_has_one_material() {
        let material: PhysicsMaterialRef = Arc::new(PhysicsMaterialSimple::default());
        let mut shape = SphereShape::new(1.0, None).unwrap();
        assert!(Arc::ptr_eq(shape.base.get_material(), default_physics_material()));
        assert!(shape.restore_material_state(&[]).is_err());
        assert!(shape.restore_material_state(&[None, None]).is_err());
        shape.restore_material_state(&[Some(material.clone())]).unwrap();
        assert!(Arc::ptr_eq(&shape.get_material(SubShapeID::default()), &material));
        assert!(Arc::ptr_eq(shape.save_material_state()[0].as_ref().unwrap(), &material));

        let mut context = shape.get_triangles_start(&AABox::biggest(), Vec3::zero(), Quat::identity(), Vec3::one());
        let mut vertices = [Vec3::zero().store_float3(); 96];
        let mut materials: Vec<_> = (0..32).map(|_| default_physics_material().clone()).collect();
        assert_eq!(context.get_triangles_next(32, &mut vertices, Some(&mut materials)), 32);
        assert!(materials.iter().all(|m| Arc::ptr_eq(m, &material)));
        assert_eq!(GetTrianglesContext::default().get_triangles_next(32, &mut vertices, None), 0);
    }

    #[test]
    fn no_point_is_further_than_the_lowest_float() {
        let support =
            |points: &[Vec3], direction| ConvexSupport::Points { points, convex_radius: 0.0 }.get_support(direction);
        assert_eq!(support(&[], Vec3::axis_x()), Vec3::zero());
        assert_eq!(support(&[Vec3::nan()], Vec3::axis_x()), Vec3::zero());
        assert_eq!(support(&[Vec3::axis_y(), Vec3::axis_z()], Vec3::axis_x()), Vec3::axis_y());
    }
}
