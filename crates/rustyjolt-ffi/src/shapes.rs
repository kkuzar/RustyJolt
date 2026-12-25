// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT
//! All shapes but the sphere, the box and the capsule.

use crate::arrays::Reader;
use crate::types::{Shape, *};
use crate::world::HASH_SEED;
use rustyjolt::core::hash_bytes;
use rustyjolt::geometry::{IndexedTriangle, Plane};
use rustyjolt::math;
use rustyjolt::physics::{self, *};
use rustyjolt::stream::{Factory, StreamIn};
use std::sync::Arc;

/// For the bounds of a shape around its center of mass (m).
const MAX_BOUNDS: f32 = 2.0e5;
/// For the smallest dynamic bodies (kg m²): that of a sphere with the smallest radius is a bit larger.
const MIN_INERTIA: f64 = 5.0e-18;
/// The same, and the largest ratio of the sum of the moments to the smallest one, when the axes of a shape are not X, Y and
/// Z, for example a rod in a corner of a compound. Then the engine calculates its axes. The numbers are from millions of random
/// bodies: beyond them the smallest moment was wrong, or an assertion of the engine failed. The ratio is that of a rod that is
/// 90 times (square) or 78 times (round) longer than thick.
const MIN_SLANTED_INERTIA: f64 = 2.0e-14;
const MAX_SLANTED_INERTIA_RATIO: f32 = 8192.0;
/// The numbers outside of the diagonal are only rounding when their square is below this part of the product of the smallest
/// moment and the sum of the moments. Hulls along an axis have such numbers. In 28 million random rods the smallest moment was
/// then exact to 1e-7. But above this ratio an assertion of the engine, which exists only in debug builds, failed for up to 10 %.
const MAX_ROUNDING: f64 = 1.0e-6;
const MAX_ROUNDED_INERTIA_RATIO: f32 = 1.0e5;
/// For bodies with `linear_cast` (m).
const MIN_INNER_RADIUS: f32 = 1.0e-7;
/// For each axis of a scale, which can also be negative.
const SCALES: std::ops::RangeInclusive<f32> = 1.0e-3..=1.0e3;
/// For the shapes in a shape. A query gives a hit for each, and a small compound of compounds can have millions.
const MAX_PARTS: usize = 65_536;
/// The start of a saved shape. The number changes with the format.
const MAGIC: &[u8; 8] = b"RJSHAPE1";

/// A part of [`Shape::compound`].
#[derive(Clone, uniffi::Record)]
pub struct ChildShape {
    #[allow(missing_docs)]
    pub shape: Arc<Shape>,
    /// Where the origin of the part is.
    #[uniffi(default)]
    pub position: Vec3,
    #[uniffi(default)]
    #[allow(missing_docs)]
    pub rotation: Quat,
}

/// Checks the shape and the mass of a new body.
pub(crate) fn check_shape(body: &mut BodyCreationSettings) -> Result<()> {
    let shape = body.get_shape()?;
    if body.motion_type == EMotionType::Kinematic {
        // Not used, but the engine calculates it, and a shape can be too thin for this
        body.override_mass_properties = EOverrideMassProperties::MassAndInertiaProvided;
        body.mass_properties_override = MassProperties { mass: 1.0, inertia: math::Mat44::identity() };
    }
    if shape.must_be_static() {
        // They cannot collide with each other
        let text =
            "a mesh, a height field or a plane cannot be dynamic or a sensor: use convex shapes, a compound or a box";
        return check(body.motion_type != EMotionType::Dynamic && !body.is_sensor, text);
    }
    if body.motion_type != EMotionType::Dynamic {
        return Ok(());
    }
    // The cast of a body lets it sink in by a part of this. It is 0 for a cone, and negative for a negative scale.
    let can_cast = body.motion_quality == EMotionQuality::Discrete || shape.get_inner_radius() >= MIN_INNER_RADIUS;
    check(can_cast, "linear_cast needs a shape without a tip and without a negative scale")?;
    let MassProperties { mass, inertia } = body.get_mass_properties()?;
    check_range(mass, MIN_MASS..=MAX_MASS, "the mass")?;
    check_inertia(&inertia)
}

fn check_inertia(inertia: &math::Mat44) -> Result<()> {
    let i = |row, column| f64::from(inertia[(row, column)]);
    let trace = i(0, 0) + i(1, 1) + i(2, 2);
    let determinant = i(0, 0) * (i(1, 1) * i(2, 2) - i(1, 2) * i(2, 1))
        - i(0, 1) * (i(1, 0) * i(2, 2) - i(1, 2) * i(2, 0))
        + i(0, 2) * (i(1, 0) * i(2, 1) - i(1, 1) * i(2, 0));
    // The smallest principal moment of a rod, which has two equal large ones. For other shapes it is a bit less. It grows
    // with the square of the thickness.
    let smallest = 4.0 * determinant / (trace * trace);
    let others = [(0, 1), (0, 2), (1, 2)].map(|(row, column)| (i(row, column), i(column, row)));
    let is_exact = others.iter().all(|(a, b)| (a - b).abs() <= 1.0e-3 * smallest);
    check(is_exact, "the parts of a dynamic body are too far away for their size, see the limits in the README")?;
    let square = others.iter().map(|(a, b)| a * a + b * b).sum::<f64>();
    let (min, max_ratio) = if square == 0.0 {
        (MIN_INERTIA, MAX_INERTIA_RATIO)
    } else if square <= MAX_ROUNDING * smallest * trace {
        (MIN_INERTIA, MAX_ROUNDED_INERTIA_RATIO)
    } else {
        (MIN_SLANTED_INERTIA, MAX_SLANTED_INERTIA_RATIO)
    };
    // An almost flat hull can have negative moments
    let is_positive = (0..3).all(|axis| i(axis, axis) > 0.0);
    check(is_positive && smallest > 0.0, "a dynamic body has no volume")?;
    check(smallest >= min, "a dynamic body is too small, see the limits in the README")?;
    let is_thick = smallest * f64::from(max_ratio) >= trace;
    check(is_thick, "a dynamic body is too thin for its length, see the limits in the README")
}

/// The numbers of a list of vertices.
fn read_vertices<T>(bytes: &[u8], f: impl Fn(f32, f32, f32) -> T) -> Result<Vec<T>> {
    Reader::rows(bytes, 12, |r| {
        let Vec3 { x, y, z } = r.vec3();
        check([x, y, z].iter().all(|v| v.abs() <= *SIZES.end()), "a vertex is not finite or above 1e5")?;
        Ok(f(x, y, z))
    })
}

/// The number of shapes in a shape, or more than [`MAX_PARTS`].
fn count_parts(shape: &physics::Shape) -> usize {
    let (mut num_parts, mut shapes) = (0, vec![shape]);
    while let Some(shape) = shapes.pop()
        && num_parts <= MAX_PARTS
    {
        match shape {
            physics::Shape::StaticCompound(shape) => {
                shapes.extend(shape.get_sub_shapes().iter().map(SubShape::get_shape))
            }
            physics::Shape::Scaled(shape) => shapes.push(shape.get_inner_shape()),
            physics::Shape::RotatedTranslated(shape) => shapes.push(shape.get_inner_shape()),
            physics::Shape::OffsetCenterOfMass(shape) => shapes.push(shape.get_inner_shape()),
            _ => num_parts += 1,
        }
    }
    num_parts
}

impl Shape {
    fn new(shape: impl Into<physics::Shape>) -> Result<Self> {
        let shape = shape.into();
        let bounds = shape.get_local_bounds();
        let is_small = |v: math::Vec3| (0..3).all(|i| v[i].abs() <= MAX_BOUNDS);
        let is_valid = is_small(bounds.min) && is_small(bounds.max) && is_small(shape.get_center_of_mass());
        check(is_valid, "the shape is more than 2e5 m away from its center of mass, or the center from the origin")?;
        check(count_parts(&shape) <= MAX_PARTS, "a shape has more than 65536 parts")?;
        Ok(Self(shape))
    }
}

#[uniffi::export]
impl Shape {
    /// A cylinder along Y. The convex radius rounds its edges for the collision, but the cylinder does not grow.
    #[uniffi::constructor(default(convex_radius = 0.05))]
    pub fn cylinder(half_height: f32, radius: f32, convex_radius: f32) -> Result<Self> {
        check_range(half_height, SIZES, "half_height")?;
        check_range(radius, SIZES, "radius")?;
        check_range(convex_radius, 0.0..=*SIZES.end(), "convex_radius")?;
        Self::new(CylinderShape::new(half_height, radius, convex_radius, None)?)
    }

    /// A capsule along Y with two radii. `half_height` is half of the distance of the centers of the two spheres. When one
    /// sphere is in the other, it is only the large sphere.
    #[uniffi::constructor]
    pub fn tapered_capsule(half_height: f32, top_radius: f32, bottom_radius: f32) -> Result<Self> {
        check_range(half_height, SIZES, "half_height")?;
        check_range(top_radius, SIZES, "top_radius")?;
        check_range(bottom_radius, SIZES, "bottom_radius")?;
        Self::new(TaperedCapsuleShapeSettings::new(half_height, top_radius, bottom_radius, None).create()?)
    }

    /// A cylinder along Y with two radii. One of them can be 0, which is a cone.
    #[uniffi::constructor(default(convex_radius = 0.05))]
    pub fn tapered_cylinder(half_height: f32, top_radius: f32, bottom_radius: f32, convex_radius: f32) -> Result<Self> {
        check_range(half_height, SIZES, "half_height")?;
        check(top_radius != 0.0 || bottom_radius != 0.0, "both radii are 0")?;
        for (radius, name) in [(top_radius, "top_radius"), (bottom_radius, "bottom_radius")] {
            if radius != 0.0 {
                check_range(radius, SIZES, name)?;
            }
        }
        check_range(convex_radius, 0.0..=*SIZES.end(), "convex_radius")?;
        let convex_radius = math::std_min(convex_radius, half_height);
        let settings = TaperedCylinderShapeSettings::new(half_height, top_radius, bottom_radius, convex_radius, None);
        Self::new(settings.create()?)
    }

    /// The convex hull of points. An entry has 12 bytes: X, Y and Z, at most 1e5 m from the origin. The hull has at most 256
    /// corners: with more it is a bit smaller than the points. The convex radius rounds its edges for the collision, but the
    /// hull does not grow.
    #[uniffi::constructor(default(max_convex_radius = 0.05))]
    pub fn convex_hull(points: &[u8], max_convex_radius: f32) -> Result<Self> {
        check_range(max_convex_radius, 0.0..=*SIZES.end(), "max_convex_radius")?;
        let points = read_vertices(points, math::Vec3::new)?;
        Self::new(ConvexHullShapeSettings::new(points, max_convex_radius, None).create()?)
    }

    /// One triangle, counter clockwise. It has no volume, so a dynamic body cannot have it.
    #[uniffi::constructor(default(convex_radius = 0.0))]
    pub fn triangle(v1: Vec3, v2: Vec3, v3: Vec3, convex_radius: f32) -> Result<Self> {
        check_range(convex_radius, 0.0..=*SIZES.end(), "convex_radius")?;
        let max = (*SIZES.end()).into();
        let [v1, v2, v3] = [v1.checked(max, "v1")?, v2.checked(max, "v2")?, v3.checked(max, "v3")?];
        check((v2 - v1).cross(v3 - v1).length_sq() >= 1.0e-18, "the triangle has no area")?;
        Self::new(TriangleShape::new(v1, v2, v3, convex_radius, None)?)
    }

    /// Everything below a plane: the points where `normal · point + constant` is negative. The length of the normal must be
    /// 1. Not for dynamic bodies and sensors. Collisions and hits of queries more than `half_extent` away from its center can
    /// be missed, so it must be larger than the place that you use.
    #[uniffi::constructor(default(constant = 0.0, half_extent = 1000.0))]
    pub fn plane(normal: Vec3, constant: f32, half_extent: f32) -> Result<Self> {
        let normal = normal.checked(2.0, "normal")?;
        check(normal.is_normalized(1.0e-5), "the length of the normal is not 1")?;
        check_range(constant, -*SIZES.end()..=*SIZES.end(), "constant")?;
        check_range(half_extent, SIZES, "half_extent")?;
        Self::new(PlaneShape::new(Plane::new(normal, constant), None, half_extent)?)
    }

    /// Triangles, counter clockwise when you look at their front. An entry of `vertices` has 12 bytes: X, Y and Z, at most
    /// 1e5 m from the origin. An entry of `indices` has 12 bytes: three `u32`. Triangles without an area and duplicates are
    /// left out. Not for dynamic bodies and sensors.
    #[uniffi::constructor]
    pub fn mesh(vertices: &[u8], indices: &[u8]) -> Result<Self> {
        let vertices = read_vertices(vertices, math::Float3::new)?;
        let triangles = Reader::rows(indices, 12, |r| {
            let [a, b, c] = [(); 3].map(|_| u32::from_le_bytes(r.take()));
            Ok(IndexedTriangle::new(a, b, c, 0, 0))
        })?;
        Self::new(MeshShapeSettings::from_indexed(vertices, triangles, Vec::new()).create()?)
    }

    /// Terrain: a grid of `sample_count * sample_count` heights (`f32`), row by row. Sample `x` of row `z` is at
    /// `offset + scale * (x, height, z)`, which is at most 1e5 m from the origin on each axis. The largest finite `f32` is a
    /// hole: the triangles at this sample are missing. At least 4 samples in a row; a power of 2 is best. A height has 8 bits in each block of 2 * 2 squares. Not for
    /// dynamic bodies and sensors.
    #[uniffi::constructor]
    pub fn height_field(sample_count: u32, samples: &[u8], offset: Vec3, scale: Vec3) -> Result<Self> {
        let max = *SIZES.end();
        for size in [scale.x, scale.y, scale.z] {
            check_range(size, SIZES, "scale")?;
        }
        let samples = Reader::rows(samples, 4, |r| {
            let height = f32::from_le_bytes(r.take());
            let is_hole = height == HeightFieldShape::NO_COLLISION_VALUE;
            check(is_hole || (offset.y + scale.y * height).abs() <= max, "a height is not finite or above 1e5")?;
            Ok(height)
        })?;
        let far = |offset: f32, scale: f32| (offset + scale * sample_count as f32).abs() <= max;
        check(far(offset.x, scale.x) && far(offset.z, scale.z), "the height field is too large")?;
        let (offset, scale) = (offset.checked(max.into(), "offset")?, math::Vec3::new(scale.x, scale.y, scale.z));
        Self::new(HeightFieldShapeSettings::new(samples, offset, scale, sample_count, Vec::new(), Vec::new()).create()?)
    }

    /// Several shapes in one. With one child without position and rotation it is that shape.
    #[uniffi::constructor]
    pub fn compound(children: Vec<ChildShape>) -> Result<Self> {
        let mut settings = StaticCompoundShapeSettings::default();
        for ChildShape { shape, position, rotation } in children {
            let position = position.checked((*SIZES.end()).into(), "position")?;
            settings.base.add_shape(position, rotation.checked()?, shape.0.clone(), 0);
        }
        Self::new(settings.create()?)
    }

    /// A shape that is larger or smaller. Each axis of the scale is from 1e-3 to 1e3, and negative for a mirror. A sphere and
    /// a capsule need three equal numbers, a cylinder equal ones for X and Z.
    #[uniffi::constructor]
    pub fn scaled(shape: Arc<Shape>, scale: Vec3) -> Result<Self> {
        for scale in [scale.x, scale.y, scale.z] {
            check_range(scale.abs(), SCALES, "scale")?;
        }
        let scale = math::Vec3::new(scale.x, scale.y, scale.z);
        check(shape.0.is_valid_scale(scale), "the shape cannot have this scale")?;
        Self::new(ScaledShape::new(shape.0.clone(), scale)?)
    }

    /// A shape at another place, at most 1e5 m away on each axis.
    #[uniffi::constructor(default(rotation = None))]
    pub fn moved(shape: Arc<Shape>, position: Vec3, rotation: Option<Quat>) -> Result<Self> {
        let position = position.checked((*SIZES.end()).into(), "position")?;
        let rotation = rotation.map_or(Ok(math::Quat::identity()), Quat::checked)?;
        Self::new(RotatedTranslatedShape::new(position, rotation, shape.0.clone())?)
    }

    /// A shape with another center of mass, for example a car that does not roll over. The offset is from the old center.
    #[uniffi::constructor]
    pub fn offset_center_of_mass(shape: Arc<Shape>, offset: Vec3) -> Result<Self> {
        let offset = offset.checked((*SIZES.end()).into(), "offset")?;
        Self::new(OffsetCenterOfMassShape::new(shape.0.clone(), offset)?)
    }

    /// The shape as bytes, for [`Self::load`]. This is faster than to make a large mesh or hull again. The format can change
    /// with the version of this library.
    pub fn save(&self) -> Result<Vec<u8>> {
        let mut data = Vec::new();
        self.0.save_with_children(&mut data, &mut Default::default(), &mut Default::default())?;
        Ok([&MAGIC[..], &hash_bytes(&data, HASH_SEED).to_le_bytes(), &data].concat())
    }

    /// A shape from [`Self::save`]. Damaged bytes give an error. But this is no protection against bytes that somebody made
    /// on purpose: load only what you saved.
    #[uniffi::constructor]
    pub fn load(data: &[u8]) -> Result<Self> {
        let damaged = || invalid("this is not a saved shape of this version, or it is damaged");
        let (hash, mut data) = data.strip_prefix(MAGIC).and_then(<[u8]>::split_first_chunk).ok_or_else(damaged)?;
        check(hash_bytes(data, HASH_SEED) == u64::from_le_bytes(*hash), "the saved shape is damaged")?;
        let shape = physics::Shape::restore_with_children(
            &mut StreamIn::new(&mut data, &Factory::new()),
            &mut Default::default(),
            &mut Default::default(),
        );
        Self::new(shape.map_err(invalid)?.ok_or_else(damaged)?)
    }
}

#[test]
fn inertia_of_dynamic_bodies() {
    // The diagonal, XY and YX
    let test = |[x, y, z]: [f32; 3], xy, yx| {
        let mut inertia = math::Mat44::scale(math::Vec3::new(x, y, z));
        (inertia[(0, 1)], inertia[(1, 0)]) = (xy, yx);
        check_inertia(&inertia).is_ok()
    };
    assert!(test([1.0, 1.0, 1.0], 0.0, 0.0) && test([1.0, 1.1e-6, 1.0], 0.0, 0.0));
    assert!(!test([1.0, 9.0e-7, 1.0], 0.0, 0.0) && !test([1.0, 1.1e-6, 1.0], 1.0e-5, 1.0e-5));
    // Only rounding
    assert!(test([1.0, 2.1e-5, 1.0], 1.0e-7, 1.0e-7) && !test([1.0, 1.9e-5, 1.0], 1.0e-7, 1.0e-7));
    assert!(!test([1.0, 2.1e-5, 1.0], 1.0e-5, 1.0e-5));
    // The numbers of almost flat hulls: two or three moments are negative
    assert!(!test([1.0, -1.0, -1.0], 0.0, 0.0) && !test([-1.0, -1.0, -1.0], 0.0, 0.0));
    // A rod between X and Y: all numbers on the diagonal are large, but one moment is almost 0
    assert!(test([1.0, 1.0, 2.0], 0.99, 0.99) && !test([1.0, 1.0, 2.0], 0.99999, 0.99999));
    // Rounding is allowed, but not noise
    assert!(test([1.0, 1.0, 1.0], 0.5, 0.500_01) && !test([1.0, 1.0, 1.0], 0.5, 0.51));
    assert!(!test([f32::NAN, 1.0, 1.0], 0.0, 0.0));
}
