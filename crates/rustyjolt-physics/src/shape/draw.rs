// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `Shape::Draw`, `DrawGetSupportFunction` and `DrawGetSupportingFace`: the built in shapes are selected here, a
//! shape of the application has the methods of [`CustomShape`].

use crate::scale_helpers::is_inside_out;
use crate::*;
use rustyjolt_core::sync::{Mutex, MutexGuard};
use rustyjolt_core::{StaticArray, UnorderedMap};
use rustyjolt_debug::{
    CastShadow, CullMode, DebugRenderer, DrawMode, DrawSwitches, GeometryInstance, GeometryRef, RendererId,
};
use rustyjolt_geometry::{AABox, AddConvexRadius, Support};
use rustyjolt_math::{Color, Mat44, RMat44, RVec3, Vec3, square, std_max};
use std::sync::PoisonError;

/// How [`Shape::draw`] draws: the last arguments of `Shape::Draw` of C++, and its static switches.
#[derive(Clone, Copy, Debug)]
pub struct ShapeDrawSettings {
    /// The color, when the materials do not give one.
    pub color: Color,
    /// Take the debug colors of the materials.
    pub use_material_colors: bool,
    /// Only the edges.
    pub wireframe: bool,
    /// The static variables of C++.
    pub switches: DrawSwitches,
}

impl ShapeDrawSettings {
    pub(super) fn draw_mode(&self) -> DrawMode {
        if self.wireframe { DrawMode::Wireframe } else { DrawMode::Solid }
    }
}

pub(super) fn cull_mode(scale: Vec3) -> CullMode {
    if is_inside_out(scale) { CullMode::CullFrontFace } else { CullMode::CullBackFace }
}

/// The geometry that a shape keeps after it was drawn, for one renderer and one key of the switches. C++ keeps it for
/// the first renderer only.
pub(super) struct DrawCache<K, V>(Mutex<Kept<K, V>>);

/// The kept value and the number of calls to [`DrawCache::clear`].
type Kept<K, V> = (u64, Option<(RendererId, K, V)>);

impl<K, V> Default for DrawCache<K, V> {
    fn default() -> Self {
        Self(Mutex::new((0, None)))
    }
}

impl<K: Copy + PartialEq, V: Clone> DrawCache<K, V> {
    fn lock(&self) -> MutexGuard<'_, Kept<K, V>> {
        self.0.lock().unwrap_or_else(PoisonError::into_inner)
    }

    /// The kept value, else that of `make`. Code of the renderer runs in `make` and in the drop of a value, so both
    /// happen without the lock. A value that was made while the cache was cleared can be of old data, so it is not kept.
    /// C++ has no such protection, there a shape must not change while it is drawn.
    pub(super) fn get(&self, renderer: &dyn DebugRenderer, key: K, make: impl FnOnce() -> V) -> V {
        let id = renderer.base().id();
        let clears = {
            let kept = self.lock();
            if let Some((owner, old, value)) = &kept.1
                && *owner == id
                && *old == key
            {
                return value.clone();
            }
            kept.0
        };
        let value = make();
        let previous = {
            let mut kept = self.lock();
            if kept.0 == clears { kept.1.replace((id, key, value.clone())) } else { None }
        };
        drop(previous);
        value
    }

    pub(super) fn clear(&self) {
        let previous = {
            let mut kept = self.lock();
            kept.0 += 1;
            kept.1.take()
        };
        drop(previous);
    }

    /// A cache with the same value, as `Clone()` of C++ does for a height field.
    pub(super) fn copied(&self) -> Self {
        Self(Mutex::new(self.lock().clone()))
    }
}

/// C++ `Shape::GetWorldSpaceBounds`, written with the class as `TaperedCapsuleShape::Draw` does: that skips the
/// override of the shape in single precision.
#[cfg(not(feature = "double-precision"))]
fn world_space_bounds(shape: &impl CustomShape, com: RMat44, scale: Vec3) -> AABox {
    shape.get_local_bounds().scaled(scale).transformed(com)
}

/// In double precision the `DMat44` overload of C++ calls the override, so that it is not skipped.
#[cfg(feature = "double-precision")]
fn world_space_bounds(shape: &impl CustomShape, com: RMat44, scale: Vec3) -> AABox {
    let mut bounds = shape.get_world_space_bounds(com.get_rotation(), scale);
    bounds.translate_r(com.get_translation());
    bounds
}

/// `ConvexShape::DrawGetSupportFunction`: the support function without the convex radius, with the radius added again.
pub(super) fn convex_support_function(
    renderer: &dyn DebugRenderer,
    center_of_mass_transform: RMat44,
    support: ConvexSupport,
    color: Color,
    draw_support_direction: bool,
) {
    let add_convex = AddConvexRadius { object: support, radius: support.get_convex_radius() };
    let geometry = renderer.create_triangle_geometry_for_convex(&|direction| add_convex.get_support(direction));
    let instance = GeometryInstance {
        model_matrix: center_of_mass_transform,
        world_space_bounds: geometry.bounds.transformed_r(center_of_mass_transform),
        lod_scale_sq: geometry.bounds.get_extent().length_sq(),
        model_color: color,
        cull_mode: CullMode::CullBackFace,
        cast_shadow: CastShadow::On,
        draw_mode: DrawMode::Solid,
    };
    renderer.draw_geometry_with_bounds(&instance, &geometry);

    if draw_support_direction {
        // The support points of many directions, to see if they make sense
        for &v in Vec3::unit_sphere() {
            let direction = 0.05 * v;
            let position = add_convex.get_support(direction);
            let from = center_of_mass_transform * position;
            let to = center_of_mass_transform * (position + direction);
            renderer.draw_marker(from, Color::WHITE, 0.001);
            renderer.draw_arrow(from, to, Color::WHITE, 0.001);
        }
    }
}

/// `ConvexShape::DrawGetSupportingFace`: each face that `get_face` returns in a color of its own, with the directions
/// that give it.
pub(super) fn convex_supporting_face(
    renderer: &dyn DebugRenderer,
    center_of_mass_transform: RMat44,
    get_face: &dyn Fn(Vec3, &mut Face),
) {
    let mut faces: UnorderedMap<StaticArray<Vec3, 32>, Vec<Vec3>> = UnorderedMap::default();
    for &v in Vec3::unit_sphere() {
        let direction = 0.05 * v;
        let mut face = Face::default();
        get_face(direction, &mut face);
        if !face.is_empty() {
            debug_assert!(face.len() >= 2, "A supporting face is nothing or at least an edge");
            let key: StaticArray<Vec3, 32> = face.iter().copied().collect();
            faces.try_emplace(key, Vec::new()).0.push(direction);
        }
    }

    for (color_index, (key, directions)) in faces.iter().enumerate() {
        let color = Color::get_distinct_color(color_index);
        let mut face: Vec<Vec3> = key.iter().copied().collect();

        // Displaced a little bit to the front, so that it is easier to see
        let normal = if face.len() >= 3 {
            (face[2] - face[1]).cross(face[0] - face[1]).normalized_or(Vec3::zero())
        } else {
            Vec3::zero()
        };
        let displacement = 0.001 * normal;

        let mut com_local = Vec3::zero();
        for v in &mut face {
            *v = center_of_mass_transform.multiply_3x3(*v + displacement);
            com_local += *v;
        }
        let com: RVec3 = center_of_mass_transform.get_translation() + com_local / face.len() as f32;

        let transform = RMat44::translation(center_of_mass_transform.get_translation());
        renderer.draw_wire_polygon(transform, &face, color, if face.len() >= 3 { 0.001 } else { 0.0 });
        if face.len() >= 3 {
            renderer.draw_arrow(com, com + center_of_mass_transform.multiply_3x3(normal), color, 0.01);
        }
        for &v in directions {
            renderer.draw_arrow(com, com + center_of_mass_transform.multiply_3x3(-v), color, 0.001);
        }
    }
}

impl Shape {
    /// Draws the shape with its center of mass at a place. C++: `Draw`.
    pub fn draw(
        &self,
        renderer: &dyn DebugRenderer,
        center_of_mass_transform: RMat44,
        scale: Vec3,
        settings: &ShapeDrawSettings,
    ) {
        let com = center_of_mass_transform;
        let color = |shape: &Shape| {
            if settings.use_material_colors {
                shape.get_material(SubShapeID::default()).get_debug_color()
            } else {
                settings.color
            }
        };
        let (mode, shadow) = (settings.draw_mode(), CastShadow::On);
        match self {
            Self::Sphere(s) => {
                let matrix = com * Mat44::scale_uniform(s.get_radius() * scale.abs().get_x());
                renderer.draw_unit_sphere(matrix, color(self), shadow, mode);
            }
            Self::Box(_) => {
                let matrix = com * Mat44::scale(scale.abs());
                renderer.draw_box_transformed(matrix, &self.get_local_bounds(), color(self), shadow, mode);
            }
            Self::Capsule(s) => {
                let matrix = com * Mat44::scale_uniform(scale.abs().get_x());
                let (half_height, radius) = (s.get_half_height_of_cylinder(), s.get_radius());
                renderer.draw_capsule(matrix, half_height, radius, color(self), shadow, mode);
            }
            Self::Cylinder(s) => {
                let matrix = com * Mat44::scale(scale.abs());
                renderer.draw_cylinder(matrix, s.get_half_height(), s.get_radius(), color(self), shadow, mode);
            }
            Self::TaperedCapsule(s) => {
                let geometry: GeometryRef = s.draw_cache.get(renderer, (), || {
                    let mut buffer = SupportBuffer::default();
                    let support =
                        self.get_support_function(ESupportMode::IncludeConvexRadius, &mut buffer, Vec3::one());
                    let support = support.expect("a convex shape has a support function");
                    renderer.create_triangle_geometry_for_convex(&|direction| support.get_support(direction))
                });
                // A flip along the y axis stays, but the shape is not inside out
                let drawn_scale = if is_inside_out(scale) { scale.flip_sign::<-1, 1, 1>() } else { scale };
                let instance = GeometryInstance {
                    model_matrix: com * Mat44::scale(drawn_scale),
                    world_space_bounds: world_space_bounds(&**s, com, scale),
                    lod_scale_sq: square(std_max(s.get_top_radius(), s.get_bottom_radius())),
                    model_color: color(self),
                    cull_mode: CullMode::CullBackFace,
                    cast_shadow: shadow,
                    draw_mode: mode,
                };
                renderer.draw_geometry_with_bounds(&instance, &geometry);
            }
            Self::TaperedCylinder(s) => {
                let drawn_scale = if is_inside_out(scale) { scale.flip_sign::<-1, 1, 1>() } else { scale };
                let matrix = com * Mat44::scale(drawn_scale);
                let (top, bottom) = (s.top, s.bottom);
                let (top_radius, bottom_radius) = (s.get_top_radius(), s.get_bottom_radius());
                renderer.draw_tapered_cylinder(
                    matrix,
                    top,
                    bottom,
                    top_radius,
                    bottom_radius,
                    color(self),
                    shadow,
                    mode,
                );
            }
            Self::Triangle(s) => {
                let [mut v1, mut v2, v3] = s.get_vertices().map(|v| com * (scale * v));
                if is_inside_out(scale) {
                    std::mem::swap(&mut v1, &mut v2);
                }
                if settings.wireframe {
                    renderer.draw_wire_triangle(v1, v2, v3, color(self));
                } else {
                    renderer.draw_triangle([v1, v2, v3], color(self), CastShadow::Off);
                }
            }
            Self::Plane(s) => {
                let mut local = s.get_vertices();
                if is_inside_out(scale) {
                    local.swap(0, 3);
                    local.swap(1, 2);
                }
                let com = com.pre_scaled(scale);
                let [v0, v1, v2, v3] = local.map(|v| com * v);
                let color = color(self);
                if settings.wireframe {
                    renderer.draw_wire_triangle(v0, v1, v2, color);
                    renderer.draw_wire_triangle(v0, v2, v3, color);
                } else {
                    renderer.draw_triangle([v0, v1, v2], color, shadow);
                    renderer.draw_triangle([v0, v2, v3], color, shadow);
                }
            }
            Self::Empty(_) => {
                renderer.draw_marker(com.get_translation(), settings.color, scale.get_x().abs() * 0.1);
            }
            Self::ConvexHull(s) => s.draw(renderer, com, scale, settings, color(self)),
            Self::Mesh(s) => s.draw(renderer, com, scale, settings),
            Self::HeightField(s) => s.draw(renderer, com, scale, settings),
            Self::StaticCompound(s) => draw_sub_shapes(s.get_sub_shapes(), renderer, com, scale, settings),
            Self::MutableCompound(s) => draw_sub_shapes(&s.get_sub_shapes(), renderer, com, scale, settings),
            Self::Scaled(s) => s.get_inner_shape().draw(renderer, com, scale * s.get_scale(), settings),
            Self::RotatedTranslated(s) => {
                let com = com * Mat44::rotation(s.get_rotation());
                s.get_inner_shape().draw(renderer, com, s.transform_scale(scale), settings);
            }
            Self::OffsetCenterOfMass(s) => {
                let com = com.pre_translated(-scale * s.get_offset());
                s.get_inner_shape().draw(renderer, com, scale, settings);
            }
            Self::Custom(s) => s.draw(renderer, com, scale, settings),
            // C++ uses neither the scale nor the switches
            Self::SoftBody(s) => s.draw(renderer, com, settings.color),
        }
    }

    /// Draws the support function of convex shapes with the convex radius added again, to show the errors of this.
    /// C++: `DrawGetSupportFunction`.
    pub fn draw_get_support_function(
        &self,
        renderer: &dyn DebugRenderer,
        center_of_mass_transform: RMat44,
        scale: Vec3,
        color: Color,
        draw_support_direction: bool,
    ) {
        let com = center_of_mass_transform;
        let inner = |shape: &Shape, com, scale| {
            shape.draw_get_support_function(renderer, com, scale, color, draw_support_direction);
        };
        let sub_shapes = |sub_shapes: &[SubShape]| {
            for s in sub_shapes {
                let com = com * s.get_local_transform_no_scale(scale);
                inner(s.get_shape(), com, s.transform_scale(scale));
            }
        };
        match self {
            Self::StaticCompound(s) => sub_shapes(s.get_sub_shapes()),
            Self::MutableCompound(s) => sub_shapes(&s.get_sub_shapes()),
            Self::Scaled(s) => inner(s.get_inner_shape(), com, scale * s.get_scale()),
            Self::RotatedTranslated(s) => {
                inner(s.get_inner_shape(), com * Mat44::rotation(s.get_rotation()), s.transform_scale(scale));
            }
            Self::OffsetCenterOfMass(s) => {
                inner(s.get_inner_shape(), com.pre_translated(-scale * s.get_offset()), scale);
            }
            Self::Custom(s) => s.draw_get_support_function(renderer, com, scale, color, draw_support_direction),
            _ if self.get_type() == EShapeType::Convex => {
                let mut buffer = SupportBuffer::default();
                if let Some(support) = self.get_support_function(ESupportMode::ExcludeConvexRadius, &mut buffer, scale)
                {
                    convex_support_function(renderer, com, support, color, draw_support_direction);
                }
            }
            _ => {}
        }
    }

    /// Draws the faces that the supporting face function of convex shapes returns. C++: `DrawGetSupportingFace`.
    pub fn draw_get_supporting_face(
        &self,
        renderer: &dyn DebugRenderer,
        center_of_mass_transform: RMat44,
        scale: Vec3,
    ) {
        let com = center_of_mass_transform;
        let sub_shapes = |sub_shapes: &[SubShape]| {
            for s in sub_shapes {
                let com = com * s.get_local_transform_no_scale(scale);
                s.get_shape().draw_get_supporting_face(renderer, com, s.transform_scale(scale));
            }
        };
        match self {
            Self::StaticCompound(s) => sub_shapes(s.get_sub_shapes()),
            Self::MutableCompound(s) => sub_shapes(&s.get_sub_shapes()),
            Self::Scaled(s) => s.get_inner_shape().draw_get_supporting_face(renderer, com, scale * s.get_scale()),
            Self::RotatedTranslated(s) => {
                let com = com * Mat44::rotation(s.get_rotation());
                s.get_inner_shape().draw_get_supporting_face(renderer, com, s.transform_scale(scale));
            }
            Self::OffsetCenterOfMass(s) => {
                let com = com.pre_translated(-scale * s.get_offset());
                s.get_inner_shape().draw_get_supporting_face(renderer, com, scale);
            }
            Self::Custom(s) => s.draw_get_supporting_face(renderer, com, scale),
            _ if self.get_type() == EShapeType::Convex => {
                convex_supporting_face(renderer, com, &|direction, face| {
                    self.get_supporting_face(SubShapeID::default(), direction, scale, Mat44::identity(), face);
                });
            }
            _ => {}
        }
    }
}

fn draw_sub_shapes(
    sub_shapes: &[SubShape],
    renderer: &dyn DebugRenderer,
    center_of_mass_transform: RMat44,
    scale: Vec3,
    settings: &ShapeDrawSettings,
) {
    for s in sub_shapes {
        let com = center_of_mass_transform * s.get_local_transform_no_scale(scale);
        s.get_shape().draw(renderer, com, s.transform_scale(scale), settings);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rustyjolt_debug::DebugRendererRecorder;

    /// As `HeightFieldShape::set_heights` of another thread while the batches are made.
    #[test]
    fn a_value_from_before_a_clear_is_not_kept() {
        let (cache, renderer) = (DrawCache::<bool, u32>::default(), DebugRendererRecorder::new());
        let first = cache.get(&renderer, true, || {
            cache.clear();
            1
        });
        assert_eq!(first, 1);
        assert_eq!(cache.get(&renderer, true, || 2), 2);
        assert_eq!(cache.get(&renderer, true, || 3), 2);
    }
}
