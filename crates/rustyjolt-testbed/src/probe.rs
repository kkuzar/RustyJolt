// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT
//! The mouse probe: a query from the camera forwards, and what it finds.

use crate::menu::{check, choice, float, int};
use rustyjolt_debug::DebugRenderer;
use rustyjolt_geometry::{AABox, OrientedBox};
use rustyjolt_math::{Color, Float3, JPH_PI, Mat44, Quat, RMat44, RVec3, Vec3};
use rustyjolt_physics::*;
use rustyjolt_samples::layers::{MOVING, broad_phase_layers};
use rustyjolt_samples::shape_creator::create_torus_mesh;
use rustyjolt_samples::{Error, Runner, Setting};
use std::sync::Arc;

const MODES: [&str; 16] = [
    "Pick",
    "Ray",
    "RayCollector",
    "CollidePoint",
    "CollideShape",
    "CollideShapeEdgRem",
    "CastShape",
    "CollideSoftBody",
    "TransfShape",
    "GetTriangles",
    "BP Ray",
    "BP Box",
    "BP Sphere",
    "BP Point",
    "BP OBox",
    "BP Cast Box",
];

const SHAPES: [&str; 12] = [
    "Sphere",
    "Box",
    "ConvexHull",
    "Capsule",
    "TaperedCapsule",
    "Cylinder",
    "Triangle",
    "RotatedTranslated",
    "StaticCompound",
    "StaticCompound2",
    "MutableCompound",
    "Mesh",
];

/// The length of the probe.
pub(crate) const PROBE_LENGTH: f32 = 40.0;

/// The first body of a probe.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Hit {
    pub(crate) body_id: BodyID,
    /// The part of the length.
    pub(crate) fraction: f32,
    pub(crate) position: RVec3,
}

/// The menu "Mouse Probe". The numbers of a choice are the indices of its names.
pub(crate) struct Probe {
    mode: usize,
    shape: usize,
    scale_shape: bool,
    scale: [f32; 3],
    back_face_mode_triangles: usize,
    back_face_mode_convex: usize,
    active_edge_mode: usize,
    collect_faces_mode: usize,
    max_separation_distance: f32,
    extra_convex_radius: f32,
    treat_convex_as_solid: bool,
    return_deepest_point: bool,
    use_shrunken_shape_and_convex_radius: bool,
    draw_supporting_face: bool,
    max_hits: i32,
    closest_hit_per_body: bool,
}

impl Default for Probe {
    fn default() -> Self {
        Self {
            mode: 0,
            shape: 0,
            scale_shape: false,
            scale: [1.0; 3],
            back_face_mode_triangles: 1,
            back_face_mode_convex: 1,
            active_edge_mode: 0,
            collect_faces_mode: 1,
            max_separation_distance: 0.0,
            extra_convex_radius: 0.0,
            treat_convex_as_solid: true,
            return_deepest_point: true,
            use_shrunken_shape_and_convex_radius: false,
            draw_supporting_face: false,
            max_hits: 10,
            closest_hit_per_body: false,
        }
    }
}

impl Probe {
    pub(crate) fn settings(&mut self) -> Vec<Setting<'_>> {
        let [x, y, z] = &mut self.scale;
        vec![
            choice("Mode", &mut self.mode, &MODES),
            choice("Shape", &mut self.shape, &SHAPES),
            check("Scale Shape", &mut self.scale_shape),
            float("Scale X", x, -5.0, 5.0, 0.1),
            float("Scale Y", y, -5.0, 5.0, 0.1),
            float("Scale Z", z, -5.0, 5.0, 0.1),
            choice("Back Face Cull Triangles", &mut self.back_face_mode_triangles, &["On", "Off"]),
            choice("Back Face Cull Convex", &mut self.back_face_mode_convex, &["On", "Off"]),
            choice("Active Edge Mode", &mut self.active_edge_mode, &["Only Active", "All"]),
            choice("Collect Faces Mode", &mut self.collect_faces_mode, &["Collect Faces", "No Faces"]),
            float("Max Separation Distance", &mut self.max_separation_distance, 0.0, 5.0, 0.1),
            float("Extra Convex Radius", &mut self.extra_convex_radius, 0.0, 5.0, 0.1),
            check("Treat Convex As Solid", &mut self.treat_convex_as_solid),
            check("Return Deepest Point", &mut self.return_deepest_point),
            check("Shrunken Shape + Convex Radius", &mut self.use_shrunken_shape_and_convex_radius),
            check("Draw Supporting Face", &mut self.draw_supporting_face),
            int("Max Hits", &mut self.max_hits, 0, 10),
            check("Closest Hit Per Body", &mut self.closest_hit_per_body),
        ]
    }

    /// C++: `CreateProbeShape`.
    fn create_shape(&self) -> Result<Shape, Error> {
        let half_extent = Vec3::new(0.1, 0.2, 0.3);
        let turned = |axis, angle| Quat::rotation(axis, angle * JPH_PI);
        let (x, y, z) = (Vec3::axis_x(), Vec3::axis_y(), Vec3::axis_z());
        let hull = |points: [[f32; 3]; 3]| {
            let points = [[0.0; 3]].into_iter().chain(points).map(|[x, y, z]| Vec3::new(x, y, z)).collect();
            ConvexHullShapeSettings::new(points, 0.01, None).create()
        };
        let two_hulls = |compound: &mut CompoundShapeSettings| {
            let convex = hull([[-0.2, 0.0, 0.4], [0.0, 0.2, 0.0], [0.2, 0.0, 0.4]])?;
            compound.add_shape(Vec3::new(-0.5, 0.0, 0.0), Quat::identity(), convex.clone(), 0);
            compound.add_shape(Vec3::new(0.5, 0.0, 0.0), turned(x, 0.5), convex, 0);
            Ok::<_, Error>(())
        };
        let shape = match SHAPES[self.shape] {
            "Sphere" => SphereShape::new(0.2, None)?.into(),
            "Box" => BoxShape::new(half_extent, DEFAULT_CONVEX_RADIUS, None)?.into(),
            "ConvexHull" => hull([[0.2, 0.0, 0.4], [0.4, 0.0, 0.0], [0.2, -0.2, 1.0]])?,
            "Capsule" => CapsuleShape::new(0.2, 0.1, None)?.into(),
            "TaperedCapsule" => TaperedCapsuleShapeSettings::new(0.2, 0.1, 0.2, None).create()?,
            "Cylinder" => CylinderShape::new(0.2, 0.1, DEFAULT_CONVEX_RADIUS, None)?.into(),
            "Triangle" => {
                let (v1, v2) = (Vec3::new(0.1, 0.9, 0.3), Vec3::new(-0.9, -0.5, 0.2));
                TriangleShape::new(v1, v2, Vec3::new(0.7, -0.3, -0.1), 0.0, None)?.into()
            }
            "RotatedTranslated" => {
                let inner = BoxShape::new(half_extent, DEFAULT_CONVEX_RADIUS, None)?.into();
                RotatedTranslatedShape::new(half_extent, turned(y, 0.25), inner)?.into()
            }
            "StaticCompound" => {
                let mut compound = StaticCompoundShapeSettings::default();
                two_hulls(&mut compound.base)?;
                compound.create()?
            }
            "StaticCompound2" => {
                let mut inner = StaticCompoundShapeSettings::default();
                let long_box = BoxShape::new(Vec3::new(0.5, 0.15, 0.1), DEFAULT_CONVEX_RADIUS, None)?;
                let cylinder = CylinderShape::new(0.5, 0.1, DEFAULT_CONVEX_RADIUS, None)?;
                let capsule = TaperedCapsuleShapeSettings::new(0.5, 0.15, 0.1, None).create()?;
                inner.base.add_shape(0.5 * y, turned(z, 0.5), Shape::from(long_box), 0);
                inner.base.add_shape(0.5 * x, turned(z, 0.5), Shape::from(cylinder), 0);
                inner.base.add_shape(0.5 * z, turned(x, 0.5), capsule, 0);
                let inner = inner.create()?;
                let mut compound = StaticCompoundShapeSettings::default();
                compound.base.add_shape(Vec3::zero(), turned(x, -0.25) * turned(z, 0.25), inner.clone(), 0);
                compound.base.add_shape(-0.4 * y, turned(x, 0.25) * turned(z, -0.75), inner, 0);
                compound.create()?
            }
            "MutableCompound" => {
                let mut compound = MutableCompoundShapeSettings::default();
                two_hulls(&mut compound.base)?;
                compound.create()?
            }
            // As in C++, a debug build stops when it meets a mesh, a height field, a plane or a soft body
            "Mesh" => create_torus_mesh(2.0, 0.25, 16, 16)?,
            name => unreachable!("{name}"),
        };
        let [x, y, z] = self.scale;
        let scale = if self.scale_shape { shape.make_scale_valid(Vec3::new(x, y, z)) } else { Vec3::one() };
        Ok(if scale == Vec3::one() { shape } else { ScaledShape::new(shape, scale)?.into() })
    }

    /// Runs a query with the collector for "Max Hits" and "Closest Hit Per Body".
    fn hits<R: CollisionResult + Clone, T: CollisionCollectorTraits>(
        &self,
        query: impl FnOnce(&mut dyn CollisionCollector<R, T>),
    ) -> Vec<R> {
        match self.max_hits {
            0 => {
                let mut collector = AnyHitCollisionCollector::default();
                query(&mut collector);
                collector.hit.into_iter().collect()
            }
            1 => {
                let mut collector = ClosestHitCollisionCollector::default();
                query(&mut collector);
                collector.hit.into_iter().collect()
            }
            max_hits => {
                let mut hits = if self.closest_hit_per_body {
                    let mut collector = ClosestHitPerBodyCollisionCollector::default();
                    query(&mut collector);
                    collector.sort();
                    collector.hits
                } else {
                    all_hits(query)
                };
                hits.truncate(max_hits as usize);
                hits
            }
        }
    }

    /// Draws what the camera points at. Some modes also give the first body. C++: `CastProbe`.
    pub(crate) fn cast(&self, runner: &Runner) -> Result<Option<Hit>, Error> {
        let (system, renderer) = (&*runner.context().system, &*runner.context().renderer);
        let camera = runner.world_camera();
        let (start, direction) = (camera.pos, PROBE_LENGTH * camera.forward);
        // As in C++ not the best value: it is not zero and not the start, so that errors would be visible
        let base_offset = start + 0.5 * direction;
        let draw = Draw { system, renderer, end: start + direction, base_offset };
        let (narrow, broad) = (system.get_narrow_phase_query(), system.get_broad_phase_query());
        let filter = ShapeFilterArg::default();

        let ray = RRayCast { origin: start, direction };
        let [x, y, z] = self.scale;
        let scale = Vec3::new(x, y, z);
        let box_at = |center: RVec3, half_extent: Vec3| {
            let mut bounds = AABox::new(-half_extent, half_extent);
            bounds.translate_r(center);
            bounds
        };
        let hit_color = |is_hit| if is_hit { Color::GREEN } else { Color::RED };
        let base = CollideSettingsBase {
            active_edge_mode: [EActiveEdgeMode::CollideOnlyWithActive, EActiveEdgeMode::CollideWithAll]
                [self.active_edge_mode],
            collect_faces_mode: [ECollectFacesMode::CollectFaces, ECollectFacesMode::NoFaces][self.collect_faces_mode],
            ..Default::default()
        };
        let back_faces = [EBackFaceMode::IgnoreBackFaces, EBackFaceMode::CollideWithBackFaces];
        let back_face_mode_triangles = back_faces[self.back_face_mode_triangles];
        let back_face_mode_convex = back_faces[self.back_face_mode_convex];
        let rotation = Mat44::rotation_x(0.1 * JPH_PI) * Mat44::rotation_y(0.2 * JPH_PI);

        let ray_hit = |hit: &RayCastResult| Hit {
            body_id: hit.body_id,
            fraction: hit.fraction,
            position: ray.get_point_on_ray(hit.fraction),
        };
        let mut first = None;

        match MODES[self.mode] {
            "Pick" => {
                let layer = SpecifiedBroadPhaseLayerFilter(broad_phase_layers::MOVING);
                let hit = narrow.cast_ray(&ray, 1.0 + f32::EPSILON, &layer, &SpecifiedObjectLayerFilter(MOVING), &());
                first = hit.as_ref().map(ray_hit);
                match &first {
                    Some(hit) => renderer.draw_marker(hit.position, Color::YELLOW, 0.1),
                    None => renderer.draw_marker(start + 0.1 * camera.forward, Color::RED, 0.001),
                }
            }
            "Ray" => match narrow.cast_ray(&ray, 1.0 + f32::EPSILON, &(), &(), &()) {
                Some(hit) => {
                    let position = ray.get_point_on_ray(hit.fraction);
                    first = Some(ray_hit(&hit));
                    draw.body(hit.body_id, |_, color| renderer.draw_line(start, position, color));
                    renderer.draw_line(position, draw.end, Color::RED);
                    draw.ray_hit(&hit, position, self.draw_supporting_face);
                }
                None => renderer.draw_marker(draw.end, Color::RED, 0.1),
            },
            "RayCollector" => {
                let treat_convex_as_solid = self.treat_convex_as_solid;
                let settings =
                    RayCastSettings { back_face_mode_triangles, back_face_mode_convex, treat_convex_as_solid };
                let hits = self.hits(|hits| narrow.cast_ray_all(&ray, &settings, hits, &(), &(), &(), filter));
                first = hits.first().map(ray_hit);
                draw.path(start, direction, hits.iter().map(|hit| hit.fraction), |_, _| ());
                for hit in &hits {
                    draw.ray_hit(hit, ray.get_point_on_ray(hit.fraction), self.draw_supporting_face);
                }
                if hits.is_empty() {
                    renderer.draw_marker(draw.end, Color::RED, 0.1);
                }
            }
            "CollidePoint" => {
                let point = start + 0.1 * direction;
                let mut hits = AllHitCollisionCollector::<CollidePointResult, _>::default();
                narrow.collide_point(point, &mut hits, &(), &(), &(), filter);
                hits.hits.iter().for_each(|hit| draw.bounds(hit.body_id));
                renderer.draw_marker(point, hit_color(hits.had_hit()), 0.1);
            }
            mode @ ("CollideShape" | "CollideShapeEdgRem") => {
                let shape = self.create_shape()?;
                let transform = RMat44::translation(start + 5.0 * camera.forward)
                    * (rotation * Mat44::translation(shape.get_center_of_mass()));
                let settings = CollideShapeSettings {
                    base,
                    max_separation_distance: self.max_separation_distance,
                    back_face_mode: back_face_mode_triangles,
                    ..Default::default()
                };
                let collide = if mode == "CollideShape" {
                    NarrowPhaseQuery::collide_shape
                } else {
                    NarrowPhaseQuery::collide_shape_with_internal_edge_removal
                };
                let one = Vec3::one();
                let hits = self.hits(|hits| {
                    collide(&narrow, &shape, one, transform, &settings, base_offset, hits, &(), &(), &(), filter)
                });
                for hit in &hits {
                    let (position1, position2) =
                        (base_offset + hit.contact_point_on1, base_offset + hit.contact_point_on2);
                    renderer.draw_marker(position1, Color::GREEN, 0.1);
                    renderer.draw_marker(position2, Color::RED, 0.1);
                    let length = hit.penetration_axis.length();
                    if length > 0.0 {
                        let axis = hit.penetration_axis / length;
                        let depth = hit.penetration_depth * axis;
                        renderer.draw_arrow(position2, position2 + depth, Color::YELLOW, 0.01);
                        // The normal, which points to the shape of the probe
                        renderer.draw_arrow(position2, position2 - axis, Color::ORANGE, 0.01);
                    }
                    draw.contact(hit, position2);
                }
                let color = if hits.is_empty() { Color::GREY } else { Color::GREEN };
                draw.shape(&shape, transform, color);
            }
            "CastShape" => {
                let shape = self.create_shape()?;
                let transform = RMat44::translation(start) * rotation;
                let cast = RShapeCast::from_world_transform(&shape, Vec3::one(), transform, direction);
                let settings = ShapeCastSettings {
                    base,
                    extra_convex_radius: self.extra_convex_radius,
                    back_face_mode_triangles,
                    back_face_mode_convex,
                    use_shrunken_shape_and_convex_radius: self.use_shrunken_shape_and_convex_radius,
                    return_deepest_point: self.return_deepest_point,
                    ..Default::default()
                };
                let hits =
                    self.hits(|hits| narrow.cast_shape(&cast, &settings, base_offset, hits, &(), &(), &(), filter));
                first = hits.first().map(|hit| Hit {
                    body_id: hit.base.body_id2,
                    fraction: hit.fraction,
                    position: cast.get_point_on_ray(hit.fraction),
                });
                let shape_at = |fraction: f32| cast.center_of_mass_start.post_translated(fraction * direction);
                // The points are of the center of mass, only the line begins at the camera
                let mut from = start;
                for (i, hit) in hits.iter().enumerate() {
                    let position = cast.get_point_on_ray(hit.fraction);
                    renderer.draw_line(from, position, PATH[i % 2]);
                    from = position;
                    let normal = hit.base.penetration_axis.normalized();
                    draw.body(hit.base.body_id2, |_, color| {
                        draw.shape(&shape, shape_at(hit.fraction), color);
                        // It points to the shape of the probe
                        draw.normal(base_offset + hit.base.contact_point_on2, -normal, color);
                    });
                    renderer.draw_marker(base_offset + hit.base.contact_point_on1, Color::GREEN, 0.1);
                    draw.contact(&hit.base, position);
                }
                renderer.draw_line(from, draw.end, Color::RED);
                if hits.is_empty() {
                    draw.shape(&shape, shape_at(1.0), Color::RED);
                }
            }
            "CollideSoftBody" => draw.collide_soft_body(start, 0.2 * direction)?,
            "TransfShape" => {
                let bounds = box_at(start + 0.2 * direction, 0.5 * scale);
                let shapes = collect_shapes(&narrow, &bounds);
                for ts in &shapes {
                    let transform = ts.get_center_of_mass_transform().pre_scaled(ts.get_shape_scale());
                    if let Some(shape) = &ts.shape {
                        renderer.draw_wire_box_transformed(transform, &shape.get_local_bounds(), Color::YELLOW);
                    }
                }
                renderer.draw_wire_box(&bounds, hit_color(!shapes.is_empty()));
            }
            "GetTriangles" => {
                let bounds = box_at(start + 0.2 * direction, 2.0 * scale);
                let mut is_hit = false;
                for ts in collect_shapes(&narrow, &bounds) {
                    const MAX: usize = Shape::GET_TRIANGLES_MIN_TRIANGLES_REQUESTED;
                    let mut vertices = [Float3::default(); 3 * MAX];
                    let mut materials: [_; MAX] = std::array::from_fn(|_| default_physics_material().clone());
                    let mut triangles = ts.get_triangles_start(&bounds, base_offset);
                    loop {
                        let count = triangles.get_triangles_next(MAX, &mut vertices, Some(&mut materials));
                        if count == 0 {
                            break;
                        }
                        is_hit = true;
                        for (triangle, material) in vertices.chunks(3).zip(&materials).take(count) {
                            let v = [0, 1, 2].map(|i| Vec3::from(triangle[i]));
                            let [v1, v2, v3] = v.map(|v| base_offset + v);
                            renderer.draw_wire_triangle(v1, v2, v3, material.get_debug_color());
                            let center = base_offset + (v[0] + v[1] + v[2]) / 3.0;
                            let normal = (v[1] - v[0]).cross(v[2] - v[0]).normalized();
                            renderer.draw_arrow(center, center + normal, Color::GREEN, 0.01);
                        }
                    }
                }
                renderer.draw_wire_box(&bounds, hit_color(is_hit));
            }
            "BP Ray" => {
                let hits: Vec<BroadPhaseCastResult> = all_hits(|hits| broad.cast_ray(&ray.into(), hits, &(), &()));
                draw.path(start, direction, hits.iter().map(|hit| hit.fraction), |position, color| {
                    renderer.draw_marker(position, color, 0.1);
                });
                hits.iter().for_each(|hit| draw.bounds(hit.body_id));
                if hits.is_empty() {
                    renderer.draw_marker(draw.end, Color::RED, 0.1);
                }
            }
            "BP Box" => {
                let bounds = box_at(start + 0.2 * direction, 2.0 * scale);
                let is_hit = draw.bodies(|hits| broad.collide_aabox(&bounds, hits, &(), &()));
                renderer.draw_wire_box(&bounds, hit_color(is_hit));
            }
            "BP Sphere" => {
                let (center, radius) = (Vec3::from(start + 0.2 * direction), 2.0 * scale.length());
                let is_hit = draw.bodies(|hits| broad.collide_sphere(center, radius, hits, &(), &()));
                renderer.draw_wire_sphere(center.into(), radius, hit_color(is_hit), 3);
            }
            "BP Point" => {
                let point = Vec3::from(start + 0.1 * direction);
                let is_hit = draw.bodies(|hits| broad.collide_point(point, hits, &(), &()));
                renderer.draw_marker(point.into(), hit_color(is_hit), 0.1);
            }
            "BP OBox" => {
                let rotation =
                    Quat::rotation(Vec3::axis_z(), 0.2 * JPH_PI) * Quat::rotation(Vec3::axis_x(), 0.1 * JPH_PI);
                let orientation = Mat44::rotation_translation(rotation, Vec3::from(start + 0.2 * direction));
                let bounds = OrientedBox { orientation, half_extents: 2.0 * scale };
                let is_hit = draw.bodies(|hits| broad.collide_oriented_box(&bounds, hits, &(), &()));
                renderer.draw_wire_oriented_box(&bounds, hit_color(is_hit));
            }
            "BP Cast Box" => {
                let cast = AABoxCast { box_: box_at(start, 2.0 * scale), direction };
                let hits: Vec<BroadPhaseCastResult> = all_hits(|hits| broad.cast_aabox(&cast, hits, &(), &()));
                let draw_box = |position, color| {
                    let bounds = AABox::new(-2.0 * scale, 2.0 * scale);
                    renderer.draw_wire_box_transformed(RMat44::translation(position), &bounds, color);
                };
                draw.path(start, direction, hits.iter().map(|hit| hit.fraction), draw_box);
                hits.iter().for_each(|hit| draw.bounds(hit.body_id));
                if hits.is_empty() {
                    draw_box(draw.end, Color::RED);
                }
            }
            name => unreachable!("{name}"),
        }
        Ok(first)
    }
}

fn all_hits<R: CollisionResult + Clone, T: CollisionCollectorTraits>(
    query: impl FnOnce(&mut dyn CollisionCollector<R, T>),
) -> Vec<R> {
    let mut collector = AllHitCollisionCollector::default();
    query(&mut collector);
    collector.sort();
    collector.hits
}

fn collect_shapes(query: &NarrowPhaseQuery, bounds: &AABox) -> Vec<TransformedShape> {
    let mut shapes = AllHitCollisionCollector::default();
    query.collect_transformed_shapes(bounds, &mut shapes, &(), &(), &(), ShapeFilterArg::default());
    shapes.hits
}

/// The colors of the parts of a line, in turn.
const PATH: [Color; 2] = [Color::WHITE, Color::GREY];

/// Draws the results of a probe.
struct Draw<'a> {
    system: &'a PhysicsSystem,
    renderer: &'a dyn DebugRenderer,
    /// The end of the probe.
    end: RVec3,
    base_offset: RVec3,
}

impl Draw<'_> {
    /// Calls `f` with a body and its color.
    fn body(&self, id: BodyID, f: impl FnOnce(BodyRef, Color)) {
        if let Some(lock) = self.system.get_body_lock_interface().read(id) {
            f(lock.body(), if lock.body().is_dynamic() { Color::YELLOW } else { Color::ORANGE });
        }
    }

    fn bounds(&self, id: BodyID) {
        self.body(id, |body, color| {
            let (transform, bounds) = (body.get_center_of_mass_transform(), body.get_shape().get_local_bounds());
            self.renderer.draw_wire_box_transformed(transform, &bounds, color);
        });
    }

    /// Draws the bodies that a query finds, and says if there are any.
    fn bodies(&self, query: impl FnOnce(&mut CollideShapeBodyCollector)) -> bool {
        let mut hits = AllHitCollisionCollector::default();
        query(&mut hits);
        hits.hits.iter().for_each(|id| self.bounds(*id));
        !hits.hits.is_empty()
    }

    /// Draws the probe from hit to hit, with `mark` at each, and then to its end.
    fn path(&self, start: RVec3, direction: Vec3, fractions: impl Iterator<Item = f32>, mark: impl Fn(RVec3, Color)) {
        let mut from = start;
        for (i, fraction) in fractions.enumerate() {
            let (to, color) = (start + fraction * direction, PATH[i % 2]);
            self.renderer.draw_line(from, to, color);
            mark(to, color);
            from = to;
        }
        self.renderer.draw_line(from, self.end, Color::RED);
    }

    fn text(&self, position: RVec3, text: &str) {
        self.renderer.draw_text_3d(position, text, Color::WHITE, 0.5);
    }

    fn polygon(&self, face: &[Vec3], color: Color) {
        self.renderer.draw_wire_polygon(RMat44::translation(self.base_offset), face, color, 0.01);
    }

    fn shape(&self, shape: &Shape, transform: RMat44, color: Color) {
        let settings =
            ShapeDrawSettings { color, use_material_colors: false, wireframe: false, switches: Default::default() };
        shape.draw(self.renderer, transform, Vec3::one(), &settings);
    }

    /// A normal, and a cross at its start.
    fn normal(&self, position: RVec3, normal: Vec3, color: Color) {
        self.renderer.draw_arrow(position, position + normal, color, 0.01);
        let perpendicular = normal.get_normalized_perpendicular();
        for axis in [perpendicular, normal.cross(perpendicular)] {
            self.renderer.draw_line(position - 0.1 * axis, position + 0.1 * axis, color);
        }
    }

    fn ray_hit(&self, hit: &RayCastResult, position: RVec3, draw_supporting_face: bool) {
        self.body(hit.body_id, |body, color| {
            self.text(position, body.get_shape().get_material(hit.sub_shape_id2).get_debug_name());
            let normal = body.get_world_space_surface_normal(hit.sub_shape_id2, position);
            self.normal(position, normal, color);
            if draw_supporting_face {
                let mut face = Face::default();
                let shape = body.get_transformed_shape();
                shape.get_supporting_face(hit.sub_shape_id2, -normal, self.base_offset, &mut face);
                self.polygon(&face, Color::WHITE);
            }
        });
    }

    /// The material and the faces of a contact.
    fn contact(&self, hit: &CollideShapeResult, position: RVec3) {
        self.body(hit.body_id2, |body, _| {
            let material = body.get_shape().get_material(hit.sub_shape_id2);
            self.text(position, &format!("{}, pen={:.3}", material.get_debug_name(), hit.penetration_depth));
        });
        self.polygon(&hit.shape1_face, Color::YELLOW);
        self.polygon(&hit.shape2_face, Color::RED);
    }

    /// Collides a vertex of a soft body. `position` is relative to `start`.
    fn collide_soft_body(&self, start: RVec3, position: Vec3) -> Result<(), Error> {
        const MAX_DISTANCE: f32 = 10.0;
        let mut vertex = CollideSoftBodyVertex {
            position,
            inv_mass: 1.0,
            collision_plane: Default::default(),
            largest_penetration: -f32::MAX,
            colliding_shape_index: -1,
        };
        let point = start + position;
        let bounds = AABox::from_center_and_radius(point.into(), MAX_DISTANCE);
        let (mut closest_point, mut closest_penetration) = (position, 0.0);
        for (i, ts) in collect_shapes(&self.system.get_narrow_phase_query(), &bounds).iter().enumerate() {
            let Some(shape) = &ts.shape else { continue };
            let transform = ts.get_center_of_mass_transform().post_translated(-start).to_mat44();
            let (scale, index) = (ts.get_shape_scale(), i as i32);
            shape.collide_soft_body_vertices(transform, scale, std::slice::from_mut(&mut vertex), index);
            if vertex.colliding_shape_index == index {
                // The vertex has only a plane. A tiny sphere finds the point
                let sphere = SphereShape::new(1.0e-6, None)?.into();
                let max_separation_distance = 3.0_f32.sqrt() * MAX_DISTANCE;
                let settings = CollideShapeSettings { max_separation_distance, ..Default::default() };
                let mut closest = ClosestHitCollisionCollector::default();
                let (transform, filter) = (RMat44::translation(point), ShapeFilterArg::default());
                ts.collide_shape(&sphere, Vec3::one(), transform, &settings, start, &mut closest, filter);
                if let Some(hit) = closest.hit {
                    (closest_point, closest_penetration) = (hit.contact_point_on2, hit.penetration_depth);
                }
            }
        }
        self.renderer.draw_marker(point, Color::YELLOW, 0.1);
        self.renderer.draw_marker(start + closest_point, Color::RED, 0.1);
        if vertex.colliding_shape_index != -1 {
            let (plane, penetration) = (vertex.collision_plane, vertex.largest_penetration);
            let position = point - plane.get_normal() * plane.signed_distance(position);
            self.renderer.draw_plane(position, plane.get_normal(), Color::GREEN, 2.0);
            let mut text = format!("Pen {penetration:.6}");
            if (closest_penetration - penetration).abs() > 0.001 {
                text += &format!(" (exp {closest_penetration:.6})");
            }
            self.text(position, &text);
        }
        Ok(())
    }
}

/// The menu "Shoot Object".
pub(crate) struct Shot {
    velocity: f32,
    shape: usize,
    motion_quality: usize,
    friction: f32,
    restitution: f32,
    scale_shape: bool,
    scale: [f32; 3],
}

impl Default for Shot {
    fn default() -> Self {
        Self {
            velocity: 20.0,
            shape: 0,
            motion_quality: 0,
            friction: 0.2,
            restitution: 0.0,
            scale_shape: false,
            scale: [1.0; 3],
        }
    }
}

const SHOT_SHAPES: [&str; 4] = ["Sphere", "ConvexHull", "Thin Bar", "Soft Body Cube"];

impl Shot {
    pub(crate) fn settings(&mut self) -> Vec<Setting<'_>> {
        let [x, y, z] = &mut self.scale;
        vec![
            float("Initial Velocity", &mut self.velocity, 0.0, 500.0, 10.0),
            choice("Shape", &mut self.shape, &SHOT_SHAPES),
            choice("Motion Quality", &mut self.motion_quality, &["Discrete", "LinearCast"]),
            float("Friction", &mut self.friction, 0.0, 1.0, 0.05),
            float("Restitution", &mut self.restitution, 0.0, 1.0, 0.05),
            check("Scale Shape", &mut self.scale_shape),
            float("Scale X", x, -5.0, 5.0, 0.1),
            float("Scale Y", y, -5.0, 5.0, 0.1),
            float("Scale Z", z, -5.0, 5.0, 0.1),
        ]
    }

    /// C++: `CreateShootObjectShape`.
    fn create_shape(&self, world_scale: f32) -> Result<Shape, Error> {
        let scale = if self.scale_shape { self.scale } else { [1.0; 3] };
        // Not too thin
        let mut scale = scale.map(|v| if v.abs() >= 0.1 { v } else { [-0.1, 0.1][usize::from(v >= 0.0)] });
        let shape = match SHOT_SHAPES[self.shape] {
            "Sphere" => {
                scale = [scale[0]; 3];
                SphereShape::new(world_scale, None)?.into()
            }
            "ConvexHull" => {
                // The points are for a world scale of 0.2
                let points = HULL.map(|[x, y, z]| world_scale / 0.2 * Vec3::new(x, y, z)).to_vec();
                ConvexHullShapeSettings::new(points, DEFAULT_CONVEX_RADIUS, None).create()?
            }
            "Thin Bar" => BoxShape::new(Vec3::new(0.05, 0.8, 0.03), 0.015, None)?.into(),
            name => unreachable!("{name}"),
        };
        let [x, y, z] = scale;
        Ok(if scale == [1.0; 3] { shape } else { ScaledShape::new(shape, Vec3::new(x, y, z))?.into() })
    }

    /// Shoots from the camera. C++: `ShootObject`.
    pub(crate) fn shoot(&self, runner: &Runner) -> Result<(), Error> {
        let (context, camera, rotation) = (runner.context(), runner.world_camera(), Quat::identity());
        let velocity = self.velocity * camera.forward;
        if SHOT_SHAPES[self.shape] == "Soft Body Cube" {
            let mut shared = soft_body::SoftBodySharedSettings::create_cube(5, 0.5 * context.world_scale)?;
            for vertex in &mut shared.vertices {
                (vertex.inv_mass, vertex.velocity) = (0.025, velocity.store_float3());
            }
            let mut settings = soft_body::SoftBodyCreationSettings::new(Arc::new(shared), camera.pos, rotation, MOVING);
            (settings.friction, settings.restitution) = (self.friction, self.restitution);
            context.body_interface().create_and_add_soft_body(&settings, EActivation::Activate)?;
        } else {
            let shape = self.create_shape(context.world_scale)?;
            let mut settings = BodyCreationSettings::new(shape, camera.pos, rotation, EMotionType::Dynamic, MOVING);
            settings.motion_quality = [EMotionQuality::Discrete, EMotionQuality::LinearCast][self.motion_quality];
            (settings.friction, settings.restitution) = (self.friction, self.restitution);
            settings.linear_velocity = velocity;
            context.body_interface().create_and_add_body(&settings, EActivation::Activate)?;
        }
        Ok(())
    }
}

/// Points for "ConvexHull".
const HULL: [[f32; 3]; 23] = [
    [-0.044661, 0.001230, 0.003877],
    [-0.024743, -0.042562, 0.003877],
    [-0.012336, -0.021073, 0.048484],
    [0.016066, 0.028121, -0.049904],
    [-0.023734, 0.043275, -0.024153],
    [0.020812, 0.036341, -0.019530],
    [0.012495, 0.021936, 0.045288],
    [0.026750, 0.001230, 0.049273],
    [0.045495, 0.001230, -0.022077],
    [0.022193, -0.036274, -0.021126],
    [0.022781, -0.037291, 0.029558],
    [0.014691, -0.023280, 0.052897],
    [-0.012187, -0.020815, -0.040214],
    [0.000541, 0.001230, -0.056224],
    [-0.039882, 0.001230, -0.019461],
    [0.000541, 0.001230, 0.056022],
    [-0.020614, -0.035411, -0.020551],
    [-0.019485, 0.035916, 0.027001],
    [-0.023968, 0.043680, 0.003877],
    [-0.020051, 0.001230, 0.039543],
    [0.026213, 0.001230, -0.040589],
    [-0.010797, 0.020868, 0.043152],
    [-0.012378, 0.023607, -0.040876],
];

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Drawing, find_scene};
    use rustyjolt_core::JobSystemThreadPool;
    use rustyjolt_samples::Value;
    use rustyjolt_samples::layers::NON_MOVING;

    /// `HelloWorld`: a sphere with a radius of 0.5 at (0, 2, 0), and a floor.
    struct World {
        runner: Runner,
        drawing: Arc<Drawing>,
        probe: Probe,
    }

    impl World {
        fn new() -> Self {
            let drawing = Arc::new(Drawing::default());
            (&*drawing as &dyn DebugRenderer).initialize();
            // Without threads, the jobs run where the world waits for them
            let jobs = JobSystemThreadPool::new(Some(0)).unwrap().job_system();
            let create = find_scene("HelloWorld").unwrap().create().unwrap();
            let runner = Runner::new(create, jobs, drawing.clone()).ok().unwrap();
            Self { runner, drawing, probe: Probe::default() }
        }

        fn set(&mut self, name: &str, value: f32) {
            set(self.probe.settings(), name, value);
        }

        /// Selects a mode or a shape.
        fn select(&mut self, name: &str) {
            select(self.probe.settings(), name);
        }

        fn look(&mut self, pos: RVec3, forward: Vec3) {
            (self.runner.camera.pos, self.runner.camera.forward) = (pos, forward);
        }

        /// The colors of the lines, sorted.
        fn cast(&self) -> String {
            self.drawing.clear();
            self.probe.cast(&self.runner).ok().unwrap();
            let frame = self.drawing.frame();
            let names = [
                (Color::GREEN, 'g'),
                (Color::GREY, 'h'),
                (Color::ORANGE, 'o'),
                (Color::RED, 'r'),
                (Color::WHITE, 'w'),
                (Color::YELLOW, 'y'),
            ];
            for line in &frame.lines {
                assert!(names.iter().any(|name| name.0 == line.1), "{:?}", line.1);
            }
            names.iter().filter(|name| frame.lines.iter().any(|line| line.1 == name.0)).map(|name| name.1).collect()
        }

        fn has_line(&self, from: RVec3, to: RVec3, color: Color) -> bool {
            let is_near = |a: RVec3, b: RVec3| Vec3::from(a - b).length() < 1.0e-3;
            let is_line = |line: &([RVec3; 2], Color)| is_near(line.0[0], from) && is_near(line.0[1], to);
            self.drawing.frame().lines.iter().any(|line| is_line(line) && line.1 == color)
        }

        fn texts(&self) -> Vec<String> {
            self.drawing.frame().texts.iter().map(|text| text.1.clone()).collect()
        }
    }

    fn set(settings: Vec<Setting>, name: &str, number: f32) {
        match settings.into_iter().find(|setting| setting.name == name).unwrap().value {
            Value::Float { value, .. } => *value = number,
            Value::Int { value, .. } => *value = number as i32,
            Value::Bool(value) => *value = number != 0.0,
            Value::Choice { value, .. } => *value = number as usize,
            Value::Button(_) => panic!(),
        }
    }

    fn select(settings: Vec<Setting>, name: &str) {
        for setting in settings {
            if let Value::Choice { value, names } = setting.value
                && let Some(i) = names.iter().position(|other| *other == name)
            {
                *value = i;
                return;
            }
        }
        panic!("{name}");
    }

    /// Each mode at the sphere, which is where the mode looks, and at the sky.
    #[test]
    fn modes() {
        let mut world = World::new();
        for (mode, distance, hit, miss) in [
            ("Pick", 8.0, "y", "r"),
            ("Ray", 8.0, "ry", "r"),
            ("RayCollector", 8.0, "hrwy", "r"),
            ("CollidePoint", 4.0, "gy", "r"),
            ("CollideShape", 5.0, "gory", ""),
            ("CollideShapeEdgRem", 5.0, "gory", ""),
            ("CastShape", 8.0, "grwy", "r"),
            ("CollideSoftBody", 8.0, "gry", "ry"),
            ("TransfShape", 8.0, "gy", "r"),
            ("GetTriangles", 8.0, "gh", "r"),
            ("BP Ray", 8.0, "rwy", "r"),
            // These also find the floor
            ("BP Box", 8.0, "goy", "r"),
            ("BP Sphere", 8.0, "goy", "r"),
            ("BP Point", 4.0, "gy", "r"),
            ("BP OBox", 8.0, "goy", "r"),
            ("BP Cast Box", 8.0, "horwy", "r"),
        ] {
            world.select(mode);
            // Not exactly at the center, where a point has no normal
            world.look(RVec3::new(-distance, 2.0, 0.1), Vec3::axis_x());
            assert_eq!(world.cast(), hit, "{mode}");
            world.look(RVec3::new(0.0, 50.0, 0.0), Vec3::axis_y());
            assert_eq!(world.cast(), miss, "{mode}");
        }
    }

    #[test]
    fn positions() {
        let mut world = World::new();
        let at = |x| RVec3::new(x, 2.0, 0.0);
        world.look(at(-8.0), Vec3::axis_x());
        world.select("Ray");
        world.cast();
        assert!(world.has_line(at(-8.0), at(-0.5), Color::YELLOW) && world.has_line(at(-0.5), at(32.0), Color::RED));
        // The normal
        assert!(world.has_line(at(-0.5), at(-1.5), Color::YELLOW));
        assert_eq!(world.texts(), ["Default"]);

        // A sphere with a radius of 0.2
        world.select("CastShape");
        world.cast();
        assert!(world.has_line(at(-8.0), at(-0.7), Color::WHITE) && world.has_line(at(-0.7), at(32.0), Color::RED));
        assert!(world.has_line(at(-0.5), at(-1.5), Color::YELLOW));

        world.look(at(-5.6), Vec3::axis_x());
        world.select("CollideShape");
        world.cast();
        // The penetration of 0.1, and the normal
        assert!(world.has_line(at(-0.5), at(-0.4), Color::YELLOW) && world.has_line(at(-0.5), at(-1.5), Color::ORANGE));
        assert_eq!(world.texts(), ["Default, pen=0.100"]);
        // The marker at the point on the shape of the probe
        let (contact, up) = (at(-0.4), 0.1 * Vec3::axis_y());
        assert!(world.has_line(contact - up, contact + up, Color::GREEN));
        world.look(at(-6.0), Vec3::axis_x());
        assert_eq!(world.cast(), "");
        world.set("Max Separation Distance", 0.5);
        assert_eq!(world.cast(), "gory");
        assert_eq!(world.texts(), ["Default, pen=-0.300"]);

        world.look(at(-8.3), Vec3::axis_x());
        world.select("CollideSoftBody");
        world.cast();
        assert!(world.has_line(at(-0.5), at(-2.5), Color::GREEN));
        assert_eq!(world.texts(), ["Pen 0.200000"]);
    }

    /// The settings of rays, straight down through the sphere and the floor.
    #[test]
    fn ray_settings() {
        let mut world = World::new();
        world.look(RVec3::new(0.0, 8.0, 0.0), -Vec3::axis_y());
        world.select("RayCollector");
        for (settings, expected) in [
            // Also where the ray leaves a shape
            (&[][..], 4),
            (&[("Max Hits", 3.0)], 3),
            (&[("Max Hits", 1.0)], 1),
            (&[("Max Hits", 0.0)], 1),
            (&[("Max Hits", 10.0), ("Closest Hit Per Body", 1.0)], 2),
            (&[("Closest Hit Per Body", 0.0), ("Back Face Cull Convex", 0.0)], 2),
        ] {
            settings.iter().for_each(|(name, value)| world.set(name, *value));
            world.cast();
            assert_eq!(world.texts().len(), expected, "{settings:?}");
        }
        // From the inside of the sphere
        world.look(RVec3::new(0.0, 2.0, 0.0), -Vec3::axis_y());
        for (is_solid, expected) in [(1.0, 2), (0.0, 1)] {
            world.set("Treat Convex As Solid", is_solid);
            world.cast();
            assert_eq!(world.texts().len(), expected);
        }
        // The face of the floor, a square of 200 m
        let lines = world.drawing.frame().lines.len();
        world.set("Draw Supporting Face", 1.0);
        world.cast();
        assert!(world.drawing.frame().lines.len() > lines);
        assert!(world.drawing.frame().lines.iter().any(|line| Vec3::from(line.0[1] - line.0[0]).length() > 199.0));
    }

    /// Each shape, also with a scale and with the other settings.
    #[test]
    fn shapes() {
        let mut world = World::new();
        let mut sizes = Vec::new();
        for shape in SHAPES {
            world.probe = Probe::default();
            world.select(shape);
            let size = |world: &World| {
                let bounds = world.probe.create_shape().ok().unwrap().get_local_bounds();
                bounds.max - bounds.min
            };
            let start = size(&world);
            assert!(!sizes.contains(&start) || shape == "MutableCompound", "{shape} {start:?}");
            sizes.push(start);
            for name in ["Scale X", "Scale Y", "Scale Z"] {
                world.set(name, -2.0);
            }
            assert!(size(&world) == start);
            world.set("Scale Shape", 1.0);
            assert!((size(&world) - 2.0 * start).length() < 1.0e-3, "{shape}");
            for name in ["Scale X", "Scale Y", "Scale Z"] {
                world.set(name, 0.0);
            }
            assert!(size(&world).length() < 1.0e-3, "{shape}");
            world.look(RVec3::new(-5.2, 2.0, 0.0), Vec3::axis_x());
            for mode in ["CollideShape", "CastShape"] {
                world.select(mode);
                world.cast();
            }
            for name in ["Scale X", "Scale Y", "Scale Z"] {
                world.set(name, -2.0);
            }

            for mode in ["CollideShape", "CollideShapeEdgRem", "CastShape"] {
                world.select(mode);
                world.look(RVec3::new(-5.2, 2.0, 0.0), Vec3::axis_x());
                world.set("Collect Faces Mode", 0.0);
                for other in [1.0, 0.0] {
                    for name in ["Active Edge Mode", "Return Deepest Point", "Shrunken Shape + Convex Radius"] {
                        world.set(name, other);
                    }
                    world.set("Extra Convex Radius", 0.1 * other);
                    world.cast();
                    let frame = world.drawing.frame();
                    assert!(!frame.geometries.is_empty() || !frame.triangles.is_empty(), "{shape} {mode}");
                }
            }
        }
        assert_eq!(sizes[1], Vec3::new(0.2, 0.4, 0.6));

        world.probe = Probe::default();
        world.select("Box");
        for mode in ["CollideShape", "CastShape"] {
            world.select(mode);
            let [with_faces, without] = [0.0, 1.0].map(|value| {
                world.set("Collect Faces Mode", value);
                world.cast();
                world.drawing.frame().lines.len()
            });
            assert!(with_faces > without, "{mode}");
        }

        // The ray goes into the ring and out of it two times
        let position = RVec3::new(0.0, 20.0, 0.0);
        let ring = create_torus_mesh(2.0, 0.25, 16, 16).ok().unwrap();
        let ring = BodyCreationSettings::new(ring, position, Quat::identity(), EMotionType::Static, NON_MOVING);
        world.runner.context().body_interface().create_and_add_body(&ring, EActivation::DontActivate).unwrap();
        world.look(RVec3::new(-8.0, 20.03, 0.1), Vec3::axis_x());
        world.select("RayCollector");
        for (value, expected) in [(1.0, 4), (0.0, 2)] {
            world.set("Back Face Cull Triangles", value);
            world.cast();
            assert_eq!(world.texts().len(), expected);
        }
    }

    #[test]
    fn shots() {
        let mut world = World::new();
        let (pos, forward) = (RVec3::new(-8.0, 5.0, 0.0), Vec3::axis_x());
        world.look(pos, forward);
        for (shape, half_height) in [("Sphere", 1.0), ("ConvexHull", 0.0), ("Thin Bar", 0.8), ("Soft Body Cube", 1.0)] {
            let mut shot = Shot::default();
            select(shot.settings(), shape);
            for is_changed in [false, true] {
                if is_changed {
                    let settings = [("Initial Velocity", 50.0), ("Friction", 0.5), ("Restitution", 0.3)];
                    let scale = [("Scale Shape", 1.0), ("Scale X", 2.0), ("Scale Y", 2.0), ("Scale Z", 0.0)];
                    settings.iter().chain(&scale).for_each(|(name, value)| set(shot.settings(), name, *value));
                    select(shot.settings(), "LinearCast");
                }
                shot.shoot(&world.runner).ok().unwrap();
                let system = &world.runner.context().system;
                let id = *system.get_bodies().last().unwrap();
                let lock = system.get_body_lock_interface().read(id).unwrap();
                let body = lock.body();
                let (friction, restitution, velocity) = if is_changed { (0.5, 0.3, 50.0) } else { (0.2, 0.0, 20.0) };
                assert_eq!((body.get_friction(), body.get_restitution()), (friction, restitution), "{shape}");
                assert!(body.is_active() && body.is_soft_body() == (shape == "Soft Body Cube"));
                assert!(Vec3::from(body.get_position() - pos).length() < 1.0e-3);
                let scale = if is_changed && !body.is_soft_body() { 2.0 } else { 1.0 };
                let size = body.get_shape().get_local_bounds().max;
                let height = size.get_y();
                assert!(shape != "Sphere" || size == Vec3::replicate(height)); // Its scale is that of X
                assert!(half_height == 0.0 || (height - scale * half_height).abs() < 0.01, "{shape} {height}");
                if let Some(soft_body) = body.get_soft_body() {
                    let vertices = soft_body.get_vertices();
                    assert!(vertices.iter().all(|v| v.velocity == velocity * forward && v.inv_mass == 0.025));
                } else {
                    let quality = [EMotionQuality::Discrete, EMotionQuality::LinearCast][usize::from(is_changed)];
                    assert_eq!((body.get_linear_velocity(), body.get_motion_quality()), (velocity * forward, quality));
                }
            }
        }
        // The hull has a diameter of about 0.11 for a world scale of 0.2. A scale of 0 becomes 0.1
        let mut shot = Shot::default();
        select(shot.settings(), "ConvexHull");
        let size = |shot: &Shot| shot.create_shape(1.0).ok().unwrap().get_local_bounds();
        let start = size(&shot).max.get_z();
        assert!((start - 5.0 * 0.056).abs() < 0.01, "{start}");
        set(shot.settings(), "Scale Shape", 1.0);
        set(shot.settings(), "Scale Z", 0.0);
        assert!((size(&shot).max.get_z() - 0.1 * start).abs() < 1.0e-3);
    }
}
