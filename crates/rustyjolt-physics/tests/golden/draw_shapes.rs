// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! What the shapes draw. See `oracle/src/PhysDrawShapes.cpp`.

use super::shapes::PointsShape;
use super::vec3;
use rustyjolt_core::{HASH_SEED, hash_bytes};
use rustyjolt_debug::*;
use rustyjolt_geometry::{AABox, IndexedTriangle, Plane};
use rustyjolt_math::*;
use rustyjolt_physics::*;
use rustyjolt_testkit::{Golden, In, Out};
use std::collections::BTreeMap;
use std::sync::{Arc, Mutex};

/// The minimum and maximum of NEON order -0 before 0, those of SSE do not.
fn no_negative_zero(b: &AABox) -> AABox {
    AABox { min: b.min + Vec3::zero(), max: b.max + Vec3::zero() }
}

/// The `Logger` of the oracle: a recorder, and beside its bytes what it does not record.
pub(super) struct Logger {
    base: DebugRendererBase,
    recorder: DebugRendererRecorder,
    extra: Mutex<Vec<u32>>,
    /// The geometries with their normalized bounds, by the number of the original one.
    geometries: Mutex<BTreeMap<u64, GeometryRef>>,
}

impl Logger {
    pub(super) fn new() -> Self {
        let logger = Self {
            base: DebugRendererBase::default(),
            recorder: DebugRendererRecorder::new(),
            extra: Mutex::default(),
            geometries: Mutex::default(),
        };
        logger.dynamic().initialize();
        logger.recorder.take_bytes();
        logger
    }

    fn dynamic(&self) -> &(dyn DebugRenderer + 'static) {
        self
    }

    pub(super) fn result(&self, o: &mut Out) {
        self.recorder.end_frame();
        let bytes = self.recorder.take_bytes();
        o.u32(bytes.len() as u32);
        o.u64(hash_bytes(&bytes, HASH_SEED));
        let words = std::mem::take(&mut *self.extra.lock().unwrap());
        let extra: Vec<u8> = words.iter().flat_map(|w| w.to_le_bytes()).collect();
        o.u64(hash_bytes(&extra, HASH_SEED));
    }
}

impl DebugRenderer for Logger {
    fn base(&self) -> &DebugRendererBase {
        &self.base
    }

    fn draw_line(&self, from: RVec3, to: RVec3, color: Color) {
        self.recorder.draw_line(from, to, color);
    }

    fn draw_triangle(&self, vertices: [RVec3; 3], color: Color, cast_shadow: CastShadow) {
        self.recorder.draw_triangle(vertices, color, cast_shadow);
    }

    fn create_triangle_batch(&self, triangles: &[Triangle]) -> Batch {
        self.recorder.create_triangle_batch(triangles)
    }

    fn create_indexed_batch(&self, vertices: &[Vertex], indices: &[u32]) -> Batch {
        self.recorder.create_indexed_batch(vertices, indices)
    }

    fn draw_geometry_with_bounds(&self, instance: &GeometryInstance, geometry: &GeometryRef) {
        let normalized = self
            .geometries
            .lock()
            .unwrap()
            .entry(geometry.id())
            .or_insert_with(|| {
                let mut normalized = Geometry::new(no_negative_zero(&geometry.bounds));
                normalized.lods.clone_from(&geometry.lods);
                GeometryRef::new(normalized)
            })
            .clone();
        let world = no_negative_zero(&instance.world_space_bounds);
        let values = [world.min.get_x(), world.min.get_y(), world.min.get_z(), world.max.get_x()];
        let values = values.into_iter().chain([world.max.get_y(), world.max.get_z(), instance.lod_scale_sq]);
        let words = values.map(|v| if v.is_nan() { 0x7fc0_0000 } else { v.to_bits() });
        self.extra.lock().unwrap().extend(words);
        self.recorder.draw_geometry_with_bounds(instance, &normalized);
    }

    fn draw_text_3d(&self, position: RVec3, text: &str, color: Color, height: f32) {
        self.recorder.draw_text_3d(position, text, color, height);
    }
}

fn color(i: &mut In) -> Color {
    let [r, g, b, a] = i.u32().to_le_bytes();
    Color { r, g, b, a }
}

fn material(i: &mut In) -> Option<PhysicsMaterialRef> {
    Some(Arc::new(PhysicsMaterialSimple { debug_name: "Material".into(), debug_color: color(i) }))
}

fn quat(i: &mut In) -> Quat {
    let [x, y, z, w] = i.f32s();
    Quat::new(x, y, z, w)
}

fn mesh(i: &mut In) -> Shape {
    let size = i.i32() as u32;
    let mut vertices = Vec::new();
    for z in 0..size {
        for x in 0..size {
            vertices.push(Float3::new(x as f32, i.f32(), z as f32));
        }
    }
    let materials = if i.i32() != 0 { vec![material(i), material(i)] } else { Vec::new() };
    let mut triangles = Vec::new();
    for z in 0..size - 1 {
        for x in 0..size - 1 {
            let v = z * size + x;
            for corners in [[v, v + size, v + 1], [v + 1, v + size, v + size + 1]] {
                let index = if materials.is_empty() { 0 } else { i.i32() as u32 };
                let [a, b, c] = corners;
                triangles.push(IndexedTriangle::new(a, b, c, index, 0));
            }
        }
    }
    MeshShapeSettings::from_indexed(vertices, triangles, materials).create().unwrap()
}

fn height_field(i: &mut In) -> Shape {
    let big = i.i32() == 0;
    let block = i.i32() as u32;
    let n = if big { 66 } else { block * i.i32() as u32 };
    let empty = !big && i.i32() == 0;
    let mut samples = Vec::new();
    for y in 0..n {
        for x in 0..n {
            samples.push(if empty {
                HeightFieldShape::NO_COLLISION_VALUE
            } else if big {
                if (x * 5 + y * 3) % 17 == 0 {
                    HeightFieldShape::NO_COLLISION_VALUE
                } else {
                    ((x * 7 + y * 13) % 11) as f32 * 0.1
                }
            } else if i.i32() == 0 {
                HeightFieldShape::NO_COLLISION_VALUE
            } else {
                i.f32()
            });
        }
    }
    let (mut materials, mut indices) = (Vec::new(), Vec::new());
    if i.i32() != 0 {
        materials = vec![material(i), material(i)];
        for y in 0..n - 1 {
            for x in 0..n - 1 {
                indices.push(if big { ((x + y) % 2) as u8 } else { i.i32() as u8 });
            }
        }
    }
    let (offset, scale) = (Vec3::new(-1.0, 0.0, -1.0), Vec3::new(0.5, 1.0, 0.5));
    let mut settings = HeightFieldShapeSettings::new(samples, offset, scale, n, indices, materials);
    settings.block_size = if big { 2 } else { block };
    settings.create().unwrap()
}

fn leaf(i: &mut In) -> Shape {
    match i.i32() {
        0 => {
            let radius = i.f32();
            SphereShape::new(radius, material(i)).unwrap().into()
        }
        1 => {
            let half_extent = vec3(i);
            BoxShape::new(half_extent, 0.05, material(i)).unwrap().into()
        }
        2 => {
            let (half_height, radius) = (i.f32(), i.f32());
            CapsuleShape::new(half_height, radius, material(i)).unwrap().into()
        }
        3 => {
            let (half_height, top, bottom) = (i.f32(), i.f32(), i.f32());
            TaperedCapsuleShapeSettings::new(half_height, top, bottom, material(i)).create().unwrap()
        }
        4 => {
            let (half_height, radius) = (i.f32(), i.f32());
            CylinderShape::new(half_height, radius, 0.05, material(i)).unwrap().into()
        }
        5 => {
            let (half_height, top, bottom) = (i.f32(), i.f32(), i.f32());
            TaperedCylinderShapeSettings::new(half_height, top, bottom, 0.05, material(i)).create().unwrap()
        }
        6 => {
            let (v1, v2, v3) = (vec3(i), vec3(i), vec3(i));
            let radius = if i.i32() == 0 { 0.0 } else { 0.05 };
            TriangleShape::new(v1, v2, v3, radius, material(i)).unwrap().into()
        }
        7 => {
            let points = (0..i.i32()).map(|_| vec3(i)).collect();
            let radius = if i.i32() == 0 { 0.0 } else { i.f32() };
            ConvexHullShapeSettings::new(points, radius, material(i)).create().unwrap()
        }
        8 => mesh(i),
        9 => height_field(i),
        10 => {
            let plane = Plane::new(vec3(i), i.f32());
            let material = material(i);
            PlaneShape::new(plane, material, i.f32()).unwrap().into()
        }
        _ => EmptyShape::new(vec3(i)).unwrap().into(),
    }
}

/// `sScale` of the oracle.
fn scale(i: &mut In) -> Vec3 {
    i.u32();
    vec3(i)
}

fn shape_with_depth(i: &mut In, depth: i32) -> Shape {
    if depth == 0 {
        return leaf(i);
    }
    let kind = i.i32();
    if kind < 3 {
        let inner = shape_with_depth(i, depth - 1);
        return match kind {
            0 => ScaledShape::new(inner, scale(i)).unwrap().into(),
            1 => RotatedTranslatedShape::new(vec3(i), quat(i), inner).unwrap().into(),
            _ => OffsetCenterOfMassShape::new(inner, vec3(i)).unwrap().into(),
        };
    }
    let mut settings = CompoundShapeSettings::default();
    for _ in 0..2 {
        let child = shape_with_depth(i, depth - 1);
        let position = vec3(i);
        settings.add_shape(position, quat(i), child, 0);
    }
    if kind == 3 {
        StaticCompoundShapeSettings { base: settings }.create().unwrap()
    } else {
        MutableCompoundShapeSettings { base: settings }.create().unwrap()
    }
}

fn shape(i: &mut In) -> Shape {
    let depth = i.i32();
    shape_with_depth(i, depth)
}

fn matrix(i: &mut In) -> RMat44 {
    let q = quat(i);
    let [x, y, z] = i.f64s();
    RMat44::rotation_translation(q, RVec3::new(x as Real, y as Real, z as Real))
}

fn draw_once(i: &mut In, shape: &Shape, matrix: RMat44, scale: Vec3, renderer: &Logger) {
    let bits = i.i32();
    let switches = DrawSwitches {
        convex_hull_face_outlines: bits & 1 != 0,
        mesh_triangle_groups: bits & 2 != 0,
        mesh_triangle_outlines: bits & 4 != 0,
        height_field_triangle_outlines: bits & 8 != 0,
        ..DrawSwitches::default()
    };
    let color = color(i);
    let (use_material_colors, wireframe) = (i.i32() != 0, i.i32() != 0);
    let settings = ShapeDrawSettings { color, use_material_colors, wireframe, switches };
    shape.draw(renderer, matrix, scale, &settings);
}

fn draw(i: &mut In, o: &mut Out) {
    let shape = shape(i);
    let scale = scale(i);
    let matrix = matrix(i);
    let renderer = Logger::new();
    for _ in 0..3 {
        draw_once(i, &shape, matrix, scale, &renderer);
    }
    renderer.result(o);

    // New heights are drawn
    if let Some(field) = shape.as_height_field() {
        let block = field.get_block_size();
        let heights: Vec<f32> = (0..block * block).map(|_| i.f32()).collect();
        // A field without collision cannot be changed
        if field.set_heights(0, 0, block, block, &heights, block as isize, 0.996195).is_ok() {
            draw_once(i, &shape, matrix, scale, &renderer);
            renderer.result(o);
        }
    }
}

fn mirrored(i: &mut In, o: &mut Out) {
    let shape: Shape = if i.i32() == 0 {
        let (half_height, radius) = (i.f32(), i.f32());
        CapsuleShape::new(half_height, radius, None).unwrap().into()
    } else {
        let (half_height, top, bottom) = (i.f32(), i.f32(), i.f32());
        TaperedCapsuleShapeSettings::new(half_height, top, bottom, None).create().unwrap()
    };
    let scale = scale(i);
    let matrix = matrix(i);
    let renderer = Logger::new();
    draw_once(i, &shape, matrix, scale, &renderer);
    renderer.result(o);
}

fn support(i: &mut In, o: &mut Out) {
    let shape = shape(i);
    let scale = scale(i);
    let matrix = matrix(i);
    let color = color(i);
    let direction = i.i32() == 0;
    let renderer = Logger::new();
    shape.draw_get_support_function(&renderer, matrix, scale, color, direction);
    renderer.result(o);
    shape.draw_get_supporting_face(&renderer, matrix, scale);
    renderer.result(o);
}

fn turned(i: &mut In, o: &mut Out) {
    let mut settings = CompoundShapeSettings::default();
    for _ in 0..2 {
        let position = vec3(i);
        let rotation = if i.i32() == 0 { Quat::identity() } else { Quat::new(0.0, 0.0, 0.707_106_77, 0.707_106_77) };
        settings.add_shape(position, rotation, Shape::from(BoxShape::new(vec3(i), 0.05, None).unwrap()), 0);
    }
    let shape = StaticCompoundShapeSettings { base: settings }.create().unwrap();
    let scale = vec3(i);
    let matrix = matrix(i);
    let renderer = Logger::new();
    draw_once(i, &shape, matrix, scale, &renderer);
    renderer.result(o);
    shape.draw_get_support_function(&renderer, matrix, scale, Color::WHITE, false);
    renderer.result(o);
    shape.draw_get_supporting_face(&renderer, matrix, scale);
    renderer.result(o);
}

fn shrunk(i: &mut In, o: &mut Out) {
    let points = (0..i.i32()).map(|_| vec3(i)).collect();
    let radius = if i.i32() == 0 { 0.0 } else { i.f32() };
    let shape = ConvexHullShapeSettings::new(points, radius, None).create().unwrap();
    let scale = scale(i);
    let matrix = matrix(i);
    let renderer = Logger::new();
    shape.as_convex_hull().unwrap().draw_shrunk_shape(&renderer, matrix, scale);
    renderer.result(o);
}

#[test]
fn draw_shapes() {
    let golden = Golden::load("phys.draw_shapes");
    golden.check("draw", draw);
    golden.check("mirrored", mirrored);
    golden.check("support", support);
    golden.check("shrunk", shrunk);
    golden.check("turned", turned);
}

fn plain_settings() -> ShapeDrawSettings {
    let switches = DrawSwitches::default();
    ShapeDrawSettings { color: Color::WHITE, use_material_colors: false, wireframe: false, switches }
}

/// The frames of `recorder` since the last call.
fn frame(recorder: &DebugRendererRecorder) -> Vec<Command> {
    recorder.take_bytes();
    recorder.end_frame();
    let bytes = recorder.take_bytes();
    let mut rest = bytes.as_slice();
    std::iter::from_fn(|| Command::read(&mut rest).ok().flatten()).collect()
}

fn geometry_count(recorder: &DebugRendererRecorder) -> usize {
    match frame(recorder).as_slice() {
        [Command::EndFrame(frame)] => frame.geometries.len(),
        _ => panic!("one frame"),
    }
}

/// The defaults of a custom convex shape draw its support function and its faces, but not the shape.
#[test]
fn custom_shape_defaults() {
    let points = [(0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)];
    let points = points.map(|(x, y, z)| Vec3::new(x, y, z)).to_vec();
    let shape = Shape::custom(Arc::new(PointsShape { base: ConvexShape::default(), points, convex_radius: 0.05 }));
    let shape = shape.unwrap();
    let recorder = DebugRendererRecorder::new();
    let settings = plain_settings();
    shape.draw(&recorder, RMat44::identity(), Vec3::one(), &settings);
    assert_eq!(geometry_count(&recorder), 0);
    shape.draw_get_support_function(&recorder, RMat44::identity(), Vec3::one(), Color::WHITE, false);
    recorder.end_frame();
    let bytes = recorder.take_bytes();
    let mut rest = bytes.as_slice();
    let commands: Vec<Command> = std::iter::from_fn(|| Command::read(&mut rest).unwrap()).collect();
    assert!(matches!(commands.last(), Some(Command::EndFrame(f)) if f.geometries.len() == 1));
    shape.draw_get_supporting_face(&recorder, RMat44::identity(), Vec3::one());
    // This shape gives no faces
    assert!(matches!(frame(&recorder).as_slice(), [Command::EndFrame(f)] if f.lines.is_empty()));
}

/// What a shape keeps belongs to one renderer: another one gets its own batches.
#[test]
fn cache_belongs_to_one_renderer() {
    let mut rng = [(0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 0.0, 1.0)].map(|(x, y, z)| Vec3::new(x, y, z));
    rng.reverse();
    let [a, b, c] = rng;
    let mesh =
        MeshShapeSettings::new(&[rustyjolt_geometry::Triangle::new(a, b, c, 0, 0)], Vec::new()).create().unwrap();
    let capsule = TaperedCapsuleShapeSettings::new(1.0, 0.3, 0.5, None).create().unwrap();
    let field = HeightFieldShapeSettings::new(vec![0.0; 16], Vec3::zero(), Vec3::one(), 4, Vec::new(), Vec::new());
    let settings = plain_settings();
    for shape in [mesh, capsule, field.create().unwrap()] {
        let renderers = [DebugRendererRecorder::new(), DebugRendererRecorder::new()];
        for renderer in [&renderers[0], &renderers[1], &renderers[0]] {
            renderer.take_bytes();
            shape.draw(renderer, RMat44::identity(), Vec3::one(), &settings);
            // The batches are made again, as this renderer did not make the last ones
            assert!(!renderer.take_bytes().is_empty());
        }
        renderers[0].take_bytes();
        shape.draw(&renderers[0], RMat44::identity(), Vec3::one(), &settings);
        assert!(renderers[0].take_bytes().is_empty());
    }
}

/// New batches are made when the coloring changes, and a clone of a height field has the batches of the original.
#[test]
fn cache_follows_the_colors_and_a_clone() {
    let [a, b, c] = [(0.0, 0.0, 0.0), (0.0, 0.0, 1.0), (1.0, 0.0, 0.0)].map(|(x, y, z)| Vec3::new(x, y, z));
    let mesh =
        MeshShapeSettings::new(&[rustyjolt_geometry::Triangle::new(a, b, c, 0, 0)], Vec::new()).create().unwrap();
    let field = HeightFieldShapeSettings::new(vec![0.0; 16], Vec3::zero(), Vec3::one(), 4, Vec::new(), Vec::new());
    let field = field.create().unwrap();
    let recorder = DebugRendererRecorder::new();
    recorder.take_bytes();
    let drawn = |shape: &Shape, use_material_colors| {
        shape.draw(
            &recorder,
            RMat44::identity(),
            Vec3::one(),
            &ShapeDrawSettings { use_material_colors, ..plain_settings() },
        );
        !recorder.take_bytes().is_empty()
    };
    for shape in [&mesh, &field] {
        assert!(drawn(shape, false));
        assert!(drawn(shape, true));
        assert!(!drawn(shape, true));
    }
    let clone = Shape::from(field.as_height_field().unwrap().clone_shape());
    assert!(!drawn(&clone, true));
}
