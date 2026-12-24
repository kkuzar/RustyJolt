// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The renderer of the goldens of what is drawn.

use rustyjolt_core::{HASH_SEED, hash_bytes};
use rustyjolt_debug::*;
use rustyjolt_geometry::AABox;
use rustyjolt_math::*;
use rustyjolt_testkit::{In, Out};
use std::collections::BTreeMap;
use std::sync::Mutex;

pub fn quat(i: &mut In) -> Quat {
    let [x, y, z, w] = i.f32s();
    Quat::new(x, y, z, w)
}

/// The minimum and maximum of NEON order -0 before 0, those of SSE do not.
fn no_negative_zero(b: &AABox) -> AABox {
    AABox { min: b.min + Vec3::zero(), max: b.max + Vec3::zero() }
}

/// The compiler and the CPU decide the sign of a NaN. A macro, because `RVec3` is `Vec3` or `DVec3`.
macro_rules! one_nan {
    ($v:expr) => {{
        let mut v = $v;
        for i in 0..3 {
            if v[i].is_nan() {
                v.set_component(i, v[i].abs());
            }
        }
        v
    }};
}

/// `oracle/src/DrawLogger.h`: a recorder, and beside its bytes what it does not record.
pub struct DrawLogger {
    base: DebugRendererBase,
    recorder: DebugRendererRecorder,
    extra: Mutex<Vec<u32>>,
    /// The geometries with their normalized bounds, by the number of the original one.
    geometries: Mutex<BTreeMap<u64, GeometryRef>>,
}

impl DrawLogger {
    pub fn new() -> Self {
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

    pub fn dynamic(&self) -> &(dyn DebugRenderer + 'static) {
        self
    }

    fn push(&self, words: impl IntoIterator<Item = u32>) {
        self.extra.lock().unwrap().extend(words);
    }

    fn push_f32(&self, values: &[f32]) {
        self.push(values.iter().map(|v| if v.is_nan() { 0x7fc0_0000 } else { v.to_bits() }));
    }

    pub fn result(&self, o: &mut Out) {
        self.recorder.end_frame();
        let bytes = self.recorder.take_bytes();
        o.u32(bytes.len() as u32);
        o.u64(hash_bytes(&bytes, HASH_SEED));
        let words = std::mem::take(&mut *self.extra.lock().unwrap());
        let extra: Vec<u8> = words.iter().flat_map(|w| w.to_le_bytes()).collect();
        o.u64(hash_bytes(&extra, HASH_SEED));
    }
}

impl DebugRenderer for DrawLogger {
    fn base(&self) -> &DebugRendererBase {
        &self.base
    }

    fn draw_line(&self, from: RVec3, to: RVec3, color: Color) {
        self.recorder.draw_line(one_nan!(from), one_nan!(to), color);
    }

    fn draw_triangle(&self, vertices: [RVec3; 3], color: Color, cast_shadow: CastShadow) {
        self.recorder.draw_triangle(vertices.map(|v| one_nan!(v)), color, cast_shadow);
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
        for v in [world.min, world.max] {
            self.push_f32(&[v.get_x(), v.get_y(), v.get_z()]);
        }
        self.push_f32(&[instance.lod_scale_sq]);
        let mut instance = *instance;
        let matrix = &mut instance.model_matrix;
        for i in 0..3 {
            matrix.set_column3(i, one_nan!(matrix.get_column3(i)));
        }
        matrix.set_translation(one_nan!(matrix.get_translation()));
        self.recorder.draw_geometry_with_bounds(&instance, &normalized);
    }

    fn draw_text_3d(&self, position: RVec3, text: &str, color: Color, height: f32) {
        #[cfg(not(feature = "double-precision"))]
        self.push_f32(&[position[0], position[1], position[2]]);
        #[cfg(feature = "double-precision")]
        for i in 0..3 {
            let bits = position[i].to_bits();
            self.push([bits as u32, (bits >> 32) as u32]);
        }
        self.push([color.get_u32()]);
        self.push_f32(&[height]);
        self.push(text.bytes().map(u32::from));
    }
}
