// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `DebugRendererRecorder`, and the commands of a `.jor` file.
//!
//! The file has no header. Positions have the size of [`RVec3`], so a file of the double build cannot be read by a
//! single build, as in C++.

use crate::{
    Batch, CastShadow, CullMode, DebugRenderer, DebugRendererBase, DrawMode, GeometryInstance, GeometryRef, Triangle,
    Vertex,
};
use rustyjolt_core::UnorderedMap;
use rustyjolt_core::sync::{Mutex, MutexGuard};
use rustyjolt_geometry::AABox;
use rustyjolt_math::{Color, RMat44, RVec3};
use rustyjolt_stream::BinaryState;
use std::sync::PoisonError;

/// A line of a frame.
#[derive(Clone, Copy, Debug)]
#[allow(missing_docs)]
pub struct RecordedLine {
    pub from: RVec3,
    pub to: RVec3,
    pub color: Color,
}

/// A single triangle of a frame.
#[derive(Clone, Copy, Debug)]
#[allow(missing_docs)]
pub struct RecordedTriangle {
    pub vertices: [RVec3; 3],
    pub color: Color,
    pub cast_shadow: CastShadow,
}

/// A text of a frame.
#[derive(Clone, Debug)]
#[allow(missing_docs)]
pub struct RecordedText {
    pub position: RVec3,
    pub text: String,
    pub color: Color,
    pub height: f32,
}

/// A geometry that is drawn in a frame.
#[derive(Clone, Copy, Debug)]
#[allow(missing_docs)]
pub struct RecordedGeometry {
    pub model_matrix: RMat44,
    pub model_color: Color,
    pub geometry_id: u32,
    pub cull_mode: CullMode,
    pub cast_shadow: CastShadow,
    pub draw_mode: DrawMode,
}

/// All that was drawn in one frame. C++: `DebugRendererRecorder::Frame`.
#[derive(Clone, Debug, Default)]
#[allow(missing_docs)]
pub struct Frame {
    pub lines: Vec<RecordedLine>,
    pub triangles: Vec<RecordedTriangle>,
    pub texts: Vec<RecordedText>,
    pub geometries: Vec<RecordedGeometry>,
}

/// One command of a `.jor` file. C++: `ECommand` and what follows it.
#[derive(Clone, Debug)]
pub enum Command {
    /// A batch of triangles.
    Batch {
        /// The number of the batch. 0 is the empty batch, which has no command.
        id: u32,
        /// The triangles.
        triangles: Vec<Triangle>,
    },
    /// A batch of indexed triangles.
    IndexedBatch {
        /// The number of the batch.
        id: u32,
        /// The vertices.
        vertices: Vec<Vertex>,
        /// Three per triangle. A file can have a rest of one or two: use `chunks_exact(3)`.
        indices: Vec<u32>,
    },
    /// A geometry, before the first frame that draws it.
    Geometry {
        /// The number of the geometry.
        id: u32,
        /// Encapsulates all levels.
        bounds: AABox,
        /// Distance and batch number of each level of detail.
        lods: Vec<(f32, u32)>,
    },
    /// The end of a frame, with all that was drawn in it.
    EndFrame(Frame),
}

/// Appends a value. Writing to a `Vec` does not fail; only a length of more than 32 bits does.
fn put(out: &mut Vec<u8>, value: &(impl BinaryState + ?Sized)) {
    value.save_binary_state(out).expect("a list of less than 2^32 elements");
}

fn put_length(out: &mut Vec<u8>, length: usize) {
    put(out, &u32::try_from(length).expect("a list of less than 2^32 elements"));
}

fn put_vertex(out: &mut Vec<u8>, vertex: &Vertex) {
    put(out, &vertex.position);
    put(out, &vertex.normal);
    put(out, &vertex.uv.x);
    put(out, &vertex.uv.y);
    put(out, &vertex.color);
}

impl Command {
    /// Appends the bytes that C++ writes. [`Command::read`] reads them.
    ///
    /// Panics when a list or a text has 2^32 elements or more.
    pub fn write(&self, out: &mut Vec<u8>) {
        match self {
            Self::Batch { id, triangles } => {
                out.push(0);
                put(out, id);
                put_length(out, triangles.len());
                triangles.iter().flat_map(|t| &t.v).for_each(|v| put_vertex(out, v));
            }
            Self::IndexedBatch { id, vertices, indices } => {
                out.push(1);
                put(out, id);
                put_length(out, vertices.len());
                vertices.iter().for_each(|v| put_vertex(out, v));
                put(out, indices);
            }
            Self::Geometry { id, bounds, lods } => {
                out.push(2);
                put(out, id);
                put(out, &bounds.min);
                put(out, &bounds.max);
                put_length(out, lods.len());
                for (distance, batch) in lods {
                    put(out, distance);
                    put(out, batch);
                }
            }
            Self::EndFrame(frame) => {
                out.push(3);
                put_length(out, frame.lines.len());
                for line in &frame.lines {
                    put(out, &line.from);
                    put(out, &line.to);
                    put(out, &line.color);
                }
                put_length(out, frame.triangles.len());
                for triangle in &frame.triangles {
                    put(out, &triangle.vertices);
                    put(out, &triangle.color);
                    put(out, &(triangle.cast_shadow as u32));
                }
                put_length(out, frame.texts.len());
                for text in &frame.texts {
                    put(out, &text.position);
                    put(out, &text.text);
                    put(out, &text.color);
                    put(out, &text.height);
                }
                put_length(out, frame.geometries.len());
                for geometry in &frame.geometries {
                    put(out, &geometry.model_matrix);
                    put(out, &geometry.model_color);
                    put(out, &geometry.geometry_id);
                    put(out, &(geometry.cull_mode as u32));
                    put(out, &(geometry.cast_shadow as u32));
                    put(out, &(geometry.draw_mode as u32));
                }
            }
        }
    }
}

/// The data of a batch of the recorder.
struct BatchNumber(u32);

#[derive(Default)]
struct State {
    bytes: Vec<u8>,
    num_batches: u32,
    /// From [`Geometry::id`](crate::Geometry::id) to the number in the file. The geometry itself is not kept; C++
    /// keeps it until the recorder is destroyed.
    geometries: UnorderedMap<u64, u32>,
    frame: Frame,
}

/// A renderer that records what is drawn, to be played back by [`DebugRendererPlayback`](crate::DebugRendererPlayback).
///
/// C++ writes to a stream while it holds its lock. Here the bytes are collected, and [`take_bytes`](Self::take_bytes)
/// gives them away: no code of the user runs under the lock. They are always whole commands.
///
/// [`Default`] makes a recorder that has not made the predefined shapes yet: a playback into it gives the numbers of
/// the file again.
#[derive(Default)]
pub struct DebugRendererRecorder {
    base: DebugRendererBase,
    state: Mutex<State>,
}

impl DebugRendererRecorder {
    /// A recorder as that of C++: the batches of the predefined shapes are recorded first.
    pub fn new() -> Self {
        let recorder = Self::default();
        (&recorder as &dyn DebugRenderer).initialize();
        recorder
    }

    fn lock(&self) -> MutexGuard<'_, State> {
        self.state.lock().unwrap_or_else(PoisonError::into_inner)
    }

    /// Ends the frame. As in C++ this does not call `next_frame` of the renderer.
    pub fn end_frame(&self) {
        let mut state = self.lock();
        let frame = std::mem::take(&mut state.frame);
        Command::EndFrame(frame).write(&mut state.bytes);
    }

    /// The bytes that were recorded since the last call, to be appended to the file.
    pub fn take_bytes(&self) -> Vec<u8> {
        std::mem::take(&mut self.lock().bytes)
    }

    fn batch(&self, command: impl FnOnce(u32) -> Command) -> Batch {
        let mut state = self.lock();
        state.num_batches += 1;
        let id = state.num_batches;
        command(id).write(&mut state.bytes);
        Batch::new(BatchNumber(id))
    }
}

impl DebugRenderer for DebugRendererRecorder {
    fn base(&self) -> &DebugRendererBase {
        &self.base
    }

    fn draw_line(&self, from: RVec3, to: RVec3, color: Color) {
        self.lock().frame.lines.push(RecordedLine { from, to, color });
    }

    fn draw_triangle(&self, vertices: [RVec3; 3], color: Color, cast_shadow: CastShadow) {
        self.lock().frame.triangles.push(RecordedTriangle { vertices, color, cast_shadow });
    }

    fn create_triangle_batch(&self, triangles: &[Triangle]) -> Batch {
        if triangles.is_empty() {
            return Batch::new(BatchNumber(0));
        }
        self.batch(|id| Command::Batch { id, triangles: triangles.to_vec() })
    }

    fn create_indexed_batch(&self, vertices: &[Vertex], indices: &[u32]) -> Batch {
        if vertices.is_empty() || indices.is_empty() {
            return Batch::new(BatchNumber(0));
        }
        self.batch(|id| Command::IndexedBatch { id, vertices: vertices.to_vec(), indices: indices.to_vec() })
    }

    /// A level of detail with a batch of another type of renderer is recorded as empty.
    fn draw_geometry_with_bounds(&self, instance: &GeometryInstance, geometry: &GeometryRef) {
        let mut state = self.lock();
        let new_id = state.geometries.len() as u32 + 1;
        let (&mut id, is_new) = state.geometries.try_emplace(geometry.id(), new_id);
        if is_new {
            let lods = geometry
                .lods
                .iter()
                .map(|lod| (lod.distance, lod.batch.downcast_ref::<BatchNumber>().map_or(0, |batch| batch.0)))
                .collect();
            Command::Geometry { id, bounds: geometry.bounds, lods }.write(&mut state.bytes);
        }
        state.frame.geometries.push(RecordedGeometry {
            model_matrix: instance.model_matrix,
            model_color: instance.model_color,
            geometry_id: id,
            cull_mode: instance.cull_mode,
            cast_shadow: instance.cast_shadow,
            draw_mode: instance.draw_mode,
        });
    }

    fn draw_text_3d(&self, position: RVec3, text: &str, color: Color, height: f32) {
        self.lock().frame.texts.push(RecordedText { position, text: text.to_owned(), color, height });
    }
}
