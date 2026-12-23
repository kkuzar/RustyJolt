// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `DebugRendererPlayback`, and the reading of a `.jor` file.
//!
//! The file is not trusted: a file that is cut or changed gives an error. The memory grows with the data that was
//! read, a count in the file does not allocate. C++ does not examine its input.

use crate::{
    Batch, CastShadow, Command, CullMode, DebugRenderer, DrawMode, Frame, Geometry, GeometryRef, Lod, RecordedGeometry,
    RecordedLine, RecordedText, RecordedTriangle, Triangle, Vertex,
};
use rustyjolt_core::UnorderedMap;
use rustyjolt_geometry::AABox;
use rustyjolt_stream::{BinaryState, StreamIn};
use std::io::{Error, ErrorKind, Read, Result};

fn invalid(message: &'static str) -> Error {
    Error::new(ErrorKind::InvalidData, message)
}

fn get<T: BinaryState + Default>(stream: &mut StreamIn) -> Result<T> {
    let mut value = T::default();
    value.restore_binary_state(stream)?;
    Ok(value)
}

/// A count and then that many elements. Each element reads at least one byte.
fn list<T>(stream: &mut StreamIn, mut element: impl FnMut(&mut StreamIn) -> Result<T>) -> Result<Vec<T>> {
    let count: u32 = get(stream)?;
    let mut elements = Vec::new();
    for _ in 0..count {
        elements.push(element(stream)?);
    }
    Ok(elements)
}

/// A C++ enum, which has 4 bytes.
fn choice<T: Copy, const N: usize>(stream: &mut StreamIn, values: [T; N]) -> Result<T> {
    let value: u32 = get(stream)?;
    values.get(value as usize).copied().ok_or_else(|| invalid("Unknown value of an enum"))
}

fn cast_shadow(stream: &mut StreamIn) -> Result<CastShadow> {
    choice(stream, [CastShadow::On, CastShadow::Off])
}

fn vertex(stream: &mut StreamIn) -> Result<Vertex> {
    let mut vertex = Vertex { position: get(stream)?, normal: get(stream)?, ..Vertex::default() };
    vertex.uv.x = get(stream)?;
    vertex.uv.y = get(stream)?;
    vertex.color = get(stream)?;
    Ok(vertex)
}

fn frame(stream: &mut StreamIn) -> Result<Frame> {
    // The fields are read in the order in which they are written here
    Ok(Frame {
        lines: list(stream, |s| Ok(RecordedLine { from: get(s)?, to: get(s)?, color: get(s)? }))?,
        triangles: list(stream, |s| {
            let vertices = [get(s)?, get(s)?, get(s)?];
            Ok(RecordedTriangle { vertices, color: get(s)?, cast_shadow: cast_shadow(s)? })
        })?,
        // A text that is not UTF-8 is read as Latin-1
        texts: list(stream, |s| {
            Ok(RecordedText { position: get(s)?, text: get(s)?, color: get(s)?, height: get(s)? })
        })?,
        geometries: list(stream, |s| {
            Ok(RecordedGeometry {
                model_matrix: get(s)?,
                model_color: get(s)?,
                geometry_id: get(s)?,
                cull_mode: choice(s, [CullMode::CullBackFace, CullMode::CullFrontFace, CullMode::Off])?,
                cast_shadow: cast_shadow(s)?,
                draw_mode: choice(s, [DrawMode::Solid, DrawMode::Wireframe])?,
            })
        })?,
    })
}

impl Command {
    /// Reads the next command of a `.jor` file, `None` at its end. Use a `BufReader` for a file.
    ///
    /// It is an error when the data ends inside a command or is not a command. An index of a batch is not examined
    /// against the other commands. A text that is not UTF-8 is read as Latin-1, so it is written again with other
    /// bytes.
    pub fn read(reader: &mut dyn Read) -> Result<Option<Self>> {
        let stream = &mut StreamIn::without_factory(reader);
        let kind = match get::<u8>(stream) {
            Err(error) if error.kind() == ErrorKind::UnexpectedEof => return Ok(None),
            kind => kind?,
        };
        Ok(Some(match kind {
            0 => {
                let id = get(stream)?;
                let triangles = list(stream, |s| Ok(Triangle { v: [vertex(s)?, vertex(s)?, vertex(s)?] }))?;
                Self::Batch { id, triangles }
            }
            1 => {
                let id = get(stream)?;
                let vertices = list(stream, vertex)?;
                let indices = list(stream, get::<u32>)?;
                // A renderer can use them to index the vertices
                if indices.iter().any(|&index| index as usize >= vertices.len()) {
                    return Err(invalid("Index without a vertex"));
                }
                Self::IndexedBatch { id, vertices, indices }
            }
            2 => {
                let id = get(stream)?;
                let bounds = AABox { min: get(stream)?, max: get(stream)? };
                let lods = list(stream, |s| Ok((get(s)?, get(s)?)))?;
                Self::Geometry { id, bounds, lods }
            }
            3 => Self::EndFrame(frame(stream)?),
            _ => return Err(invalid("Unknown command")),
        }))
    }
}

/// Reads the frames of a [`DebugRendererRecorder`](crate::DebugRendererRecorder) and draws them with another renderer.
///
/// As in C++ a geometry is drawn with `draw_geometry`, so the level of detail can be
/// another one than in the recorded program.
pub struct DebugRendererPlayback<'a> {
    renderer: &'a dyn DebugRenderer,
    batches: UnorderedMap<u32, Batch>,
    geometries: UnorderedMap<u32, GeometryRef>,
    frames: Vec<Frame>,
}

impl<'a> DebugRendererPlayback<'a> {
    /// The frames are drawn with `renderer`.
    pub fn new(renderer: &'a dyn DebugRenderer) -> Self {
        Self { renderer, batches: Default::default(), geometries: Default::default(), frames: Vec::new() }
    }

    /// Reads all commands and makes the batches with the renderer. Can be called again for more data.
    ///
    /// After an error the frames that were complete before it can still be drawn.
    pub fn parse(&mut self, reader: &mut dyn Read) -> Result<()> {
        while let Some(command) = Command::read(reader)? {
            match command {
                Command::Batch { id, triangles } => {
                    let batch = self.renderer.create_triangle_batch(&triangles);
                    self.batches.try_emplace(id, batch);
                }
                Command::IndexedBatch { id, vertices, indices } => {
                    let batch = self.renderer.create_indexed_batch(&vertices, &indices);
                    self.batches.try_emplace(id, batch);
                }
                Command::Geometry { id, bounds, lods } => {
                    let mut geometry = Geometry::new(bounds);
                    for (distance, batch) in lods {
                        geometry.lods.push(Lod { batch: self.batch(batch)?, distance });
                    }
                    let geometry = GeometryRef::new(geometry);
                    // The last one of a number is used, as in C++
                    let (entry, _) = self.geometries.try_emplace(id, geometry.clone());
                    *entry = geometry;
                }
                Command::EndFrame(frame) => {
                    if frame.geometries.iter().any(|g| self.geometries.find(&g.geometry_id).is_none()) {
                        return Err(invalid("Unknown geometry"));
                    }
                    self.frames.push(frame);
                }
            }
        }
        Ok(())
    }

    /// The recorder writes 0 for the empty batch and no command for it.
    fn batch(&self, id: u32) -> Result<Batch> {
        match self.batches.find(&id) {
            Some((_, batch)) => Ok(batch.clone()),
            None if id == 0 => Ok(self.renderer.create_triangle_batch(&[])),
            None => Err(invalid("Unknown batch")),
        }
    }

    /// The number of frames that were read.
    pub fn num_frames(&self) -> usize {
        self.frames.len()
    }

    /// Draws a frame.
    ///
    /// Panics when `frame` is not less than [`num_frames`](Self::num_frames).
    pub fn draw_frame(&self, frame: usize) {
        let (renderer, frame) = (self.renderer, &self.frames[frame]);
        frame.lines.iter().for_each(|l| renderer.draw_line(l.from, l.to, l.color));
        frame.triangles.iter().for_each(|t| renderer.draw_triangle(t.vertices, t.color, t.cast_shadow));
        frame.texts.iter().for_each(|t| renderer.draw_text_3d(t.position, &t.text, t.color, t.height));
        for g in &frame.geometries {
            // Present: `parse` keeps only frames whose geometries it knows
            if let Some((_, geometry)) = self.geometries.find(&g.geometry_id) {
                renderer.draw_geometry(
                    g.model_matrix,
                    g.model_color,
                    geometry,
                    g.cull_mode,
                    g.cast_shadow,
                    g.draw_mode,
                );
            }
        }
    }
}
