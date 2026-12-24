// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Damaged copies of a `.jor` file: an error, or frames that can be drawn.

use rustyjolt_debug::*;
use rustyjolt_geometry::AABox;
use rustyjolt_math::*;
use rustyjolt_testkit::damaged;
use std::io::ErrorKind;

struct Nothing;

impl SimpleOutput for Nothing {
    fn draw_line(&self, _: RVec3, _: RVec3, _: Color) {}
    fn draw_text_3d(&self, _: RVec3, _: &str, _: Color, _: f32) {}
}

fn vertex(x: f32) -> Vertex {
    Vertex { position: Float3::new(x, 1.0, 2.0), color: Color::WHITE, ..Vertex::default() }
}

/// A file with every command and every list, and the lengths at which a command ends.
fn file() -> (Vec<u8>, Vec<usize>) {
    let recorder = DebugRendererRecorder::default();
    let r: &dyn DebugRenderer = &recorder;
    let triangles = r.create_triangle_batch(&[Triangle { v: [vertex(0.0), vertex(1.0), vertex(2.0)] }]);
    let indexed = r.create_indexed_batch(&[vertex(3.0), vertex(4.0)], &[0, 1, 0]);
    let mut geometry = Geometry::new(AABox::new(Vec3::replicate(-1.0), Vec3::replicate(1.0)));
    geometry.lods =
        vec![Lod { batch: triangles, distance: 1.0 }, Lod { batch: r.create_indexed_batch(&[], &[]), distance: 2.0 }];
    let geometry = GeometryRef::new(geometry);
    let other = GeometryRef::new(Geometry::with_batch(indexed, geometry.bounds));
    for _ in 0..2 {
        r.draw_line(RVec3::zero(), RVec3::one(), Color::WHITE);
        r.draw_triangle([RVec3::zero(), RVec3::one(), RVec3::zero()], Color::WHITE, CastShadow::Off);
        r.draw_text_3d(RVec3::zero(), "text", Color::WHITE, 1.0);
        for g in [&geometry, &other] {
            r.draw_geometry(RMat44::identity(), Color::WHITE, g, CullMode::Off, CastShadow::On, DrawMode::Solid);
        }
        recorder.end_frame();
    }
    let bytes = recorder.take_bytes();
    let (mut reader, mut ends) = (&bytes[..], vec![0]);
    while Command::read(&mut reader).unwrap().is_some() {
        ends.push(bytes.len() - reader.len());
    }
    (bytes, ends)
}

/// Plays a file and draws all frames that it gives. Returns their number and the error.
fn play(mut bytes: &[u8]) -> (usize, Option<ErrorKind>) {
    let target = DebugRendererSimple::new(Nothing);
    target.set_camera_pos(RVec3::zero());
    let mut playback = DebugRendererPlayback::new(&target);
    let error = playback.parse(&mut bytes).err().map(|e| e.kind());
    (0..playback.num_frames()).for_each(|f| playback.draw_frame(f));
    (playback.num_frames(), error)
}

#[test]
fn recorder_file() {
    let (bytes, _) = file();
    damaged("jor", &bytes, |data| {
        play(data);
        let mut reader = data;
        while let Ok(Some(command)) = Command::read(&mut reader) {
            command.write(&mut Vec::new());
        }
    });
}
