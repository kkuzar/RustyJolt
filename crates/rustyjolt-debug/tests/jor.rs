// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `.jor` files in both directions, and the simple renderer, bit by bit against C++. The module is
//! `oracle/src/Jor.cpp`.

mod common;

use common::{color, matrix, point};
use rustyjolt_core::{HASH_SEED, hash_bytes};
use rustyjolt_debug::*;
use rustyjolt_geometry::AABox;
use rustyjolt_math::*;
use rustyjolt_testkit::{Golden, In, Out};
use std::sync::Mutex;

fn recorder_without_shapes_at_start() -> DebugRendererRecorder {
    let recorder = DebugRendererRecorder::new();
    recorder.take_bytes();
    recorder
}

/// Reads all commands and writes them again.
fn rewrite(bytes: &[u8]) -> Vec<u8> {
    let mut reader = bytes;
    let mut out = Vec::new();
    while let Some(command) = Command::read(&mut reader).unwrap() {
        command.write(&mut out);
    }
    out
}

fn play(bytes: &[u8]) -> Vec<u8> {
    let target = recorder_without_shapes_at_start();
    let mut playback = DebugRendererPlayback::new(&target);
    playback.parse(&mut &bytes[..]).unwrap();
    for frame in 0..playback.num_frames() {
        playback.draw_frame(frame);
        target.end_frame();
    }
    target.take_bytes()
}

fn hash(o: &mut Out, bytes: &[u8]) {
    o.u32(bytes.len() as u32);
    o.u64(hash_bytes(bytes, HASH_SEED));
}

/// Rust writes the bytes of C++, reads them and writes them again, and plays them as C++ does.
fn file(i: &mut In, o: &mut Out) {
    let source = recorder_without_shapes_at_start();
    common::scenario(i, &source);
    let bytes = source.take_bytes();
    o.u32(bytes.len() as u32);
    for chunk in bytes.chunks(4) {
        let mut word = [0; 4];
        word[..chunk.len()].copy_from_slice(chunk);
        o.u32(u32::from_le_bytes(word));
    }
    assert_eq!(rewrite(&bytes), bytes);
    hash(o, &play(&bytes));
}

fn shapes(i: &mut In, o: &mut Out) {
    let source = DebugRendererRecorder::new();
    let r: &dyn DebugRenderer = &source;
    for _ in 0..i.i32() {
        let matrix = matrix(i);
        let (a, b) = (i.f32(), i.f32());
        let color = color(i);
        let shadow = [CastShadow::On, CastShadow::Off][i.i32() as usize];
        let mode = [DrawMode::Solid, DrawMode::Wireframe][i.i32() as usize];
        match i.i32() {
            0 => r.draw_box(&AABox::new(Vec3::replicate(-a), Vec3::replicate(b)), color, shadow, mode),
            1 => r.draw_sphere(matrix.get_translation(), a, color, shadow, mode),
            2 => r.draw_capsule(matrix, a, b, color, shadow, mode),
            _ => r.draw_cylinder(matrix, a, b, color, shadow, mode),
        }
    }
    source.end_frame();
    let bytes = source.take_bytes();
    hash(o, &bytes);
    assert_eq!(rewrite(&bytes), bytes);
    hash(o, &play(&bytes));
}

/// Logs what the simple renderer draws.
#[derive(Default)]
struct Log {
    /// Triangles go to the default, which draws lines.
    lines: bool,
    words: Mutex<(Vec<u32>, u32)>,
}

impl Log {
    fn push(&self, kind: u32, points: &[RVec3], rest: &[u32]) {
        let mut log = self.words.lock().unwrap();
        log.1 += 1;
        log.0.push(kind);
        for point in points {
            for i in 0..3 {
                let v = point[i];
                #[cfg(not(feature = "double-precision"))]
                log.0.push(if v.is_nan() { 0x7fc0_0000 } else { v.to_bits() });
                #[cfg(feature = "double-precision")]
                {
                    let bits = if v.is_nan() { 0x7ff8_0000_0000_0000 } else { v.to_bits() };
                    log.0.extend([bits as u32, (bits >> 32) as u32]);
                }
            }
        }
        log.0.extend_from_slice(rest);
    }
}

struct Simple(Log);

impl SimpleOutput for Simple {
    fn draw_line(&self, from: RVec3, to: RVec3, color: Color) {
        self.0.push(1, &[from, to], &[color.get_u32()]);
    }

    fn draw_triangle(&self, vertices: [RVec3; 3], color: Color, cast_shadow: CastShadow) {
        if self.0.lines {
            let [v1, v2, v3] = vertices;
            self.draw_line(v1, v2, color);
            self.draw_line(v2, v3, color);
            self.draw_line(v3, v1, color);
        } else {
            self.0.push(2, &vertices, &[color.get_u32(), cast_shadow as u32]);
        }
    }

    fn draw_text_3d(&self, _: RVec3, _: &str, _: Color, _: f32) {}
}

fn simple(i: &mut In, o: &mut Out) {
    let lines = i.i32() != 0;
    let r = DebugRendererSimple::new(Simple(Log { lines, ..Log::default() }));
    if i.i32() != 0 {
        r.set_camera_pos(point(i));
    }
    common::simple_scenario(i, &r);
    let log = r.output.0.words.lock().unwrap();
    o.u32(log.1);
    let bytes: Vec<u8> = log.0.iter().flat_map(|w| w.to_le_bytes()).collect();
    o.u64(hash_bytes(&bytes, HASH_SEED));
}

#[test]
fn jor() {
    let golden = Golden::load("debug.jor");
    golden.check("file", file);
    golden.check("shapes", shapes);
    golden.check("simple", simple);
}

/// Only the edges of a triangle, when the output has no own version.
#[test]
fn simple_default_draws_edges() {
    #[derive(Default)]
    struct Lines(Mutex<Vec<(RVec3, RVec3)>>);
    impl SimpleOutput for Lines {
        fn draw_line(&self, from: RVec3, to: RVec3, _: Color) {
            self.0.lock().unwrap().push((from, to));
        }
        fn draw_text_3d(&self, _: RVec3, _: &str, _: Color, _: f32) {}
    }

    let r = DebugRendererSimple::new(Lines::default());
    let [a, b, c] = [1.0, 2.0, 3.0].map(|x| RVec3::new(x, 0.0, 0.0));
    (&r as &dyn DebugRenderer).draw_triangle([a, b, c], Color::WHITE, CastShadow::On);
    assert_eq!(*r.output.0.lock().unwrap(), [(a, b), (b, c), (c, a)]);
}

/// As in C++ an empty batch has number 0 and no command. `take_hash` is the hash of the bytes that are taken.
#[test]
fn empty_batches_and_hash() {
    let recorder = DebugRendererRecorder::default();
    let r: &dyn DebugRenderer = &recorder;
    r.create_triangle_batch(&[]);
    r.create_indexed_batch(&[], &[0]);
    r.create_indexed_batch(&[Vertex::default()], &[]);
    assert_eq!(recorder.take_bytes(), []);
    r.create_triangle_batch(&[Triangle::default()]);
    recorder.end_frame();
    let bytes = recorder.take_bytes();
    assert_eq!(bytes[..5], [0, 1, 0, 0, 0]);
    let mut again = &bytes[..];
    while let Some(command) = Command::read(&mut again).unwrap() {
        if let Command::EndFrame(_) = command {
            recorder.end_frame();
        }
    }
    let end = recorder.take_bytes();
    recorder.end_frame();
    assert_eq!(recorder.take_hash(), hash_bytes(&end, HASH_SEED));
    assert_eq!(recorder.take_hash(), HASH_SEED);
}

/// Several threads draw and end frames while the bytes are taken: every part is made of whole commands, and no line or
/// geometry is lost.
#[test]
fn threads() {
    const THREADS: usize = 4;
    const DRAWS: usize = 500;
    let recorder = DebugRendererRecorder::new();
    let shared = GeometryRef::new(Geometry::new(AABox::default()));
    let mut parts = vec![recorder.take_bytes()];
    std::thread::scope(|scope| {
        let threads: Vec<_> = (0..THREADS)
            .map(|_| {
                scope.spawn(|| {
                    let r: &dyn DebugRenderer = &recorder;
                    for n in 0..DRAWS {
                        r.draw_line(RVec3::zero(), RVec3::zero(), Color::WHITE);
                        r.draw_geometry(
                            RMat44::identity(),
                            Color::WHITE,
                            &shared,
                            CullMode::Off,
                            CastShadow::On,
                            DrawMode::Solid,
                        );
                        r.draw_box(&AABox::default(), Color::WHITE, CastShadow::On, DrawMode::Solid);
                        let own = Geometry::with_batch(r.create_triangle_batch(&[Triangle::default()]), shared.bounds);
                        r.draw_geometry(
                            RMat44::identity(),
                            Color::WHITE,
                            &GeometryRef::new(own),
                            CullMode::Off,
                            CastShadow::On,
                            DrawMode::Solid,
                        );
                        if n % 50 == 0 {
                            recorder.end_frame();
                        }
                    }
                })
            })
            .collect();
        let mut total = 0;
        while threads.iter().any(|t| !t.is_finished()) {
            let part = recorder.take_bytes();
            total += part.len();
            // Far more than all draws together: the bytes are given away once
            assert!(total < 1 << 24);
            parts.push(part);
        }
    });
    recorder.end_frame();
    parts.push(recorder.take_bytes());

    // Each part alone is a list of whole commands
    let (mut lines, mut geometries, mut defined, mut batches) = (0, 0, 0, 0);
    let mut all = Vec::new();
    for part in &parts {
        let mut reader = &part[..];
        while let Some(command) = Command::read(&mut reader).unwrap() {
            match command {
                Command::EndFrame(frame) => {
                    lines += frame.lines.len();
                    geometries += frame.geometries.len();
                    assert!(frame.geometries.iter().all(|g| g.geometry_id <= defined));
                }
                Command::Geometry { id, lods, .. } => {
                    defined += 1;
                    assert_eq!(id, defined);
                    assert!(lods.iter().all(|lod| lod.1 <= batches));
                }
                Command::Batch { id, .. } | Command::IndexedBatch { id, .. } => {
                    batches += 1;
                    assert_eq!(id, batches);
                }
            }
        }
        all.extend_from_slice(part);
    }
    assert_eq!(lines, THREADS * DRAWS);
    assert_eq!(geometries, 3 * THREADS * DRAWS);
    let target = DebugRendererRecorder::default();
    DebugRendererPlayback::new(&target).parse(&mut &all[..]).unwrap();
}
