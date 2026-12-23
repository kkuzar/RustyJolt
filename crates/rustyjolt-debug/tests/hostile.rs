// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `.jor` files that are cut or changed give an error: no panic, no memory for a count, no endless loop.

use rustyjolt_debug::*;
use rustyjolt_geometry::AABox;
use rustyjolt_math::*;
use rustyjolt_testkit::Random;
use std::io::ErrorKind;
use std::sync::atomic::{AtomicUsize, Ordering};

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

fn bytes_of(commands: &[Command]) -> Vec<u8> {
    let mut bytes = Vec::new();
    commands.iter().for_each(|c| c.write(&mut bytes));
    bytes
}

/// A frame that draws one geometry.
fn draws(geometry_id: u32) -> Command {
    Command::EndFrame(Frame {
        geometries: vec![RecordedGeometry {
            model_matrix: RMat44::identity(),
            model_color: Color::WHITE,
            geometry_id,
            cull_mode: CullMode::Off,
            cast_shadow: CastShadow::On,
            draw_mode: DrawMode::Solid,
        }],
        ..Frame::default()
    })
}

/// The number of triangles that the frames of a file draw.
fn drawn(mut bytes: &[u8]) -> usize {
    #[derive(Default)]
    struct Count(AtomicUsize);
    impl SimpleOutput for Count {
        fn draw_line(&self, _: RVec3, _: RVec3, _: Color) {}
        fn draw_triangle(&self, _: [RVec3; 3], _: Color, _: CastShadow) {
            self.0.fetch_add(1, Ordering::Relaxed);
        }
        fn draw_text_3d(&self, _: RVec3, _: &str, _: Color, _: f32) {}
    }
    let target = DebugRendererSimple::new(Count::default());
    let mut playback = DebugRendererPlayback::new(&target);
    playback.parse(&mut bytes).unwrap();
    (0..playback.num_frames()).for_each(|f| playback.draw_frame(f));
    target.output.0.load(Ordering::Relaxed)
}

#[test]
fn cut_files() {
    let (bytes, ends) = file();
    assert_eq!(play(&bytes), (2, None));
    for length in 0..bytes.len() {
        let (frames, error) = play(&bytes[..length]);
        assert_eq!(error.is_none(), ends.contains(&length), "cut at {length}");
        assert!(error.is_none() || error == Some(ErrorKind::UnexpectedEof), "cut at {length}: {error:?}");
        // The first frame stays when the file is cut in the second one
        assert_eq!(frames, usize::from(length >= ends[ends.len() - 2]), "cut at {length}");
    }
}

#[test]
fn wrong_content() {
    let invalid = |bytes: &[u8]| assert_eq!(play(bytes).1, Some(ErrorKind::InvalidData), "{bytes:?}");
    let bounds = AABox::default();
    let geometry = |lods| Command::Geometry { id: 1, bounds, lods };

    invalid(&[4]);
    invalid(&bytes_of(&[geometry(vec![(1.0, 1)])]));
    // The empty batch needs no command
    assert_eq!(play(&bytes_of(&[geometry(vec![(1.0, 0)])])), (0, None));
    invalid(&bytes_of(&[geometry(vec![]), draws(2)]));
    assert_eq!(play(&bytes_of(&[geometry(vec![]), draws(1)])), (1, None));
    let indexed = |indices| Command::IndexedBatch { id: 1, vertices: vec![vertex(0.0); 3], indices };
    invalid(&bytes_of(&[indexed(vec![0, 1, 3])]));
    assert_eq!(play(&bytes_of(&[indexed(vec![0, 1, 2])])), (0, None));

    // The last three values of a frame with one geometry are its enums
    let frame = bytes_of(&[draws(1)]);
    for (from_end, too_large) in [(12, 3), (8, 2), (4, 2)] {
        let mut bytes = bytes_of(&[geometry(vec![])]);
        bytes.extend(&frame);
        let at = bytes.len() - from_end;
        bytes[at] = too_large;
        invalid(&bytes);
        bytes[at] = too_large - 1;
        assert_eq!(play(&bytes), (1, None));
    }
}

#[test]
fn huge_counts() {
    let (bytes, _) = file();
    for at in 0..bytes.len() - 3 {
        for count in [u32::MAX, 1 << 31, 1 << 24] {
            let mut changed = bytes.clone();
            changed[at..at + 4].copy_from_slice(&count.to_le_bytes());
            play(&changed);
        }
    }
    // Each kind of list, with nothing behind the count
    for prefix in [&[0, 1, 0, 0, 0][..], &[1, 1, 0, 0, 0], &[3]] {
        let mut file = prefix.to_vec();
        file.extend(u32::MAX.to_le_bytes());
        assert_eq!(play(&file), (0, Some(ErrorKind::UnexpectedEof)));
    }
}

/// As in C++ the number of indices need not be a multiple of 3: the rest is not drawn.
#[test]
fn rest_of_indices() {
    for indices in [vec![0], vec![0, 1], vec![0, 1, 2, 0], vec![0, 1, 2, 0, 1]] {
        let triangles = indices.len() / 3;
        let file = bytes_of(&[
            Command::IndexedBatch { id: 1, vertices: vec![vertex(0.0); 3], indices },
            Command::Geometry { id: 1, bounds: AABox::default(), lods: vec![(1.0, 1)] },
            draws(1),
        ]);
        assert_eq!(drawn(&file), triangles);
    }
}

/// A later geometry with the same number replaces the earlier one, as in C++.
#[test]
fn repeated_geometry_number() {
    let batch = |id, triangles| Command::Batch { id, triangles: vec![Triangle::default(); triangles] };
    let geometry = |batch| Command::Geometry { id: 1, bounds: AABox::default(), lods: vec![(1.0, batch)] };
    let file = bytes_of(&[batch(1, 1), batch(2, 2), geometry(1), geometry(2), draws(1)]);
    assert_eq!(drawn(&file), 2);
}

/// The recorder does not know the batches of another renderer: it records the empty batch.
#[test]
fn batch_of_another_renderer() {
    let other = DebugRendererSimple::new(Nothing);
    let batch = (&other as &dyn DebugRenderer).create_triangle_batch(&[Triangle::default()]);
    let geometry = GeometryRef::new(Geometry::with_batch(batch, AABox::default()));
    let recorder = DebugRendererRecorder::default();
    (&recorder as &dyn DebugRenderer).draw_geometry(
        RMat44::identity(),
        Color::WHITE,
        &geometry,
        CullMode::Off,
        CastShadow::On,
        DrawMode::Solid,
    );
    let bytes = recorder.take_bytes();
    let command = Command::read(&mut &bytes[..]).unwrap();
    assert!(matches!(command, Some(Command::Geometry { ref lods, .. }) if lods[0].1 == 0), "{command:?}");
}

/// An error of the reader is returned as it is, also between two commands.
#[test]
fn read_errors() {
    struct Broken;
    impl std::io::Read for Broken {
        fn read(&mut self, _: &mut [u8]) -> std::io::Result<usize> {
            Err(ErrorKind::BrokenPipe.into())
        }
    }
    assert_eq!(Command::read(&mut Broken).unwrap_err().kind(), ErrorKind::BrokenPipe);
}

#[test]
fn random_changes() {
    let (bytes, _) = file();
    let mut random = Random::new(1);
    let mut below = |n: usize| random.bits() as usize % n;
    for _ in 0..20_000 {
        let mut changed = bytes.clone();
        for _ in 0..=below(8) {
            let at = below(changed.len());
            match below(5) {
                0 => changed[at] ^= 1 << below(8),
                1 => changed[at] = below(256) as u8,
                2 => changed[at] = [0, 1, 2, 3, 4, 0x7f, 0x80, 0xff][below(8)],
                3 => {
                    let end = (at + below(64)).min(changed.len() - 1);
                    changed.drain(at..end);
                }
                _ => {
                    let part = changed[at..(at + below(64)).min(changed.len())].to_vec();
                    let to = below(changed.len());
                    changed.splice(to..to, part);
                }
            }
        }
        play(&changed);
    }
    for _ in 0..2_000 {
        let garbage: Vec<u8> = (0..below(200)).map(|_| below(256) as u8).collect();
        play(&garbage);
    }
}
