// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Plays recordings as a user does, but without a window.

#![cfg_attr(not(feature = "double-precision"), allow(clippy::useless_conversion))] // `RVec3` to `Vec3`

mod common;

use common::{new_picture, read};
use egui::{Context, Event, Modifiers, PointerButton, Pos2, RawInput, Rect, Shape, pos2};
use rustyjolt_core::JobSystemThreadPool;
use rustyjolt_debug::*;
use rustyjolt_geometry::AABox;
use rustyjolt_math::{Color, Float3, RMat44, RVec3, Vec3};
use rustyjolt_physics::BodyDrawSettings;
use rustyjolt_samples::{Keyboard, Runner};
use rustyjolt_testbed::{Drawing, Picture, Screen, Viewer, find_scene};
use rustyjolt_testkit::damaged;
use std::sync::Arc;
use winit::keyboard::KeyCode::{self, AltLeft, Comma, Escape, KeyO, KeyP, KeyR, KeyW, Period, ShiftLeft, ShiftRight};

const FRAMES: usize = 40;

/// Draws `FRAMES` frames of a sample with a renderer.
fn run<R: DebugRenderer + 'static>(name: &str, renderer: &Arc<R>, mut end_frame: impl FnMut(&Runner)) {
    let pool = JobSystemThreadPool::new(Some(0)).unwrap();
    let create = find_scene(name).unwrap().create().unwrap();
    let mut runner = Runner::new(create, pool.job_system(), renderer.clone()).unwrap_or_else(|error| panic!("{error}"));
    for frame in 0..FRAMES {
        runner.step(Keyboard::default(), |context| {
            let r = &*context.renderer;
            context.system.draw_bodies(&BodyDrawSettings::default(), r, None);
            r.draw_text_3d(RVec3::new(0.0, 3.0, 0.0), &format!("Frame {frame}"), Color::WHITE, 0.5);
            r.draw_triangle(
                [Vec3::zero(), Vec3::axis_x(), Vec3::axis_y()].map(RVec3::from),
                Color::RED,
                CastShadow::On,
            );
        });
        end_frame(&runner);
    }
}

fn picture_of(picture: &mut Picture, viewer: &Viewer) -> Vec<u8> {
    read(picture, |picture, texture| viewer.draw(picture, texture))
}

/// Presses keys together.
fn press(viewer: &mut Viewer, keys: &[KeyCode]) {
    keys.iter().for_each(|key| viewer.key(*key, true, false, false));
    keys.iter().for_each(|key| viewer.key(*key, false, false, false));
}

/// Runs frames, and returns the one that is there then.
fn frames(viewer: &mut Viewer, count: usize) -> usize {
    (0..count).for_each(|_| viewer.frame());
    viewer.current_frame()
}

/// The pictures of a file are those of the sample itself, forwards and backwards.
#[test]
fn pictures_are_those_of_the_sample() {
    let picture = &mut new_picture();
    for name in ["HelloWorld", "Pyramid"] {
        let recorder = Arc::new(DebugRendererRecorder::new());
        run(name, &recorder, |_| recorder.end_frame());
        let (drawing, file) = (Drawing::default(), recorder.take_bytes());
        let mut viewer = Viewer::new(&drawing, &mut &file[..]).unwrap();

        let (direct, mut frame, mut expected) = (Arc::new(Drawing::default()), 0, Vec::new());
        run(name, &direct, |runner| {
            if [0, FRAMES - 2, FRAMES - 1].contains(&frame) {
                (&*direct as &dyn DebugRenderer).draw_coordinate_system(RMat44::identity(), 1.0);
                viewer.camera = runner.camera;
                expected.push(read(picture, |p, t| p.draw(t, &direct, &runner.camera, RVec3::zero(), 1.0)));
            }
            frame += 1;
            direct.clear();
        });
        let [first, before_last, last] = &expected[..] else { panic!() };
        assert!(before_last != last && first != last, "{name}");

        assert!(picture_of(picture, &viewer) == *first, "{name}: the first frame");
        press(&mut viewer, &[ShiftLeft, Period]);
        assert_eq!(frames(&mut viewer, FRAMES + 5), FRAMES - 1);
        assert!(picture_of(picture, &viewer) == *last, "{name}: the last frame");
        press(&mut viewer, &[Comma]);
        assert!(picture_of(picture, &viewer) == *before_last, "{name}: one step back");
        press(&mut viewer, &[AltLeft, KeyW]);
        assert!(picture_of(picture, &viewer) != *before_last, "{name}: wireframe");
        press(&mut viewer, &[AltLeft, KeyW]);
        assert!(picture_of(picture, &viewer) == *before_last, "{name}: solid again");
        press(&mut viewer, &[KeyR]);
        assert!(picture_of(picture, &viewer) == *first, "{name}: restart");
    }
}

/// A file with `count` frames, each with one line.
fn lines(count: usize) -> Vec<u8> {
    let recorder = DebugRendererRecorder::new();
    for _ in 0..count {
        recorder.draw_line(RVec3::zero(), RVec3::one(), Color::WHITE);
        recorder.end_frame();
    }
    recorder.take_bytes()
}

#[test]
fn keys() {
    let (drawing, file) = (Drawing::default(), lines(10));
    let viewer = &mut Viewer::new(&drawing, &mut &file[..]).unwrap();
    // It starts with a pause
    assert_eq!(frames(viewer, 3), 0);
    press(viewer, &[KeyP]);
    assert_eq!(frames(viewer, 3), 3);
    press(viewer, &[ShiftRight, Comma]);
    assert_eq!(frames(viewer, 2), 1);
    assert_eq!(frames(viewer, 2), 0);
    press(viewer, &[ShiftRight, Period]);
    assert_eq!(frames(viewer, 5), 5);
    // Each step also makes a pause, and then P plays forwards
    for (key, next) in [(KeyO, 6), (Period, 7), (Comma, 6)] {
        press(viewer, &[ShiftLeft, Comma]);
        press(viewer, &[key]);
        assert_eq!(viewer.current_frame(), next);
        assert_eq!(frames(viewer, 3), next);
        press(viewer, &[KeyP]);
        assert_eq!(frames(viewer, 1), next + 1);
        press(viewer, &[KeyP, Comma]);
        assert_eq!(viewer.current_frame(), next);
    }
    // A key that stays down steps again, but does not switch the pause again
    viewer.key(Period, true, true, false);
    viewer.key(KeyP, true, true, false);
    assert_eq!(frames(viewer, 3), 7);
    // It was down before the window became active
    viewer.key(KeyR, true, false, true);
    assert_eq!(viewer.current_frame(), 7);
    press(viewer, &[KeyP, KeyR]);
    assert_eq!(frames(viewer, 3), 0);
    press(viewer, &[Comma]);
    assert_eq!(viewer.current_frame(), 0);

    assert!(viewer.has_menu());
    press(viewer, &[Escape]);
    assert!(!viewer.has_menu());
    let start = viewer.camera.pos;
    viewer.key(KeyW, true, false, false);
    frames(viewer, 60);
    let way = Vec3::from(viewer.camera.pos - start);
    assert!((way - 20.0 * viewer.camera.forward).length() < 0.01, "{way:?}");
    viewer.release_keys();
    let pos = viewer.camera.pos;
    frames(viewer, 1);
    assert_eq!(viewer.camera.pos, pos);
}

/// Shows the menu, with events, and returns the texts and where they are.
fn menu(context: &Context, viewer: &mut Viewer, events: Vec<Event>) -> Vec<(String, Pos2)> {
    let screen_rect = Some(Rect::from_min_max(Pos2::ZERO, pos2(1000.0, 1000.0)));
    let output = context.run_ui(RawInput { screen_rect, events, ..Default::default() }, |ui| viewer.menu(ui));
    let mut texts = Vec::new();
    for shape in &output.shapes {
        if let Shape::Text(text) = &shape.shape {
            texts.push((text.galley.text().to_string(), text.pos + 0.5 * text.galley.size()));
        }
    }
    output.drop_without_applying_deltas();
    texts
}

fn click(context: &Context, viewer: &mut Viewer, find: impl Fn(&(String, Pos2)) -> bool) {
    menu(context, viewer, Vec::new()); // The first pass can only measure
    let texts = menu(context, viewer, Vec::new());
    let pos = texts.iter().find(|text| find(text)).unwrap_or_else(|| panic!("{texts:?}")).1;
    for pressed in [true, false] {
        let (button, modifiers) = (PointerButton::Primary, Modifiers::NONE);
        let events = vec![Event::PointerMoved(pos), Event::PointerButton { pos, button, pressed, modifiers }];
        menu(context, viewer, events);
    }
}

#[test]
fn menu_does_the_same_as_the_keys() {
    let (drawing, file) = (Drawing::default(), lines(10));
    let viewer = &mut Viewer::new(&drawing, &mut &file[..]).unwrap();
    let context = &Context::default();
    for (button, next, after_two_frames) in [
        ("Step Forward (.)", 1, 1),
        ("Play Forward (Shift+.)", 1, 3),
        ("Step Back (,)", 2, 2),
        ("Pause (P)", 2, 4),
        ("Play Reverse (Shift+,)", 4, 2),
        ("Restart (R)", 0, 0),
    ] {
        click(context, viewer, |text| text.0 == button);
        assert_eq!(viewer.current_frame(), next, "{button}");
        assert_eq!(frames(viewer, 2), after_two_frames, "{button}");
    }

    // The numbers of the sliders: a click starts to edit them
    for (name, number) in [("Frame", "9"), ("Frames per Second", "30")] {
        let pos = menu(context, viewer, Vec::new()).iter().find(|text| text.0 == name).unwrap().1;
        click(context, viewer, |text| (text.1.y - pos.y).abs() < 2.0 && text.1.x < pos.x);
        menu(context, viewer, vec![Event::Text(number.into())]);
        let (key, modifiers) = (egui::Key::Enter, Modifiers::NONE);
        menu(context, viewer, vec![Event::Key { key, physical_key: None, pressed: true, repeat: false, modifiers }]);
    }
    assert_eq!(frames(viewer, 2), 9);
    assert_eq!(viewer.delta_time(), 1.0 / 30.0);
    press(viewer, &[Escape]);
    assert!(menu(context, viewer, Vec::new()).is_empty());
}

/// The bytes that C++ wrote. The golden file has them as words, after their number.
#[test]
fn file_of_cpp() {
    let precision = if cfg!(feature = "double-precision") { "d" } else { "f" };
    let path = format!("{}/../../golden/{precision}/debug.jor.jgv", env!("CARGO_MANIFEST_DIR"));
    let bytes = std::fs::read(path).unwrap();
    let words: Vec<u32> = bytes.as_chunks::<4>().0.iter().map(|word| u32::from_le_bytes(*word)).collect();
    // After two words: the length of the name of the first function, the name, and the number of its records
    assert_eq!(words[2..4], [4, u32::from_le_bytes(*b"file")]);
    assert!(words[4] > 0);
    let picture = &mut new_picture();
    let mut at = 5;
    for _ in 0..words[4] {
        // A record: the sizes of the input and the output, then both
        let output = at + 2 + words[at] as usize;
        let file: Vec<u8> = words[output + 1..].iter().flat_map(|word| word.to_le_bytes()).collect();
        let file = &file[..words[output] as usize];
        at = output + words[at + 1] as usize;

        let drawing = Drawing::default();
        let mut viewer = Viewer::new(&drawing, &mut &file[..]).unwrap();
        let mut reader = file;
        let commands = std::iter::from_fn(|| Command::read(&mut reader).unwrap());
        let num_frames = commands.filter(|command| matches!(command, Command::EndFrame(_))).count();
        for frame in 0..num_frames {
            assert_eq!(viewer.current_frame(), frame);
            picture_of(picture, &viewer);
            press(&mut viewer, &[Period]);
        }
        assert_eq!(viewer.current_frame(), num_frames - 1);
    }
}

fn error(file: &[u8]) -> String {
    Viewer::new(&Drawing::default(), &mut &file[..]).err().expect("an error").to_string()
}

fn bytes(commands: &[Command]) -> Vec<u8> {
    let mut bytes = Vec::new();
    commands.iter().for_each(|command| command.write(&mut bytes));
    bytes
}

#[test]
fn files_without_frames_and_too_large_frames() {
    assert_eq!(error(&[]), "No frames");
    assert_eq!(error(&lines(0)), "No frames");
    // A cut file shows its complete frames
    let (one, two) = (lines(1), lines(2));
    error(&one[..one.len() - 1]);
    let drawing = Drawing::default();
    let mut viewer = Viewer::new(&drawing, &mut &two[..two.len() - 1]).unwrap();
    press(&mut viewer, &[Period]);
    assert_eq!(viewer.current_frame(), 0);

    let text = |length| {
        let text = RecordedText { position: RVec3::zero(), text: "W".repeat(length), color: Color::WHITE, height: 1.0 };
        Command::EndFrame(Frame { texts: vec![text], ..Default::default() })
    };
    let empty = Command::EndFrame(Frame::default());
    assert_eq!(error(&bytes(&[empty.clone(), text(1 << 20), empty])), "Frame 1 is too large or has a wrong matrix");
    assert_eq!(error(&bytes(&[text(69_906)])), "Frame 0 is too large or has a wrong matrix");
    // The longest text that is allowed
    let (drawing, file) = (Drawing::default(), bytes(&[text(69_905)]));
    picture_of(&mut new_picture(), &Viewer::new(&drawing, &mut &file[..]).unwrap());

    let geometries = |count, num_lods, num_indices| {
        let geometry = RecordedGeometry {
            model_matrix: RMat44::identity(),
            model_color: Color::WHITE,
            geometry_id: 1,
            cull_mode: CullMode::Off,
            cast_shadow: CastShadow::On,
            draw_mode: DrawMode::Solid,
        };
        bytes(&[
            Command::IndexedBatch { id: 1, vertices: vec![Vertex::default()], indices: vec![0; num_indices] },
            Command::Geometry { id: 1, bounds: AABox::default(), lods: vec![(1.0, 1); num_lods] },
            Command::EndFrame(Frame { geometries: vec![geometry; count], ..Default::default() }),
        ])
    };
    // Many levels, a mesh with more than 256 MiB, and many geometries with a large mesh
    for (count, num_lods, num_indices) in [(1, 65, 3), (1, 1, 7_456_541), (1000, 1, 1_000_000)] {
        assert_eq!(error(&geometries(count, num_lods, num_indices)), "Frame 0 is too large or has a wrong matrix");
    }
    Viewer::new(&Drawing::default(), &mut &geometries(900, 64, 1_000_000)[..]).unwrap();
}

/// Each damaged file gives an error, or frames that can be drawn.
#[test]
fn damaged_files() {
    let recorder = DebugRendererRecorder::default();
    let r: &dyn DebugRenderer = &recorder;
    let v = [0.0, 1.0, 2.0].map(|x| Vertex {
        position: Float3::new(x, x * x, 0.0),
        color: Color::WHITE,
        ..Vertex::default()
    });
    let mut geometry = Geometry::new(AABox::new(Vec3::zero(), Vec3::one()));
    geometry.lods = vec![
        Lod { batch: r.create_triangle_batch(&[Triangle { v }]), distance: 1.0 },
        Lod { batch: r.create_indexed_batch(&v, &[0, 1, 2]), distance: 2.0 },
    ];
    let geometry = GeometryRef::new(geometry);
    for draw_mode in [DrawMode::Solid, DrawMode::Wireframe] {
        r.draw_line(RVec3::zero(), RVec3::one(), Color::WHITE);
        r.draw_triangle([RVec3::zero(), RVec3::one(), RVec3::zero()], Color::WHITE, CastShadow::Off);
        r.draw_text_3d(RVec3::zero(), "text\n~\u{e9}", Color::WHITE, 1.0);
        r.draw_geometry(RMat44::identity(), Color::WHITE, &geometry, CullMode::Off, CastShadow::On, draw_mode);
        recorder.end_frame();
    }
    let file = recorder.take_bytes();
    let picture = &mut new_picture();
    let mut num_played = 0;
    damaged("viewer", &file, |mut file| {
        let drawing = Drawing::default();
        if let Ok(mut viewer) = Viewer::new(&drawing, &mut file) {
            num_played += 1;
            picture_of(picture, &viewer);
            press(&mut viewer, &[Period]);
            picture_of(picture, &viewer);
        }
    });
    assert!(num_played > 20, "{num_played}");
}
