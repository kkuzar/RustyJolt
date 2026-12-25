// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Uses the menu and the keys as a user does, but without a window.

#![cfg_attr(not(feature = "double-precision"), allow(clippy::useless_conversion))] // `RVec3` to `Vec3`

mod common;

use common::{SIZE, new_picture, read};
use egui::{Context, Event, FullOutput, Modifiers, PointerButton, Pos2, RawInput, Rect, Shape, pos2};
use rustyjolt_core::JobSystemThreadPool;
use rustyjolt_debug::DebugRendererRecorder;
use rustyjolt_math::{JPH_PI, RVec3, Vec3};
use rustyjolt_physics::*;
use rustyjolt_samples::{CATEGORIES, CameraState, Key, Keyboard, Runner, check};
use rustyjolt_testbed::{MenuPicture, Testbed, find_scene, look, turn};
use std::sync::Arc;
use wgpu::TextureFormat;
use winit::keyboard::KeyCode;

/// The menu on a screen that is high enough for all lines.
struct Menu {
    context: Context,
    testbed: Testbed,
    // Its threads run the jobs of the testbed
    _pool: JobSystemThreadPool,
}

impl Menu {
    fn new(name: &str) -> Self {
        let pool = JobSystemThreadPool::new(Some(2)).unwrap();
        let mut testbed =
            Testbed::new(find_scene(name).unwrap(), pool.job_system()).unwrap_or_else(|error| panic!("{error}"));
        testbed.paused = true;
        let context = Context::default();
        // Headers open at once
        context.all_styles_mut(|style| style.animation_time = 0.0);
        Self { context, testbed, _pool: pool }
    }

    fn run(&mut self, size: Pos2, events: Vec<Event>) -> FullOutput {
        let input = RawInput { screen_rect: Some(Rect::from_min_max(Pos2::ZERO, size)), events, ..Default::default() };
        self.context.run_ui(input, |ui| self.testbed.menu(ui))
    }

    /// The texts and where they are.
    fn texts(&mut self) -> Vec<(String, Pos2)> {
        let mut texts = Vec::new();
        // The first pass can only measure
        for _ in 0..2 {
            let output = self.run(pos2(1000.0, 9000.0), Vec::new());
            texts.clear();
            for shape in &output.shapes {
                if let Shape::Text(text) = &shape.shape {
                    texts.push((text.galley.text().to_string(), text.pos + 0.5 * text.galley.size()));
                }
            }
            output.drop_without_applying_deltas();
        }
        texts
    }

    /// Clicks on the last line with this text: the title of the sample can be the same.
    fn click(&mut self, text: &str) {
        let texts = self.texts();
        let pos = texts.iter().rfind(|line| line.0 == text).unwrap_or_else(|| panic!("no {text} in {texts:?}")).1;
        for pressed in [true, false] {
            let (button, modifiers) = (PointerButton::Primary, Modifiers::NONE);
            let events = vec![Event::PointerMoved(pos), Event::PointerButton { pos, button, pressed, modifiers }];
            self.run(pos2(1000.0, 9000.0), events).drop_without_applying_deltas();
        }
    }

    fn has(&mut self, text: &str) -> bool {
        self.texts().iter().any(|line| line.0.contains(text))
    }

    fn press(&mut self, keys: &[KeyCode]) {
        keys.iter().for_each(|key| self.testbed.key(*key, true));
        keys.iter().for_each(|key| self.testbed.key(*key, false));
    }

    fn state(&self) -> Vec<u8> {
        state(&self.testbed.scene.as_ref().unwrap().runner)
    }

    fn bodies(&self) -> usize {
        self.testbed.scene.as_ref().unwrap().runner.context().system.get_bodies().len()
    }
}

fn state(runner: &Runner) -> Vec<u8> {
    let mut state = StateRecorder::default();
    runner.save_state(&mut state).unwrap();
    state.get_data().to_vec()
}

/// Selects each sample, and runs a frame of it.
#[test]
fn all_samples() {
    // `LoadSnapshotTest` and `HairTest` read files from the current folder. No other test here uses it
    let folder = std::path::Path::new(env!("CARGO_TARGET_TMPDIR")).join("all_samples");
    std::fs::create_dir_all(&folder).unwrap();
    std::env::set_current_dir(folder).unwrap();
    let _ = std::fs::remove_file("snapshot.bin");
    check::prepare("HairTest").unwrap();

    let mut menu = Menu::new("SimpleTest");
    menu.click("Select Test");
    let mut count = 0;
    for category in CATEGORIES {
        menu.click(category.name);
        for entry in category.samples {
            if entry.class == "LoadSnapshotTest" {
                // There is no file yet
                menu.click(entry.title);
                assert!(menu.testbed.scene.is_none() && menu.has("Cannot start: snapshot.bin"));
                menu.testbed.start(find_scene("SimpleTest").unwrap());
                menu.click("Take And Reload Snapshot");
                assert!(menu.bodies() > 1);
            } else {
                menu.click(entry.title);
            }
            assert!(menu.testbed.scene.is_some(), "{}", entry.class);
            // The title is a line of the list and the first line of the menu
            assert!(menu.texts().iter().filter(|line| line.0 == entry.title).count() > 1, "{}", entry.class);
            assert!(menu.has(entry.description));
            menu.click("Step (O)");
            count += 1;
        }
        menu.click(category.name);
    }
    assert_eq!(count, 145);
}

/// All settings of a sample are in the menu. This one starts the sample again, with one more body.
#[test]
fn settings() {
    let mut menu = Menu::new("CharacterVirtualTest");
    let settings = menu.testbed.scene.as_mut().unwrap().runner.settings();
    let names: Vec<_> = settings.into_iter().map(|setting| setting.name).collect();
    assert!(names.len() > 15 && names.iter().all(|name| menu.has(name)));
    let bodies = menu.bodies();
    for expected in [bodies + 1, bodies] {
        menu.click("Create Inner Body");
        assert_eq!(menu.bodies(), expected);
        // Also after a new start
        menu.press(&[KeyCode::KeyR]);
        assert_eq!(menu.bodies(), expected);
    }
}

#[test]
fn keys_of_the_testbed() {
    let mut menu = Menu::new("SimpleTest");
    let start = menu.state();
    menu.press(&[KeyCode::KeyO]);
    let step = menu.state();
    assert!(start != step && menu.testbed.paused);
    menu.testbed.frame();
    assert!(menu.state() == step);
    menu.press(&[KeyCode::KeyP]);
    menu.testbed.frame();
    assert!(menu.state() != step && !menu.testbed.paused);
    menu.press(&[KeyCode::KeyR]);
    assert!(menu.state() == start);

    let bodies = menu.bodies();
    menu.press(&[KeyCode::KeyB]);
    assert_eq!(menu.bodies(), bodies + 1);

    menu.press(&[KeyCode::Escape]);
    assert!(!menu.has("Select Test"));
    menu.press(&[KeyCode::Escape]);
    assert!(menu.has("Select Test") && menu.has("Simple"));
    menu.press(&[KeyCode::KeyN]);
    assert!(menu.has("Stack"));

    // After the last one, which cannot start without its file
    menu.testbed.start(find_scene("LoadSnapshotTest").unwrap());
    menu.press(&[KeyCode::KeyN]);
    assert!(menu.has("Very basic test"));
}

/// The keys of C++ for the drawing, each twice. The check box in the menu shows the same value.
#[test]
fn keys_of_the_drawing() {
    use KeyCode::*;
    type Get = fn(&Testbed) -> bool;
    let keys: [(&[KeyCode], Get); 12] = [
        (&[KeyH], |testbed| testbed.options.bodies.draw_shape),
        (&[ShiftLeft, KeyH], |testbed| testbed.options.bodies.draw_get_support_function),
        (&[ShiftRight, KeyF], |testbed| testbed.options.bodies.draw_get_supporting_face),
        (&[AltLeft, KeyW], |testbed| testbed.options.bodies.draw_shape_wireframe),
        (&[KeyI], |testbed| testbed.options.bodies.draw_mass_and_inertia),
        (&[KeyC], |testbed| testbed.options.constraints),
        (&[KeyL], |testbed| testbed.options.constraint_limits),
        (&[Digit1], |testbed| testbed.options.bodies.switches.contact_point),
        (&[Digit2], |testbed| testbed.options.bodies.switches.supporting_faces),
        (&[Digit3], |testbed| testbed.options.bodies.switches.contact_point_reduction),
        (&[KeyM], |testbed| testbed.options.bodies.switches.contact_manifolds),
        (&[KeyP], |testbed| testbed.paused),
    ];
    let mut menu = Menu::new("SimpleTest");
    let values = |menu: &Menu| keys.map(|(_, get)| get(&menu.testbed));
    let start = values(&menu);
    for (i, (keys, _)) in keys.iter().enumerate() {
        menu.press(keys);
        let mut expected = start;
        expected[i] = !expected[i];
        assert_eq!(values(&menu), expected, "{keys:?}");
        menu.press(keys);
        assert_eq!(values(&menu), start, "{keys:?}");
    }
    menu.click("Drawing Options");
    menu.click("Draw Constraints (C)");
    assert!(menu.testbed.options.constraints);
}

/// The samples get the type that also `keys.txt` fills.
#[test]
fn keys_of_the_samples() {
    use KeyCode::*;
    let mut menu = Menu::new("VehicleConstraintTest");
    for (code, key) in [
        (ArrowUp, Key::Up),
        (ArrowDown, Key::Down),
        (ArrowLeft, Key::Left),
        (ArrowRight, Key::Right),
        (ControlRight, Key::RControl),
        (ShiftRight, Key::RShift),
        (KeyZ, Key::Z),
        (KeyX, Key::X),
        (KeyC, Key::C),
        (Enter, Key::Return),
    ] {
        let mut expected = Keyboard::default();
        expected.press(key);
        menu.testbed.key(code, true);
        assert_eq!(menu.testbed.keyboard(), expected);
        menu.testbed.key(code, false);
        assert_eq!(menu.testbed.keyboard(), Keyboard::default());
    }

    // A car drives as with the same keys in a runner without a window
    let pool = JobSystemThreadPool::new(Some(2)).unwrap();
    let run = |key: Option<Key>| {
        let create = find_scene("VehicleConstraintTest").unwrap().create().unwrap();
        let renderer = Arc::new(DebugRendererRecorder::new());
        let mut runner = Runner::new(create, pool.job_system(), renderer).unwrap_or_else(|error| panic!("{error}"));
        let mut keyboard = Keyboard::default();
        key.into_iter().for_each(|key| keyboard.press(key));
        for _ in 0..60 {
            runner.step(keyboard, |_| {});
        }
        state(&runner)
    };
    menu.press(&[KeyR, KeyP]);
    menu.testbed.key(ArrowUp, true);
    for _ in 0..60 {
        menu.testbed.frame();
    }
    assert!(menu.state() == run(Some(Key::Up)) && menu.state() != run(None));
    menu.testbed.release_keys();
    assert_eq!(menu.testbed.keyboard(), Keyboard::default());
}

fn is_near(a: RVec3, b: RVec3) -> bool {
    Vec3::from(a - b).length() < 1.0e-3
}

/// The keys of the camera, which moves also in a pause: 20 m/s.
#[test]
fn camera() {
    use KeyCode::*;
    let mut menu = Menu::new("SimpleTest");
    let step = 20.0 / 60.0;
    for (keys, forward, right) in [
        (&[KeyW][..], step, 0.0),
        (&[KeyS], -step, 0.0),
        (&[KeyD], 0.0, step),
        (&[KeyA], 0.0, -step),
        (&[ShiftLeft, KeyD], 0.0, 10.0 * step),
        (&[ControlLeft, KeyD], 0.0, step / 25.0),
        (&[AltLeft, KeyD], 0.0, 0.0),
    ] {
        let camera = CameraState { forward: Vec3::axis_x(), ..Default::default() };
        menu.testbed.scene.as_mut().unwrap().runner.camera = camera;
        keys.iter().for_each(|key| menu.testbed.key(*key, true));
        menu.testbed.frame();
        menu.testbed.release_keys();
        let pos = menu.testbed.scene.as_ref().unwrap().runner.camera.pos;
        assert!(is_near(pos, RVec3::from(Vec3::new(forward, 0.0, right))), "{keys:?} {pos:?}");
    }

    // The mouse: 180 pixels are 90 degrees
    let pos = RVec3::new(10.0, 0.0, 0.0);
    let start = CameraState { pos, forward: -Vec3::axis_x(), ..Default::default() };
    let mut camera = start;
    look(&mut camera, 180.0, 0.0);
    assert!(camera.pos == pos && (camera.forward + Vec3::axis_z()).length() < 1.0e-3);
    look(&mut camera, 0.0, -1000.0);
    assert!(camera.forward.get_y() > 0.999);
    // Around the point at a distance of 10 m, which is the origin here
    camera = start;
    turn(&mut camera, 0.5 * JPH_PI, 0.0, 2.0);
    assert!(is_near(camera.pos, RVec3::new(0.0, 0.0, 20.0)), "{camera:?}");
}

/// The menu covers the left side of a picture and leaves the right side as it is.
#[test]
fn picture_with_menu() {
    let mut menu = Menu::new("SimpleTest");
    let mut picture = new_picture();
    let mut menu_picture = MenuPicture::new(&picture, TextureFormat::Rgba8Unorm);
    let without = read(&mut picture, |picture, texture| menu.testbed.draw(picture, texture));
    let mut with = Vec::new();
    // The texts are there from the second pass on
    for _ in 0..2 {
        let output = menu.run(pos2(SIZE.width as f32, SIZE.height as f32), Vec::new());
        with = read(&mut picture, |picture, texture| {
            menu.testbed.draw(picture, texture);
            menu_picture.draw(picture, texture, &menu.context, output);
        });
    }
    let width = SIZE.width as usize;
    let changed = |columns: std::ops::Range<usize>| {
        let pixels = without.as_chunks::<4>().0.iter().zip(with.as_chunks::<4>().0).enumerate();
        pixels.filter(|(i, (a, b))| columns.contains(&(i % width)) && a != b).count()
    };
    assert!(changed(0..300) > 300 * SIZE.height as usize * 9 / 10 && changed(400..width) == 0);
    // Bright letters on a dark panel
    let letters = with.as_chunks::<4>().0.iter().enumerate().filter(|(i, p)| i % width < 300 && p[0] > 150).count();
    assert!((500..50_000).contains(&letters), "{letters}");
}
