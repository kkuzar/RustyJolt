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
use rustyjolt_samples::{CATEGORIES, CameraState, Key, Keyboard, Runner, Value, WorldSettings, check};
use rustyjolt_testbed::{MenuPicture, Testbed, find_scene, look, turn};
use std::sync::Arc;
use wgpu::TextureFormat;
use winit::keyboard::KeyCode;

/// The menu on a screen that is high enough for all lines.
struct Menu {
    context: Context,
    testbed: Testbed,
}

impl Menu {
    fn new(name: &str) -> Self {
        let pool = JobSystemThreadPool::new(Some(2)).unwrap();
        let mut testbed = Testbed::new(find_scene(name).unwrap(), pool).unwrap_or_else(|error| panic!("{error}"));
        testbed.paused = true;
        let context = Context::default();
        // Headers open at once
        context.all_styles_mut(|style| style.animation_time = 0.0);
        Self { context, testbed }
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

    /// Where the number of a slider is: the slider, its number and its name are in one row.
    fn number(&mut self, name: &str) -> Pos2 {
        let texts = self.texts();
        let name = texts.iter().find(|line| line.0 == name).unwrap_or_else(|| panic!("no {name} in {texts:?}")).1;
        texts.iter().find(|line| (line.1.y - name.y).abs() < 2.0 && line.1.x < name.x).unwrap().1
    }

    /// Types a number.
    fn enter(&mut self, name: &str, text: &str) {
        let pos = self.number(name);
        let (button, key, modifiers) = (PointerButton::Primary, egui::Key::Enter, Modifiers::NONE);
        for events in [
            vec![Event::PointerMoved(pos), Event::PointerButton { pos, button, pressed: true, modifiers }],
            vec![Event::PointerButton { pos, button, pressed: false, modifiers }],
            vec![Event::Text(text.into())],
            vec![Event::Key { key, physical_key: None, pressed: true, repeat: false, modifiers }],
        ] {
            self.run(pos2(1000.0, 9000.0), events).drop_without_applying_deltas();
        }
    }

    fn has(&mut self, text: &str) -> bool {
        self.texts().iter().any(|line| line.0.contains(text))
    }

    fn press(&mut self, keys: &[KeyCode]) {
        keys.iter().for_each(|key| self.testbed.key(*key, true, false, false));
        keys.iter().for_each(|key| self.testbed.key(*key, false, false, false));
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

/// Keys that the system repeats or invents, and keys together with Cmd.
#[test]
fn keys_that_do_not_count() {
    use KeyCode::*;
    let mut menu = Menu::new("SimpleTest");
    let start = menu.state();
    // Also if the key went down in another window
    for (is_repeated, is_synthetic) in [(true, false), (false, true)] {
        for key in [KeyP, KeyB, KeyW, ArrowUp] {
            menu.testbed.key(key, true, is_repeated, is_synthetic);
        }
        assert!(menu.testbed.paused && menu.state() == start && menu.testbed.keyboard() == Keyboard::default());
    }
    menu.testbed.key(KeyO, true, false, true);
    assert!(menu.state() == start);
    menu.testbed.key(KeyO, true, true, false);
    assert!(menu.state() != start);

    for key in [SuperLeft, SuperRight] {
        let state = menu.state();
        menu.testbed.key(ArrowUp, true, false, false);
        menu.testbed.key(key, true, false, false);
        [KeyP, KeyO, KeyB, ArrowDown].iter().for_each(|key| menu.testbed.key(*key, true, false, false));
        assert!(menu.testbed.paused && menu.state() == state && menu.testbed.keyboard() == Keyboard::default());
        menu.testbed.key(key, false, false, false);
        menu.press(&[KeyO]);
        assert!(menu.state() != state);
    }
}

/// The physics settings, which stay for the next sample. A world with the same settings moves in the same way.
#[test]
fn physics_settings() {
    type Get = fn(&PhysicsSettings) -> f32;
    let numbers: [(&str, &str, f32, Get); 9] = [
        ("Num Velocity Steps", "3", 3.0, |settings| settings.num_velocity_steps as f32),
        ("Num Position Steps", "4", 4.0, |settings| settings.num_position_steps as f32),
        ("Baumgarte Stabilization Factor", "0.11", 0.11, |settings| settings.baumgarte),
        ("Speculative Contact Distance (m)", "0.05", 0.05, |settings| settings.speculative_contact_distance),
        ("Penetration Slop (m)", "0.03", 0.03, |settings| settings.penetration_slop),
        ("Linear Cast Threshold", "0.5", 0.5, |settings| settings.linear_cast_threshold),
        ("Min Velocity For Restitution (m/s)", "2", 2.0, |settings| settings.min_velocity_for_restitution),
        ("Time Before Sleep (s)", "0.3", 0.3, |settings| settings.time_before_sleep),
        ("Point Velocity Sleep Threshold (m/s)", "0.2", 0.2, |settings| settings.point_velocity_sleep_threshold),
    ];
    let checks: [(&str, Get); 6] = [
        ("Constraint Warm Starting", |settings| settings.constraint_warm_start.into()),
        ("Use Body Pair Contact Cache", |settings| settings.use_body_pair_contact_cache.into()),
        ("Contact Manifold Reduction", |settings| settings.use_manifold_reduction.into()),
        ("Use Large Island Splitter", |settings| settings.use_large_island_splitter.into()),
        ("Allow Sleeping", |settings| settings.allow_sleeping.into()),
        ("Check Active Triangle Edges", |settings| settings.check_active_edges.into()),
    ];
    let mut menu = Menu::new("SimpleTest");
    menu.click("Physics Settings");
    let system = |menu: &Menu| menu.testbed.scene.as_ref().unwrap().runner.context().system.clone();
    assert_eq!(system(&menu).get_physics_settings(), PhysicsSettings::default());

    for (name, text, expected, get) in numbers {
        menu.enter(name, text);
        let value = get(&system(&menu).get_physics_settings());
        assert!((value - expected).abs() < 1.0e-5, "{name} {value}");
    }
    for (name, get) in checks {
        assert_eq!(get(&system(&menu).get_physics_settings()), 1.0, "{name}");
        menu.click(name);
        assert_eq!(get(&system(&menu).get_physics_settings()), 0.0, "{name}");
    }
    menu.enter("Gravity (m/s^2)", "5");
    menu.enter("Update Frequency (Hz)", "30");
    menu.enter("Num Collision Steps", "2");
    menu.enter("Max Concurrent Jobs", "1");
    let context = menu.testbed.scene.as_ref().unwrap().runner.context();
    assert_eq!(context.jobs.max_concurrency(), 1);
    let world = WorldSettings {
        physics: context.system.get_physics_settings(),
        gravity: Vec3::new(0.0, -5.0, 0.0),
        update_frequency: 30.0,
        collision_steps: 2,
    };
    assert_eq!(menu.testbed.delta_time(), 1.0 / 30.0);

    menu.press(&[KeyCode::KeyN]);
    let pool = JobSystemThreadPool::new(Some(0)).unwrap();
    let run = |world| {
        let create = find_scene("StackTest").unwrap().create().unwrap();
        let renderer = Arc::new(DebugRendererRecorder::new());
        let runner = Runner::with_world(create, pool.job_system(), renderer, world);
        let mut runner = runner.unwrap_or_else(|error| panic!("{error}"));
        for _ in 0..60 {
            runner.step(Keyboard::default(), |_| {});
        }
        state(&runner)
    };
    assert!(run(world) != run(WorldSettings { collision_steps: 1, ..world }));
    // Also after a new start
    for _ in 0..2 {
        let system = system(&menu);
        assert_eq!((system.get_physics_settings(), system.get_gravity()), (world.physics, world.gravity));
        for _ in 0..60 {
            menu.testbed.step();
        }
        assert!(menu.state() == run(world) && menu.state() != run(WorldSettings::default()));
        menu.press(&[KeyCode::KeyR]);
    }
}

/// The options of the probe and of the shot. `src/probe.rs` tests what they do.
#[test]
fn probe_and_shot() {
    let mut menu = Menu::new("SimpleTest");
    let mut picture = new_picture();
    let mut step = |menu: &mut Menu| {
        menu.press(&[KeyCode::KeyR, KeyCode::KeyO]);
        read(&mut picture, |picture, texture| menu.testbed.draw(picture, texture))
    };
    let pick = step(&mut menu);
    let state = menu.state();
    menu.click("Mouse Probe");
    menu.click("Pick");
    menu.click("BP Cast Box");
    assert!(step(&mut menu) != pick && menu.state() == state);
    menu.click("Mouse Probe");

    menu.click("Shoot Object");
    menu.click("Sphere");
    menu.click("Thin Bar");
    menu.enter("Friction", "0.5");
    menu.press(&[KeyCode::KeyB]);
    let context = menu.testbed.scene.as_ref().unwrap().runner.context();
    let (id, bodies) = (*context.system.get_bodies().last().unwrap(), context.body_interface());
    assert_eq!((bodies.get_friction(id), bodies.get_shape(id).unwrap().get_sub_type()), (0.5, EShapeSubType::Box));
}

/// A number that needs a new start: the sample waits for the end of the edit, then it starts once.
#[test]
fn numbers() {
    const NAME: &str = "Motor Max Acceleration (m/s^2)";
    let value = |menu: &mut Menu| {
        let settings = menu.testbed.scene.as_mut().unwrap().runner.settings();
        match settings.into_iter().find(|setting| setting.name == NAME).unwrap().value {
            Value::Float { value, .. } => *value,
            _ => panic!(),
        }
    };
    let mut menu = Menu::new("SixDOFConstraintTest");
    let start = menu.state();
    let number = menu.number(NAME);
    let button = |pos, pressed| Event::PointerButton {
        pos,
        button: PointerButton::Primary,
        pressed,
        modifiers: Modifiers::NONE,
    };
    let run = |menu: &mut Menu, events| {
        menu.run(pos2(1000.0, 9000.0), events).drop_without_applying_deltas();
        menu.testbed.frame();
    };

    menu.testbed.paused = false;
    for _ in 0..3 {
        menu.testbed.frame();
    }
    let (moved, mut last) = (menu.state(), value(&mut menu));
    assert!(moved != start);
    let slider = |x: f32| pos2(number.x - 80.0 + x, number.y);
    run(&mut menu, vec![Event::PointerMoved(slider(0.0)), button(slider(0.0), true)]);
    for x in [10.0, 20.0, 30.0] {
        run(&mut menu, vec![Event::PointerMoved(slider(x))]);
        assert!(value(&mut menu) != last && menu.state() == moved, "{x}");
        last = value(&mut menu);
    }
    menu.testbed.paused = true;
    run(&mut menu, vec![button(slider(30.0), false)]);
    assert!(menu.state() == start && value(&mut menu) == last);

    run(&mut menu, vec![Event::PointerMoved(number), button(number, true)]);
    run(&mut menu, vec![button(number, false)]);
    menu.press(&[KeyCode::KeyO]);
    let moved = menu.state();
    menu.testbed.paused = false;
    for (text, expected) in [("1", 1.0), ("2", 12.0)] {
        run(&mut menu, vec![Event::Text(text.into())]);
        assert_eq!(value(&mut menu), expected);
        assert!(menu.state() == moved);
    }
    menu.testbed.paused = true;
    let (key, modifiers) = (egui::Key::Enter, Modifiers::NONE);
    run(&mut menu, vec![Event::Key { key, physical_key: None, pressed: true, repeat: false, modifiers }]);
    menu.texts();
    assert!(menu.state() == start && value(&mut menu) == 12.0);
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
    // The direction needs the function, as in C++
    for (is_direction, is_function) in [(true, true), (false, true)] {
        menu.click("Draw GetSupport Direction");
        let bodies = &menu.testbed.options.bodies;
        assert_eq!((bodies.draw_support_direction, bodies.draw_get_support_function), (is_direction, is_function));
    }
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
        menu.testbed.key(code, true, false, false);
        assert_eq!(menu.testbed.keyboard(), expected);
        menu.testbed.key(code, false, false, false);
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
    menu.testbed.key(ArrowUp, true, false, false);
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
        keys.iter().for_each(|key| menu.testbed.key(*key, true, false, false));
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
    turn(&mut camera, 0.5 * JPH_PI, 0.0, 2.0, 1.0);
    assert!(is_near(camera.pos, RVec3::new(0.0, 0.0, 20.0)), "{camera:?}");

    // Without a zoom the distance stays, also in small worlds and for a camera at the origin of a character
    for (name, limits) in [("HairGravityPreloadTest", [0.01, 5.0]), ("CharacterTest", [0.2, 100.0])] {
        menu.testbed.start(find_scene(name).unwrap());
        let runner = &menu.testbed.scene.as_ref().unwrap().runner;
        let (start, world_scale) = (runner.camera, runner.context().world_scale);
        let distance = |camera: &CameraState| Vec3::from(camera.pos).length();
        let mut camera = start;
        turn(&mut camera, 0.5, 0.0, 1.0, world_scale);
        assert!((distance(&camera) - distance(&start)).abs() < 1.0e-3 && camera.forward != start.forward, "{name}");
        // Each step out or in is a part of the distance, up to the limits
        for (zoom, limit) in [(0.5, limits[0]), (2.0, limits[1])] {
            let forward = Vec3::axis_x();
            let mut camera = CameraState { pos: RVec3::from(-world_scale * 10.0 * forward), forward, ..start };
            turn(&mut camera, 0.0, 0.0, zoom, world_scale);
            assert!((distance(&camera) - zoom * 10.0 * world_scale).abs() < 1.0e-3, "{name} {camera:?}");
            for _ in 0..20 {
                turn(&mut camera, 0.0, 0.0, zoom, world_scale);
            }
            assert!((distance(&camera) - limit).abs() < 1.0e-3 * limit, "{name} {camera:?}");
        }
    }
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
