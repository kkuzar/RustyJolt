// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT
use crate::{Picture, Testbed};
use egui::Ui;
use rustyjolt_samples::CameraState;
use winit::keyboard::KeyCode;

/// What the window shows: the samples or a recording.
pub trait Screen {
    /// If the menu is there.
    fn has_menu(&self) -> bool;
    /// Shows the menu and does what the user selects.
    fn menu(&mut self, ui: &mut Ui);
    /// The time between two calls of `frame`.
    fn delta_time(&self) -> f32;
    /// Moves the camera, and runs a frame if there is no pause.
    fn frame(&mut self);
    /// The camera and the scale of the world, if there is something to see.
    fn camera(&mut self) -> Option<(&mut CameraState, f32)>;
    /// Reads a key that goes down or up. `is_repeated` and `is_synthetic` are from the event of `winit`: the key stays
    /// down, or it was already down when the window became active.
    fn key(&mut self, key: KeyCode, is_down: bool, is_repeated: bool, is_synthetic: bool);
    /// Releases all keys, for a window that is no longer active.
    fn release_keys(&mut self);
    /// Draws the last frame.
    fn draw(&self, picture: &mut Picture, target: &wgpu::Texture);
}

impl Screen for Testbed {
    fn has_menu(&self) -> bool {
        self.show_menu
    }

    fn menu(&mut self, ui: &mut Ui) {
        self.menu(ui);
    }

    fn delta_time(&self) -> f32 {
        self.delta_time()
    }

    fn frame(&mut self) {
        self.frame();
    }

    fn camera(&mut self) -> Option<(&mut CameraState, f32)> {
        let runner = &mut self.scene.as_mut()?.runner;
        let world_scale = runner.context().world_scale;
        Some((&mut runner.camera, world_scale))
    }

    fn key(&mut self, key: KeyCode, is_down: bool, is_repeated: bool, is_synthetic: bool) {
        self.key(key, is_down, is_repeated, is_synthetic);
    }

    fn release_keys(&mut self) {
        self.release_keys();
    }

    fn draw(&self, picture: &mut Picture, target: &wgpu::Texture) {
        self.draw(picture, target);
    }
}

/// The keys that are down.
#[derive(Default)]
pub(crate) struct Keys(Vec<KeyCode>);

impl Keys {
    pub(crate) fn release(&mut self) {
        self.0.clear();
    }

    pub(crate) fn iter(&self) -> impl Iterator<Item = KeyCode> {
        self.0.iter().copied()
    }

    /// If one of the keys is down.
    pub(crate) fn is_down(&self, keys: [KeyCode; 2]) -> bool {
        keys.iter().any(|key| self.0.contains(key))
    }

    /// Reads a key, and says if it goes down for this program.
    pub(crate) fn change(&mut self, key: KeyCode, is_down: bool, is_repeated: bool, is_synthetic: bool) -> bool {
        const SUPER: [KeyCode; 2] = [KeyCode::SuperLeft, KeyCode::SuperRight];
        if !is_down {
            self.0.retain(|down| *down != key);
            return false;
        }
        if SUPER.contains(&key) {
            self.0.clear(); // macOS does not say when they go up
        }
        // With Cmd a key is for the system
        if is_synthetic || self.is_down(SUPER) {
            return false;
        }
        if !is_repeated {
            self.0.push(key);
        }
        true
    }

    /// C++: `Application::UpdateCamera`.
    pub(crate) fn move_camera(&self, camera: &mut CameraState, world_scale: f32, delta_time: f32) {
        let is_down = |key| if self.0.contains(&key) { 1.0 } else { 0.0 };
        let forward = is_down(KeyCode::KeyW) - is_down(KeyCode::KeyS);
        let right = is_down(KeyCode::KeyD) - is_down(KeyCode::KeyA);
        let factor = if self.is_down([KeyCode::ShiftLeft, KeyCode::ShiftRight]) {
            10.0
        } else if self.is_down([KeyCode::ControlLeft, KeyCode::ControlRight]) {
            1.0 / 25.0
        } else if self.is_down([KeyCode::AltLeft, KeyCode::AltRight]) {
            0.0
        } else {
            1.0
        };
        let speed = 20.0 * factor * world_scale * delta_time;
        camera.pos += speed * (forward * camera.forward + right * camera.forward.cross(camera.up));
    }
}
