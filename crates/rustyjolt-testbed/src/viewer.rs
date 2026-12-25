// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT
use crate::menu::CAMERA_HELP;
use crate::screen::Keys;
use crate::{Drawing, Picture, Screen};
use egui::{Panel, ScrollArea, Slider, Ui};
use rustyjolt_debug::{DebugRenderer, DebugRendererPlayback, DrawMode};
use rustyjolt_math::{RMat44, RVec3, Vec3};
use rustyjolt_samples::CameraState;
use std::io::{Error, ErrorKind, Read, Result};
use winit::keyboard::KeyCode;

/// Plays a `.jor` file of [`DebugRendererRecorder`](rustyjolt_debug::DebugRendererRecorder). C++: `JoltViewer`.
///
/// The speed, the frame slider and the wireframe are not in C++. O always makes one step and pauses, P always plays or
/// pauses, and R shows the first frame at once.
pub struct Viewer<'a> {
    /// The camera can change at any time.
    pub camera: CameraState,
    drawing: &'a Drawing,
    playback: DebugRendererPlayback<'a>,
    /// The index of the frame that is drawn.
    frame: usize,
    paused: bool,
    is_reverse: bool,
    frames_per_second: f32,
    wireframe: bool,
    show_menu: bool,
    /// The file ends inside a command.
    is_cut: bool,
    keys: Keys,
}

impl<'a> Viewer<'a> {
    /// Reads a file and shows its first frame, with a pause. `drawing` is only for this viewer.
    ///
    /// It is an error when the file is damaged, has no frames, or has a frame that a graphics device cannot draw. A file
    /// that ends too early, for example after a crash, shows the frames that are complete.
    pub fn new(drawing: &'a Drawing, file: &mut dyn Read) -> Result<Self> {
        (drawing as &dyn DebugRenderer).initialize();
        let mut playback = DebugRendererPlayback::new(drawing);
        let is_cut = match playback.parse(file) {
            Err(error) if error.kind() == ErrorKind::UnexpectedEof && playback.num_frames() > 0 => true,
            result => result.map(|()| false)?,
        };
        let mut camera = CameraState { pos: RVec3::new(30.0, 10.0, 30.0), ..Default::default() };
        camera.forward = -Vec3::from(camera.pos).normalized();
        let mut viewer = Self {
            camera,
            drawing,
            playback,
            frame: 0,
            paused: true,
            is_reverse: false,
            frames_per_second: 60.0,
            wireframe: false,
            show_menu: true,
            is_cut,
            keys: Keys::default(),
        };
        if viewer.playback.num_frames() == 0 {
            return Err(Error::new(ErrorKind::InvalidData, "No frames"));
        }
        // The first one is the last to be shown
        for frame in (0..viewer.playback.num_frames()).rev() {
            viewer.show(frame);
            if !drawing.frame().is_drawable() {
                return Err(Error::new(
                    ErrorKind::InvalidData,
                    format!("Frame {frame} is too large or has a wrong matrix"),
                ));
            }
        }
        Ok(viewer)
    }

    /// The index of the frame that is drawn.
    pub fn current_frame(&self) -> usize {
        self.frame
    }

    fn show(&mut self, frame: usize) {
        self.frame = frame;
        self.drawing.clear();
        self.playback.draw_frame(frame);
        if self.wireframe {
            self.drawing.frame().geometries.iter_mut().for_each(|(g, _)| g.draw_mode = DrawMode::Wireframe);
        }
        (self.drawing as &dyn DebugRenderer).draw_coordinate_system(RMat44::identity(), 1.0);
    }

    /// Shows the next frame of the direction. The first and the last one stay.
    fn step(&mut self, is_reverse: bool) {
        let next = if is_reverse { self.frame.saturating_sub(1) } else { self.frame + 1 };
        self.show(next.min(self.playback.num_frames() - 1));
    }

    fn step_and_pause(&mut self, is_reverse: bool) {
        (self.paused, self.is_reverse) = (true, false);
        self.step(is_reverse);
    }

    fn play(&mut self, is_reverse: bool) {
        (self.paused, self.is_reverse) = (false, is_reverse);
    }

    fn restart(&mut self) {
        (self.paused, self.is_reverse) = (true, false);
        self.show(0);
    }
}

impl Screen for Viewer<'_> {
    fn has_menu(&self) -> bool {
        self.show_menu
    }

    fn menu(&mut self, ui: &mut Ui) {
        if !self.show_menu {
            return;
        }
        Panel::left("menu").default_size(340.0).show(ui, |ui| {
            ScrollArea::vertical().auto_shrink(false).show(ui, |ui| {
                ui.horizontal_wrapped(|ui| {
                    if ui.button("Restart (R)").clicked() {
                        self.restart();
                    }
                    ui.toggle_value(&mut self.paused, "Pause (P)");
                    if ui.button("Step Back (,)").clicked() {
                        self.step_and_pause(true);
                    }
                    if ui.button("Step Forward (.)").clicked() {
                        self.step_and_pause(false);
                    }
                    if ui.button("Play Reverse (Shift+,)").clicked() {
                        self.play(true);
                    }
                    if ui.button("Play Forward (Shift+.)").clicked() {
                        self.play(false);
                    }
                });
                let mut frame = self.frame;
                let frames = Slider::new(&mut frame, 0..=self.playback.num_frames() - 1).text("Frame");
                if ui.add(frames).changed() {
                    (self.paused, self.is_reverse) = (true, false);
                    self.show(frame);
                }
                ui.add(Slider::new(&mut self.frames_per_second, 7.5..=300.0).text("Frames per Second"));
                if ui.checkbox(&mut self.wireframe, "Draw Wireframe (Alt+W)").changed() {
                    self.show(self.frame);
                }
                if self.is_cut {
                    ui.label("The file is cut: these are its complete frames");
                }
                ui.label(CAMERA_HELP);
            });
        });
    }

    fn delta_time(&self) -> f32 {
        1.0 / self.frames_per_second
    }

    fn frame(&mut self) {
        self.keys.move_camera(&mut self.camera, 1.0, 1.0 / self.frames_per_second);
        if !self.paused {
            self.step(self.is_reverse);
        }
    }

    fn camera(&mut self) -> Option<(&mut CameraState, f32)> {
        Some((&mut self.camera, 1.0))
    }

    fn key(&mut self, key: KeyCode, is_down: bool, is_repeated: bool, is_synthetic: bool) {
        let is_step = matches!(key, KeyCode::KeyO | KeyCode::Comma | KeyCode::Period);
        if !self.keys.change(key, is_down, is_repeated, is_synthetic) || is_repeated && !is_step {
            return;
        }
        let shift = self.keys.is_down([KeyCode::ShiftLeft, KeyCode::ShiftRight]);
        let alt = self.keys.is_down([KeyCode::AltLeft, KeyCode::AltRight]);
        match key {
            KeyCode::Escape => self.show_menu = !self.show_menu,
            KeyCode::KeyP => self.paused = !self.paused,
            KeyCode::KeyR => self.restart(),
            KeyCode::KeyO => self.step_and_pause(false),
            KeyCode::Comma | KeyCode::Period if shift => self.play(key == KeyCode::Comma),
            KeyCode::Comma | KeyCode::Period => self.step_and_pause(key == KeyCode::Comma),
            KeyCode::KeyW if alt => {
                self.wireframe = !self.wireframe;
                self.show(self.frame);
            }
            _ => {}
        }
    }

    fn release_keys(&mut self) {
        self.keys.release();
    }

    fn draw(&self, picture: &mut Picture, target: &wgpu::Texture) {
        picture.draw(target, self.drawing, &self.camera, RVec3::zero(), 1.0);
    }
}
