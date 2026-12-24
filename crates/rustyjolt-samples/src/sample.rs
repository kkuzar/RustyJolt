// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{CameraState, Error, Keyboard, SampleContext, Setting};
use rustyjolt_debug::DrawSwitches;
use rustyjolt_math::{RMat44, RVec3};
use rustyjolt_physics::{ContactListener, SkeletonPoseDrawSettings, StateRecorder};
use std::io::Result;
use std::sync::Arc;

/// What [`Sample::process_input`] gets.
#[derive(Clone, Copy, Debug)]
#[non_exhaustive]
pub struct InputParams {
    /// The time of a frame.
    pub delta_time: f32,
    /// The keys.
    pub keyboard: Keyboard,
    /// The camera in the world.
    pub camera: CameraState,
}

/// What [`Sample::pre_physics_update`] gets.
#[derive(Clone, Copy, Debug)]
#[non_exhaustive]
pub struct PreUpdateParams {
    /// The time of a frame.
    pub delta_time: f32,
    /// The camera in the world.
    pub camera: CameraState,
    /// The settings to draw a pose.
    pub pose_draw_settings: SkeletonPoseDrawSettings,
    /// What the characters draw while they move.
    pub draw_switches: DrawSwitches,
}

/// A scene with its own behaviour. C++: `Test`.
///
/// The member functions of C++ that make floors and labels are methods of [`SampleContext`]. `RestartTest` is
/// [`Setting::restart`]. A static variable of C++ is a normal field: when the sample starts again, the new one gets the
/// values of all [`settings`](Self::settings) of the old one before `initialize`.
pub trait Sample: Send {
    /// Makes the bodies.
    fn initialize(&mut self, context: &mut SampleContext) -> std::result::Result<(), Error>;

    /// The listener for the contacts. In C++ this is the sample itself. Here it is another object, because the contacts
    /// come from several threads while the sample can change: put what both need in one `Arc`. It is asked before
    /// `initialize`, so make the listener with the sample.
    fn contact_listener(&self) -> Option<Arc<dyn ContactListener>> {
        None
    }

    /// Reads the keys into the sample. Do not change the world before `pre_physics_update`: a replay has no keys, it
    /// calls `restore_input_state`.
    fn process_input(&mut self, _context: &mut SampleContext, _params: &InputParams) {}

    /// Is called before each update.
    fn pre_physics_update(&mut self, _context: &mut SampleContext, _params: &PreUpdateParams) {}

    /// Is called after each update.
    fn post_physics_update(&mut self, _context: &mut SampleContext, _delta_time: f32) {}

    /// Saves what `process_input` read. The bytes are a part of the golden state.
    fn save_input_state(&self, _context: &SampleContext, _stream: &mut StateRecorder) -> Result<()> {
        Ok(())
    }

    /// Restores what `save_input_state` saved.
    fn restore_input_state(&mut self, _context: &SampleContext, _stream: &mut StateRecorder) -> Result<()> {
        Ok(())
    }

    /// Saves the state of the sample that is not in the world. The bytes are a part of the golden state.
    fn save_state(&self, _context: &SampleContext, _stream: &mut StateRecorder) -> Result<()> {
        Ok(())
    }

    /// Restores what `save_state` saved.
    fn restore_state(&mut self, _context: &SampleContext, _stream: &mut StateRecorder) -> Result<()> {
        Ok(())
    }

    /// Writes what the golden state has beside the saved states, for a sample whose world says little about it: the
    /// strands of hair. `jolt-samples` writes the same. It is not restored.
    fn record_state(&self, _stream: &mut StateRecorder) -> Result<()> {
        Ok(())
    }

    /// If a frame after `restore_state` gives the same state again.
    fn is_deterministic(&self) -> bool {
        true
    }

    /// Changes the camera at the start, which is relative to `get_camera_pivot`.
    fn get_initial_camera(&self, _camera: &mut CameraState) {}

    /// The point in the world that the camera follows, with its orientation.
    fn get_camera_pivot(&self, _context: &SampleContext, _heading: f32, _pitch: f32) -> RMat44 {
        RMat44::identity()
    }

    /// The scale of the floor, the terrain and the movement of the camera. It is asked once, before `initialize`.
    fn get_world_scale(&self) -> f32 {
        1.0
    }

    /// The point around which a window draws, for a scene far from the origin.
    fn get_draw_offset(&self) -> RVec3 {
        RVec3::zero()
    }

    /// The menu. Each name must be there only once, or the sample does not start. Where C++ repeats a name for each axis
    /// ("Limit Min"), add the axis.
    fn settings(&mut self) -> Vec<Setting<'_>> {
        Vec::new()
    }

    /// Is called after a change of a setting without `restart`, to apply it to the world.
    fn settings_changed(&mut self, _context: &mut SampleContext) {}

    /// Text for a corner of the window.
    fn get_status_string(&self) -> String {
        String::new()
    }
}
