// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT
//! The menu. C++: the constructor of `SamplesApp`.

use crate::{DrawOptions, Picture, Testbed};
use egui::{Button, CollapsingHeader, ComboBox, FullOutput, Panel, ScrollArea, Slider, SliderClamping, Ui};
use egui_wgpu::{Renderer, RendererOptions, ScreenDescriptor};
use rustyjolt_math::Vec3;
use rustyjolt_physics::EShapeColor;
use rustyjolt_physics::soft_body::ESoftBodyConstraintColor;
use rustyjolt_samples::{CATEGORIES, Setting, Value};
use wgpu::{LoadOp, Operations, RenderPassColorAttachment, RenderPassDescriptor, StoreOp, Texture};

/// The keys of the camera, for all menus.
pub(crate) const CAMERA_HELP: &str = "Camera: W A S D (Shift: fast, Ctrl: slow), left drag: around the scene, right drag: look, wheel: distance. Esc: hide the menu, then the mouse looks. A key counts by its place on the keyboard, with the letters of a US keyboard.";

/// Draws the menu over a picture.
pub struct MenuPicture(Renderer);

impl MenuPicture {
    /// For the device and the format of the picture.
    pub fn new(picture: &Picture, format: wgpu::TextureFormat) -> Self {
        Self(Renderer::new(&picture.device, format, RendererOptions::default()))
    }

    /// Draws what [`Screen::menu`](crate::Screen::menu) made.
    pub fn draw(&mut self, picture: &Picture, target: &Texture, context: &egui::Context, mut output: FullOutput) {
        let (device, queue) = (&picture.device, &picture.queue);
        let mut textures = std::mem::take(&mut output.textures_delta);
        for (id, delta) in textures.set.iter().flat_map(|(id, deltas)| deltas.iter().map(move |delta| (id, delta))) {
            self.0.update_texture(device, queue, *id, delta);
        }
        let pixels_per_point = output.pixels_per_point;
        let screen = ScreenDescriptor { size_in_pixels: [target.width(), target.height()], pixels_per_point };
        let shapes = context.tessellate(output.shapes, pixels_per_point);
        let mut encoder = device.create_command_encoder(&Default::default());
        let mut commands = self.0.update_buffers(device, queue, &mut encoder, &shapes, &screen);
        let mut pass = encoder
            .begin_render_pass(&RenderPassDescriptor {
                color_attachments: &[Some(RenderPassColorAttachment {
                    view: &target.create_view(&Default::default()),
                    depth_slice: None,
                    resolve_target: None,
                    ops: Operations { load: LoadOp::Load, store: StoreOp::Store },
                })],
                ..Default::default()
            })
            .forget_lifetime();
        self.0.render(&mut pass, &shapes, &screen);
        drop(pass);
        commands.push(encoder.finish());
        queue.submit(commands);
        textures.free.iter().for_each(|id| self.0.free_texture(id));
        textures.clear(); // Or its drop panics in a debug build
    }
}

impl DrawOptions {
    fn menu(&mut self, ui: &mut Ui) {
        let (bodies, pose) = (&mut self.bodies, &mut self.pose);
        ui.checkbox(&mut bodies.draw_shape, "Draw Shapes (H)");
        ui.checkbox(&mut bodies.draw_shape_wireframe, "Draw Shapes Wireframe (Alt+W)");
        ComboBox::from_label("Draw Shape Color").selected_text(format!("{:?}", bodies.draw_shape_color)).show_ui(
            ui,
            |ui| {
                use EShapeColor::*;
                for color in [InstanceColor, ShapeTypeColor, MotionTypeColor, SleepColor, IslandColor, MaterialColor] {
                    ui.selectable_value(&mut bodies.draw_shape_color, color, format!("{color:?}"));
                }
            },
        );
        let had_direction = bodies.draw_support_direction;
        let switches = &mut bodies.switches;
        for (value, name) in [
            (&mut bodies.draw_get_support_function, "Draw GetSupport + Cvx Radius (Shift+H)"),
            (&mut self.get_triangles, "Draw Shapes Using GetTrianglesStart/Next (Alt+H)"),
            (&mut bodies.draw_support_direction, "Draw GetSupport Direction"),
            (&mut bodies.draw_get_supporting_face, "Draw GetSupportingFace (Shift+F)"),
            (&mut self.constraints, "Draw Constraints (C)"),
            (&mut self.constraint_limits, "Draw Constraint Limits (L)"),
            (&mut self.constraint_reference_frame, "Draw Constraint Reference Frame"),
            (&mut switches.contact_point, "Draw Contact Point (1)"),
            (&mut switches.supporting_faces, "Draw Supporting Faces (2)"),
            (&mut switches.contact_point_reduction, "Draw Contact Point Reduction (3)"),
            (&mut switches.contact_manifolds, "Draw Contact Manifolds (M)"),
            (&mut switches.motion_quality_linear_cast, "Draw Motion Quality Linear Cast"),
            (&mut bodies.draw_bounding_box, "Draw Bounding Boxes"),
            (&mut self.broad_phase_bounds, "Draw Broadphase Bounds"),
            (&mut bodies.draw_center_of_mass_transform, "Draw Center of Mass Transforms"),
            (&mut bodies.draw_world_transform, "Draw World Transforms"),
            (&mut bodies.draw_velocity, "Draw Velocity"),
            (&mut bodies.draw_sleep_stats, "Draw Sleep Stats"),
            (&mut bodies.draw_mass_and_inertia, "Draw Mass and Inertia (I)"),
            (&mut pose.draw_joints, "Draw Joints"),
            (&mut pose.draw_joint_orientations, "Draw Joint Orientations"),
            (&mut pose.draw_joint_names, "Draw Joint Names"),
            (&mut switches.convex_hull_face_outlines, "Draw Convex Hull Shape Face Outlines"),
            (&mut switches.mesh_triangle_groups, "Draw Mesh Shape Triangle Groups"),
            (&mut switches.mesh_triangle_outlines, "Draw Mesh Shape Triangle Outlines"),
            (&mut switches.height_field_triangle_outlines, "Draw Height Field Shape Triangle Outlines"),
            (&mut switches.submerged_volumes, "Draw Submerged Volumes"),
            (&mut switches.character_constraints, "Draw Character Virtual Constraints"),
            (&mut switches.walk_stairs, "Draw Character Virtual Walk Stairs"),
            (&mut switches.stick_to_floor, "Draw Character Virtual Stick To Floor"),
            (&mut switches.supporting_volume, "Draw Character Supporting Volume"),
        ] {
            ui.checkbox(value, name);
        }
        // It is a part of the other drawing
        bodies.draw_get_support_function |= bodies.draw_support_direction && !had_direction;
        ui.label("Soft Body");
        for (value, name) in [
            (&mut bodies.draw_soft_body_vertices, "Draw Vertices"),
            (&mut bodies.draw_soft_body_vertex_velocities, "Draw Vertex Velocities"),
            (&mut bodies.draw_soft_body_edge_constraints, "Draw Edge Constraints"),
            (&mut bodies.draw_soft_body_bend_constraints, "Draw Bend Constraints"),
            (&mut bodies.draw_soft_body_volume_constraints, "Draw Volume Constraints"),
            (&mut bodies.draw_soft_body_skin_constraints, "Draw Skin Constraints"),
            (&mut bodies.draw_soft_body_lra_constraints, "Draw LRA Constraints"),
            (&mut bodies.draw_soft_body_rods, "Draw Rods"),
            (&mut bodies.draw_soft_body_rod_states, "Draw Rod States"),
            (&mut bodies.draw_soft_body_rod_bend_twist_constraints, "Draw Rod Bend Twist Constraints"),
            (&mut bodies.draw_soft_body_predicted_bounds, "Draw Predicted Bounds"),
        ] {
            ui.checkbox(value, name);
        }
        let color = &mut bodies.draw_soft_body_constraint_color;
        ComboBox::from_label("Draw Constraint Color").selected_text(format!("{color:?}")).show_ui(ui, |ui| {
            use ESoftBodyConstraintColor::*;
            for value in [ConstraintType, ConstraintGroup, ConstraintOrder] {
                ui.selectable_value(color, value, format!("{value:?}"));
            }
        });
    }
}

fn setting<'a>(name: &str, value: Value<'a>) -> Setting<'a> {
    Setting { name: name.into(), value, restart: false }
}

pub(crate) fn float<'a>(name: &str, value: &'a mut f32, min: f32, max: f32, step: f32) -> Setting<'a> {
    setting(name, Value::Float { value, min, max, step })
}

pub(crate) fn int<'a>(name: &str, value: &'a mut i32, min: i32, max: i32) -> Setting<'a> {
    setting(name, Value::Int { value, min, max })
}

pub(crate) fn check<'a>(name: &str, value: &'a mut bool) -> Setting<'a> {
    setting(name, Value::Bool(value))
}

pub(crate) fn choice<'a>(name: &str, value: &'a mut usize, names: &'a [&'a str]) -> Setting<'a> {
    setting(name, Value::Choice { value, names })
}

/// Shows a setting, and says if the user changed it.
fn show_setting(ui: &mut Ui, Setting { name, value, .. }: Setting) -> bool {
    match value {
        Value::Float { value, min, max, step } => {
            let slider = Slider::new(value, min..=max).step_by(step.into());
            ui.add(slider.clamping(SliderClamping::Edits).text(name)).changed()
        }
        Value::Int { value, min, max } => {
            ui.add(Slider::new(value, min..=max).clamping(SliderClamping::Edits).text(name)).changed()
        }
        Value::Bool(value) => ui.checkbox(value, name).changed(),
        Value::Choice { value, names } => {
            ComboBox::from_label(name).height(400.0).show_index(ui, value, names.len(), |i| names[i]).changed()
        }
        Value::Button(value) => {
            let is_clicked = ui.button(name).clicked();
            *value |= is_clicked;
            is_clicked
        }
    }
}

impl Testbed {
    /// Shows the menu and does what the user selects.
    pub fn menu(&mut self, ui: &mut Ui) {
        // Not at each step of a slider or each digit of a number, but when the pointer or the cursor leaves it
        if self.must_restart && !ui.ctx().egui_is_using_pointer() && !ui.ctx().egui_wants_keyboard_input() {
            self.restart();
        }
        let mut status =
            self.scene.as_ref().map_or_else(String::new, |scene| scene.runner.sample().get_status_string());
        if let Some(time_left) = self.time_left {
            status += if status.is_empty() { "" } else { "\n" };
            status += &format!("{}: Next test in {time_left:.1}s", self.entry.class);
        }
        if !self.show_menu {
            ui.label(format!("{status}\n{}", self.message));
            return;
        }
        Panel::left("menu").default_size(340.0).show(ui, |ui| {
            ScrollArea::vertical().auto_shrink(false).show(ui, |ui| {
                ui.heading(self.entry.title);
                for text in [self.entry.description, &status, &self.message] {
                    if !text.is_empty() {
                        ui.label(text);
                    }
                }
                ui.horizontal_wrapped(|ui| {
                    if ui.button("Restart Test (R)").clicked() {
                        self.restart();
                    }
                    ui.toggle_value(&mut self.paused, "Pause (P)");
                    if ui.button("Step (O)").clicked() {
                        self.paused = true;
                        self.step();
                    }
                    #[cfg(feature = "profile")]
                    if ui.button("Profile (T)").clicked() {
                        rustyjolt_core::profiler::start();
                    }
                    if ui.button("Run All Tests").clicked() {
                        self.run_all();
                    }
                    if ui.button("Next Test (N)").clicked() {
                        self.next();
                    }
                    if ui.button("Shoot Object (B)").clicked() {
                        self.shoot();
                    }
                    if ui.button("Take Snapshot").clicked() {
                        self.take_snapshot(false);
                    }
                    if ui.button("Take And Reload Snapshot").clicked() {
                        self.take_snapshot(true);
                    }
                });
                CollapsingHeader::new("Select Test").show(ui, |ui| {
                    for category in CATEGORIES {
                        CollapsingHeader::new(category.name).show(ui, |ui| {
                            for entry in category.samples {
                                let is_selected = entry.class == self.entry.class;
                                if ui.add(Button::selectable(is_selected, entry.title)).clicked() {
                                    self.start(entry);
                                }
                            }
                        });
                    }
                });
                CollapsingHeader::new("Test Settings").default_open(true).show(ui, |ui| self.settings_menu(ui));
                CollapsingHeader::new("Physics Settings").show(ui, |ui| self.physics_menu(ui));
                CollapsingHeader::new("Drawing Options").show(ui, |ui| self.options.menu(ui));
                for (name, settings) in [("Mouse Probe", self.probe.settings()), ("Shoot Object", self.shot.settings())] {
                    CollapsingHeader::new(name).show(ui, |ui| {
                        for setting in settings {
                            show_setting(ui, setting);
                        }
                    });
                }
                ui.label(CAMERA_HELP);
                ui.label("Space: hold to drag a body. With \"Record State For Playback\": comma: step back, period: step forward, with Shift: play.");
            });
        });
    }

    fn physics_menu(&mut self, ui: &mut Ui) {
        let max_jobs = std::thread::available_parallelism().map_or(1, |n| n.get() as i32);
        let mut jobs = self.pool.job_system().max_concurrency() as i32;
        if show_setting(ui, int("Max Concurrent Jobs", &mut jobs, 1, max_jobs)) {
            self.set_threads(jobs as usize - 1);
        }

        let mut world = self.world;
        if let Some(scene) = &self.scene {
            world.gravity = scene.runner.context().system.get_gravity(); // An old state can have another one
        }
        let physics = &mut world.physics;
        let mut gravity = -world.gravity.get_y();
        let mut collision_steps = world.collision_steps as i32;
        let mut velocity_steps = physics.num_velocity_steps as i32;
        let mut position_steps = physics.num_position_steps as i32;
        let mut is_changed = false;
        for setting in [
            float("Gravity (m/s^2)", &mut gravity, 0.0, 20.0, 1.0),
            float("Update Frequency (Hz)", &mut world.update_frequency, 7.5, 300.0, 2.5),
            int("Num Collision Steps", &mut collision_steps, 1, 4),
            int("Num Velocity Steps", &mut velocity_steps, 0, 30),
            int("Num Position Steps", &mut position_steps, 0, 30),
            float("Baumgarte Stabilization Factor", &mut physics.baumgarte, 0.01, 1.0, 0.05),
            float("Speculative Contact Distance (m)", &mut physics.speculative_contact_distance, 0.0, 0.1, 0.005),
            float("Penetration Slop (m)", &mut physics.penetration_slop, 0.0, 0.1, 0.005),
            float("Linear Cast Threshold", &mut physics.linear_cast_threshold, 0.0, 1.0, 0.05),
            float("Min Velocity For Restitution (m/s)", &mut physics.min_velocity_for_restitution, 0.0, 10.0, 0.1),
            float("Time Before Sleep (s)", &mut physics.time_before_sleep, 0.1, 1.0, 0.1),
            float("Point Velocity Sleep Threshold (m/s)", &mut physics.point_velocity_sleep_threshold, 0.01, 1.0, 0.01),
            check("Constraint Warm Starting", &mut physics.constraint_warm_start),
            check("Use Body Pair Contact Cache", &mut physics.use_body_pair_contact_cache),
            check("Contact Manifold Reduction", &mut physics.use_manifold_reduction),
            check("Use Large Island Splitter", &mut physics.use_large_island_splitter),
            check("Allow Sleeping", &mut physics.allow_sleeping),
            check("Check Active Triangle Edges", &mut physics.check_active_edges),
        ] {
            is_changed |= show_setting(ui, setting);
        }
        if is_changed {
            world.gravity = Vec3::new(0.0, -gravity, 0.0);
            world.collision_steps = collision_steps as u32;
            physics.num_velocity_steps = velocity_steps as u32;
            physics.num_position_steps = position_steps as u32;
            self.set_world(world);
        }
        if ui.checkbox(&mut self.playback.must_record, "Record State For Playback").changed() {
            self.playback.clear();
        }
        ui.checkbox(&mut self.playback.must_check, "Check Determinism");
        if ui.checkbox(&mut self.must_listen, "Install Contact Listener").changed() {
            self.restart();
        }
    }

    fn settings_menu(&mut self, ui: &mut Ui) {
        let Some(scene) = &mut self.scene else { return };
        let (mut is_changed, mut must_restart) = (false, false);
        for setting in scene.runner.settings() {
            let restart = setting.restart;
            let is_number = matches!(setting.value, Value::Float { .. } | Value::Int { .. });
            if show_setting(ui, setting) {
                is_changed = true;
                must_restart |= restart && !is_number;
                self.must_restart |= restart && is_number;
            }
        }
        if must_restart {
            self.restart();
        } else if is_changed && !self.must_restart {
            scene.runner.settings_changed();
        }
    }
}
