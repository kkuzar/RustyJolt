// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! What the vehicles draw: `Draw` of the controllers and `VehicleEngine::DrawRPM`.

use crate::*;
use rustyjolt_debug::{CastShadow, DebugRenderer, DrawMode};
use rustyjolt_math::{Color, JPH_PI, Mat44, Quat, RMat44, RVec3, Vec3, Vec4, radians_to_degrees};

/// Where a controller draws the RPM meter.
pub(super) struct RPMMeter {
    /// In the space of the body.
    position: Vec3,
    size: f32,
}

impl Default for RPMMeter {
    fn default() -> Self {
        Self { position: Vec3::axis_y(), size: 0.5 }
    }
}

impl RPMMeter {
    pub(super) fn new(position: Vec3, size: f32) -> Self {
        Self { position, size }
    }

    /// Draws the meter. Returns its position, forward and up.
    fn draw(
        &self,
        renderer: &dyn DebugRenderer,
        vehicle: &Vehicle,
        body: BodyRef,
        engine: &VehicleEngine,
        transmission: &VehicleTransmission,
    ) -> (RVec3, Vec3, Vec3) {
        let rotation = body.get_rotation();
        let up = rotation * vehicle.up;
        let position = body.get_position() + rotation * self.position;
        let forward = rotation * vehicle.forward;
        let (shift_down_rpm, shift_up_rpm) = (transmission.shift_down_rpm, transmission.shift_up_rpm);
        engine.draw_rpm(renderer, position, forward, up, self.size, shift_down_rpm, shift_up_rpm);
        (position, forward, up)
    }
}

impl VehicleEngine {
    /// Converts RPM to an angle in radians, for [`draw_rpm`](Self::draw_rpm).
    pub fn convert_rpm_to_angle(&self, rpm: f32) -> f32 {
        (-0.75 + 1.5 * rpm / self.max_rpm) * JPH_PI
    }

    /// Draws a RPM meter.
    pub fn draw_rpm(
        &self,
        renderer: &dyn DebugRenderer,
        position: RVec3,
        forward: Vec3,
        up: Vec3,
        size: f32,
        shift_down_rpm: f32,
        shift_up_rpm: f32,
    ) {
        // Function to draw part of a pie
        let draw_pie = |min_rpm, max_rpm, color| {
            let (min, max) = (self.convert_rpm_to_angle(min_rpm), self.convert_rpm_to_angle(max_rpm));
            renderer.draw_pie(position, size, forward, up, min, max, color, CastShadow::Off, DrawMode::Solid);
        };
        let current_rpm = self.get_current_rpm();

        // Draw segment under min RPM
        draw_pie(0.0, self.min_rpm, Color::GREY);

        // Draw segment until shift_down_rpm
        if current_rpm < shift_down_rpm {
            draw_pie(self.min_rpm, current_rpm, Color::RED);
            draw_pie(current_rpm, shift_down_rpm, Color::DARK_RED);
        } else {
            draw_pie(self.min_rpm, shift_down_rpm, Color::RED);
        }

        // Draw segment between shift_down_rpm and shift_up_rpm
        if current_rpm > shift_down_rpm && current_rpm < shift_up_rpm {
            draw_pie(shift_down_rpm, current_rpm, Color::ORANGE);
            draw_pie(current_rpm, shift_up_rpm, Color::DARK_ORANGE);
        } else {
            let color = if current_rpm <= shift_down_rpm { Color::DARK_ORANGE } else { Color::ORANGE };
            draw_pie(shift_down_rpm, shift_up_rpm, color);
        }

        // Draw segment above shift_up_rpm
        if current_rpm > shift_up_rpm {
            draw_pie(shift_up_rpm, current_rpm, Color::GREEN);
            draw_pie(current_rpm, self.max_rpm, Color::DARK_GREEN);
        } else {
            draw_pie(shift_up_rpm, self.max_rpm, Color::DARK_GREEN);
        }
    }
}

/// Draws a wheel with its suspension and its contact. Returns its position.
fn draw_wheel(renderer: &dyn DebugRenderer, vehicle: &Vehicle, index: usize, body: BodyRef, size: f32) -> RVec3 {
    let w = &vehicle.wheels[index];
    let settings = w.settings.base();
    let body_transform = body.get_world_transform();

    // Calculate where the suspension attaches to the body in world space
    let position = body_transform * settings.position;
    let direction = body_transform.multiply_3x3(settings.suspension_direction);

    // Draw suspension
    let min_suspension_position = position + direction * settings.suspension_min_length;
    let max_suspension_position = position + direction * settings.suspension_max_length;
    renderer.draw_line(position, min_suspension_position, Color::RED);
    renderer.draw_line(min_suspension_position, max_suspension_position, Color::GREEN);

    // Draw current length
    let length = w.suspension_length;
    let wheel_position = position + direction * length;
    let color = if length < settings.suspension_min_length { Color::RED } else { Color::GREEN };
    renderer.draw_marker(wheel_position, color, size);

    // Draw wheel basis
    let [forward, up, right] =
        vehicle.get_wheel_local_basis(index as u32).map(|axis| body_transform.multiply_3x3(axis));
    let steering_axis = body_transform.multiply_3x3(settings.steering_axis);
    for (axis, color) in
        [(forward, Color::RED), (up, Color::GREEN), (right, Color::BLUE), (steering_axis, Color::YELLOW)]
    {
        renderer.draw_line(wheel_position, wheel_position + axis, color);
    }

    // Draw wheel
    let [c1, c2, c3] = [up, right, forward].map(|axis| Vec4::from_vec3(axis, 0.0));
    let mut transform = RMat44::with_translation(c1, c2, c3, wheel_position);
    transform.set_rotation(transform.get_rotation() * Mat44::rotation_y(-w.angle));
    let color = if length <= settings.suspension_min_length { Color::RED } else { Color::GREEN };
    let (half_width, radius) = (settings.width * 0.5, settings.radius);
    renderer.draw_cylinder(transform, half_width, radius, color, CastShadow::Off, DrawMode::Wireframe);

    // Draw contact
    if w.has_contact() {
        for (axis, color) in
            [(w.contact_normal, Color::YELLOW), (w.contact_longitudinal, Color::RED), (w.contact_lateral, Color::BLUE)]
        {
            renderer.draw_line(w.contact_position, w.contact_position + axis, color);
        }
    }
    wheel_position
}

/// The speed for the text.
fn km_per_hour(body: BodyRef) -> f64 {
    f64::from(body.get_linear_velocity().length()) * 3.6
}

impl WheeledVehicleController {
    pub(super) fn draw_wheeled(&self, renderer: &dyn DebugRenderer, vehicle: &Vehicle, body: BodyRef, size: f32) {
        // Draw RPM
        let (engine, transmission) = (self.get_engine(), self.get_transmission());
        let meter = &self.rpm_meter;
        let (position, forward, up) = meter.draw(renderer, vehicle, body, engine, transmission);

        if transmission.get_current_ratio() != 0.0 {
            // Draw the average wheel speed measured at clutch to compare engine RPM with wheel RPM
            let angle = engine.convert_rpm_to_angle(self.get_wheel_speed_at_clutch(vehicle));
            let end = position + Quat::rotation(forward, angle) * (up * 1.1 * meter.size);
            renderer.draw_line(position, end, Color::YELLOW);
        }

        // Draw current vehicle state
        let status = format!(
            "Forward: {:.1}, Right: {:.1}\nBrake: {:.1}, HandBrake: {:.1}\n\
             Gear: {}, Clutch: {:.1}\nEngineRPM: {:.0}, V: {:.1} km/h",
            self.forward_input,
            self.right_input,
            self.brake_input,
            self.hand_brake_input,
            transmission.get_current_gear(),
            transmission.get_clutch_friction(),
            engine.get_current_rpm(),
            km_per_hour(body)
        );
        renderer.draw_text_3d(body.get_position(), &status, Color::WHITE, size);

        for (index, (w, wheel)) in self.get_wheels().iter().zip(&vehicle.wheels).enumerate() {
            let wheel_position = draw_wheel(renderer, vehicle, index, body, size);
            let velocity = wheel.angular_velocity;
            if wheel.has_contact() {
                let text = format!(
                    "W: {velocity:.1}, S: {:.2}\nSlipLateral: {:.1}, SlipLong: {:.2}\nFrLateral: {:.1}, FrLong: {:.1}",
                    wheel.suspension_length,
                    radians_to_degrees(w.lateral_slip),
                    w.longitudinal_slip,
                    w.combined_lateral_friction,
                    w.combined_longitudinal_friction
                );
                renderer.draw_text_3d(wheel_position, &text, Color::WHITE, size);
            } else {
                // Draw 'no hit'
                renderer.draw_text_3d(wheel_position, &format!("W: {velocity:.1}"), Color::RED, size);
            }
        }
    }
}

/// The lean of a motorcycle, after its wheeled controller.
pub(super) fn draw_lean(renderer: &dyn DebugRenderer, vehicle: &Vehicle, body: BodyRef, target_lean: Vec3) {
    // Draw current and desired lean angle
    let center_of_mass = body.get_center_of_mass_position();
    let up = body.get_rotation() * vehicle.up;
    renderer.draw_arrow(center_of_mass, center_of_mass + up, Color::YELLOW, 0.1);
    renderer.draw_arrow(center_of_mass, center_of_mass + target_lean, Color::RED, 0.1);
}

impl TrackedVehicleController {
    pub(super) fn draw_tracked(&self, renderer: &dyn DebugRenderer, vehicle: &Vehicle, body: BodyRef, size: f32) {
        // Draw RPM
        let (engine, transmission) = (self.get_engine(), self.get_transmission());
        self.rpm_meter.draw(renderer, vehicle, body, engine, transmission);

        // Draw current vehicle state
        let status = format!(
            "Forward: {:.1}, LRatio: {:.1}, RRatio: {:.1}, Brake: {:.1}\n\
             Gear: {}, Clutch: {:.1}, EngineRPM: {:.0}, V: {:.1} km/h",
            self.get_forward_input(),
            self.get_left_ratio(),
            self.get_right_ratio(),
            self.get_brake_input(),
            transmission.get_current_gear(),
            transmission.get_clutch_friction(),
            engine.get_current_rpm(),
            km_per_hour(body)
        );
        renderer.draw_text_3d(body.get_position(), &status, Color::WHITE, size);

        for track in self.get_tracks() {
            // C++ reads outside of the wheels for a track without wheels
            let Some(wheel) = vehicle.wheels.get(track.driven_wheel as usize) else { continue };

            // Calculate where the suspension attaches to the body in world space
            let offset = wheel.settings.base().position - body.get_shape().get_center_of_mass();
            let position = body.get_center_of_mass_position() + body.get_rotation() * offset;
            renderer.draw_text_3d(position, &format!("W: {:.1}", track.angular_velocity), Color::WHITE, size);
        }

        for (index, wheel) in vehicle.wheels.iter().enumerate() {
            draw_wheel(renderer, vehicle, index, body, size);
            if wheel.has_contact() {
                let text = format!("S: {:.2}", wheel.suspension_length);
                renderer.draw_text_3d(wheel.contact_position, &text, Color::WHITE, size);
            }
        }
    }
}

impl VehicleConstraint {
    /// Draws the vehicle with its body, for [`Constraint::draw_constraint`].
    pub fn draw(&self, renderer: &dyn DebugRenderer, body: BodyRef) {
        self.get_controller().draw(renderer, self, body, self.base().draw_constraint_size);
    }
}
