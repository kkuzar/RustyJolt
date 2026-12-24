// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! C++: `BodyManager::Draw`.

use crate::soft_body::{ESoftBodyConstraintColor, SoftBodyMotionProperties};
use crate::*;
use rustyjolt_debug::{DebugRenderer, DrawSwitches};
use rustyjolt_geometry::AABox;
use rustyjolt_math::{Color, Mat44, RMat44, Vec3, std_max, std_min};

/// What the color of a shape says. C++: `BodyManager::EShapeColor`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EShapeColor {
    /// Each body has a color of its own.
    InstanceColor,
    /// By the class of the shape.
    ShapeTypeColor,
    /// Static is grey, kinematic is green, each dynamic body has a color of its own.
    MotionTypeColor,
    /// Static is grey, an active kinematic body is green, an active dynamic body yellow, a sleeping body red.
    SleepColor,
    /// Static is grey, each island has a color of its own, a body without an island is light grey.
    IslandColor,
    /// The colors of the materials.
    MaterialColor,
}

/// What [`PhysicsSystem::draw_bodies`] draws. C++: `BodyManager::DrawSettings`, and in `switches` the static members of
/// the shapes.
#[derive(Clone, Copy, Debug)]
pub struct BodyDrawSettings {
    /// Draw the support function of convex shapes.
    pub draw_get_support_function: bool,
    /// With the support function, also which direction gives which point.
    pub draw_support_direction: bool,
    /// Draw the faces that the supporting face function returns.
    pub draw_get_supporting_face: bool,
    /// Draw the shapes.
    pub draw_shape: bool,
    /// Draw the shapes as wire frames.
    pub draw_shape_wireframe: bool,
    /// The colors of the shapes.
    pub draw_shape_color: EShapeColor,
    /// Draw the bounding box of each body.
    pub draw_bounding_box: bool,
    /// Draw the center of mass transform.
    pub draw_center_of_mass_transform: bool,
    /// Draw the world transform.
    pub draw_world_transform: bool,
    /// Draw the linear and angular velocity.
    pub draw_velocity: bool,
    /// Draw the mass, and the box with the same inertia.
    pub draw_mass_and_inertia: bool,
    /// Draw what decides if a body can sleep.
    pub draw_sleep_stats: bool,
    /// Draw the vertices of soft bodies.
    pub draw_soft_body_vertices: bool,
    /// Draw the velocities of the vertices of soft bodies.
    pub draw_soft_body_vertex_velocities: bool,
    /// Draw the edge constraints of soft bodies.
    pub draw_soft_body_edge_constraints: bool,
    /// Draw the bend constraints of soft bodies.
    pub draw_soft_body_bend_constraints: bool,
    /// Draw the volume constraints of soft bodies.
    pub draw_soft_body_volume_constraints: bool,
    /// Draw the skin constraints of soft bodies.
    pub draw_soft_body_skin_constraints: bool,
    /// Draw the long range attachment constraints of soft bodies.
    pub draw_soft_body_lra_constraints: bool,
    /// Draw the rods of soft bodies.
    pub draw_soft_body_rods: bool,
    /// Draw the orientation and the angular velocity of the rods of soft bodies.
    pub draw_soft_body_rod_states: bool,
    /// Draw the bend and twist constraints of the rods of soft bodies.
    pub draw_soft_body_rod_bend_twist_constraints: bool,
    /// Draw the predicted bounds of soft bodies.
    pub draw_soft_body_predicted_bounds: bool,
    /// The colors of the constraints of soft bodies.
    pub draw_soft_body_constraint_color: ESoftBodyConstraintColor,
    /// The switches of the shapes.
    pub switches: DrawSwitches,
}

impl Default for BodyDrawSettings {
    fn default() -> Self {
        Self {
            draw_get_support_function: false,
            draw_support_direction: false,
            draw_get_supporting_face: false,
            draw_shape: true,
            draw_shape_wireframe: false,
            draw_shape_color: EShapeColor::MotionTypeColor,
            draw_bounding_box: false,
            draw_center_of_mass_transform: false,
            draw_world_transform: false,
            draw_velocity: false,
            draw_mass_and_inertia: false,
            draw_sleep_stats: false,
            draw_soft_body_vertices: false,
            draw_soft_body_vertex_velocities: false,
            draw_soft_body_edge_constraints: false,
            draw_soft_body_bend_constraints: false,
            draw_soft_body_volume_constraints: false,
            draw_soft_body_skin_constraints: false,
            draw_soft_body_lra_constraints: false,
            draw_soft_body_rods: false,
            draw_soft_body_rod_states: false,
            draw_soft_body_rod_bend_twist_constraints: false,
            draw_soft_body_predicted_bounds: false,
            draw_soft_body_constraint_color: ESoftBodyConstraintColor::ConstraintType,
            switches: DrawSwitches::default(),
        }
    }
}

/// Selects the bodies to draw. C++: `BodyDrawFilter`. It runs while all bodies are locked: it must not lock.
pub trait BodyDrawFilter {
    /// If the body is drawn.
    fn should_draw(&self, _body: BodyRef) -> bool {
        true
    }
}

/// C++: `ShapeFunctions::mColor`. A shape of the user is black, as a C++ shape that does not set its color.
fn shape_type_color(sub_type: EShapeSubType) -> Color {
    match sub_type {
        EShapeSubType::Sphere
        | EShapeSubType::Box
        | EShapeSubType::Triangle
        | EShapeSubType::Capsule
        | EShapeSubType::TaperedCapsule
        | EShapeSubType::Cylinder
        | EShapeSubType::ConvexHull
        | EShapeSubType::TaperedCylinder => Color::GREEN,
        EShapeSubType::StaticCompound => Color::ORANGE,
        EShapeSubType::MutableCompound => Color::DARK_ORANGE,
        EShapeSubType::RotatedTranslated => Color::BLUE,
        EShapeSubType::Scaled => Color::YELLOW,
        EShapeSubType::OffsetCenterOfMass => Color::CYAN,
        EShapeSubType::Mesh => Color::RED,
        EShapeSubType::HeightField => Color::PURPLE,
        EShapeSubType::SoftBody => Color::DARK_GREEN,
        EShapeSubType::Plane => Color::DARK_RED,
        _ => Color::BLACK,
    }
}

fn body_color(body: BodyRef, shape_color: EShapeColor) -> Color {
    if body.is_sensor() {
        return Color::YELLOW;
    }
    let distinct = || Color::get_distinct_color(body.get_id().get_index() as usize);
    let by_motion_type = |kinematic: Color, dynamic: &dyn Fn() -> Color| match body.get_motion_type() {
        EMotionType::Static => Color::GREY,
        EMotionType::Kinematic => kinematic,
        EMotionType::Dynamic => dynamic(),
    };
    let when_active = |color| if body.is_active() { color } else { Color::RED };
    match shape_color {
        EShapeColor::InstanceColor => distinct(),
        EShapeColor::ShapeTypeColor => shape_type_color(body.get_shape().get_sub_type()),
        EShapeColor::MotionTypeColor => by_motion_type(Color::GREEN, &distinct),
        EShapeColor::SleepColor => by_motion_type(when_active(Color::GREEN), &|| when_active(Color::YELLOW)),
        EShapeColor::IslandColor => {
            if body.get_motion_type() == EMotionType::Static {
                return Color::GREY;
            }
            match body.get_island_index_internal() {
                u32::MAX => Color::LIGHT_GREY, // `Body::cInactiveIndex`
                index => Color::get_distinct_color(index as usize),
            }
        }
        EShapeColor::MaterialColor => Color::WHITE,
    }
}

fn draw_body(
    body: BodyRef,
    settings: &BodyDrawSettings,
    time_before_sleep: f32,
    renderer: &(dyn DebugRenderer + 'static),
) {
    let color = body_color(body, settings.draw_shape_color);
    let com = body.get_center_of_mass_transform();
    if settings.draw_get_support_function {
        let direction = settings.draw_support_direction;
        body.get_shape().draw_get_support_function(renderer, com, Vec3::one(), color, direction);
    }
    if settings.draw_get_supporting_face {
        body.get_shape().draw_get_supporting_face(renderer, com, Vec3::one());
    }
    if settings.draw_shape {
        let shape_settings = ShapeDrawSettings {
            color,
            use_material_colors: settings.draw_shape_color == EShapeColor::MaterialColor,
            wireframe: settings.draw_shape_wireframe || body.is_sensor(),
            switches: settings.switches,
        };
        body.get_shape().draw(renderer, com, Vec3::one(), &shape_settings);
    }
    if settings.draw_bounding_box {
        renderer.draw_wire_box(&body.get_world_space_bounds(), color);
    }
    if settings.draw_center_of_mass_transform {
        renderer.draw_coordinate_system(com, 0.2);
    }
    if settings.draw_world_transform {
        renderer.draw_coordinate_system(body.get_world_transform(), 0.2);
    }
    if settings.draw_velocity {
        let position = body.get_center_of_mass_position();
        renderer.draw_arrow(position, position + body.get_linear_velocity(), Color::GREEN, 0.1);
        renderer.draw_arrow(position, position + body.get_angular_velocity(), Color::RED, 0.1);
    }
    if settings.draw_mass_and_inertia && body.is_dynamic() {
        draw_mass_and_inertia(body, renderer);
    }
    if settings.draw_sleep_stats && body.is_dynamic() && body.is_active() {
        draw_sleep_stats(body, time_before_sleep, renderer);
    }
    if let Some(soft) = body.get_soft_body() {
        draw_soft_body(&soft, body.get_center_of_mass_transform(), settings, renderer);
    }
}

fn draw_soft_body(
    soft: &SoftBodyMotionProperties,
    com: RMat44,
    settings: &BodyDrawSettings,
    renderer: &(dyn DebugRenderer + 'static),
) {
    let color = settings.draw_soft_body_constraint_color;
    if settings.draw_soft_body_vertices {
        soft.draw_vertices(renderer, com);
    }
    if settings.draw_soft_body_vertex_velocities {
        soft.draw_vertex_velocities(renderer, com);
    }
    if settings.draw_soft_body_edge_constraints {
        soft.draw_edge_constraints(renderer, com, color);
    }
    if settings.draw_soft_body_rods {
        soft.draw_rods(renderer, com, color);
    }
    if settings.draw_soft_body_rod_states {
        soft.draw_rod_states(renderer, com, color);
    }
    if settings.draw_soft_body_rod_bend_twist_constraints {
        soft.draw_rod_bend_twist_constraints(renderer, com, color);
    }
    if settings.draw_soft_body_bend_constraints {
        soft.draw_bend_constraints(renderer, com, color);
    }
    if settings.draw_soft_body_volume_constraints {
        soft.draw_volume_constraints(renderer, com, color);
    }
    if settings.draw_soft_body_skin_constraints {
        soft.draw_skin_constraints(renderer, com, color);
    }
    if settings.draw_soft_body_lra_constraints {
        soft.draw_lra_constraints(renderer, com, color);
    }
    if settings.draw_soft_body_predicted_bounds {
        soft.draw_predicted_bounds(renderer, com);
    }
}

fn draw_mass_and_inertia(body: BodyRef, renderer: &(dyn DebugRenderer + 'static)) {
    let inverse_mass = body.get_inverse_mass();
    let inverse_inertia = body.get_inverse_inertia_diagonal();
    if inverse_mass <= 0.0 || Vec3::equals(inverse_inertia, Vec3::zero()).test_any_xyz_true() {
        return;
    }
    let mass = 1.0 / inverse_mass;
    let size = MassProperties::get_equivalent_solid_box_size(mass, inverse_inertia.reciprocal());
    let matrix = body.get_center_of_mass_transform() * Mat44::rotation(body.get_inertia_rotation());
    renderer.draw_wire_box_transformed(matrix, &AABox { min: -0.5 * size, max: 0.5 * size }, Color::ORANGE);
    renderer.draw_text_3d(body.get_center_of_mass_position(), &format!("{mass:.2}"), Color::ORANGE, 0.2);
}

fn draw_sleep_stats(body: BodyRef, time_before_sleep: f32, renderer: &(dyn DebugRenderer + 'static)) {
    let (timer, spheres) = body.get_sleep_state();
    let green = std_min(std_max(255.0 * timer / time_before_sleep, 0.0), 255.0) as u8;
    let color = Color::new(0, 255 - green, green);
    renderer.draw_text_3d(body.get_center_of_mass_position(), &format!("t: {timer:.1}"), color, 0.2);
    for (center, radius) in spheres {
        renderer.draw_marker(center, color, radius);
    }
}

impl BodyManager {
    /// Draws the bodies that are in the broad phase. C++: `Draw`. All bodies are locked while the renderer runs.
    pub fn draw(
        &self,
        settings: &BodyDrawSettings,
        physics_settings: &PhysicsSettings,
        renderer: &(dyn DebugRenderer + 'static),
        filter: Option<&dyn BodyDrawFilter>,
    ) {
        let ids = self.get_body_ids();
        let lock = self.lock_all_bodies();
        let bodies = lock.bodies();
        for body in ids.into_iter().filter_map(|id| bodies.try_get(id)) {
            if body.is_in_broad_phase() && filter.is_none_or(|filter| filter.should_draw(body)) {
                draw_body(body, settings, physics_settings.time_before_sleep, renderer);
            }
        }
    }
}
