// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::bits::invalid;
use crate::*;
use rustyjolt_geometry::Plane;
use rustyjolt_math::{RVec3, Vec3, cos, degrees_to_radians};
use rustyjolt_stream::{BinaryState, StreamIn};
use std::io::{Result, Write};

/// Beyond this cosine there is no maximum slope.
const NO_MAX_SLOPE_ANGLE: f32 = 0.9999;

/// The settings that all characters have.
#[derive(Clone)]
pub struct CharacterBaseSettings {
    /// The up direction.
    pub up: Vec3,
    /// A plane in the space of the character: only a contact behind it can support the character.
    pub supporting_volume: Plane,
    /// The steepest slope that the character can walk on (radians).
    pub max_slope_angle: f32,
    /// Removes ghost contacts with internal edges of a mesh, which costs time.
    pub enhanced_internal_edge_removal: bool,
    /// The volume of the character, usually a capsule with its bottom at the origin. A character cannot be made without
    /// it.
    pub shape: Option<Shape>,
}

impl Default for CharacterBaseSettings {
    fn default() -> Self {
        Self {
            up: Vec3::axis_y(),
            supporting_volume: Plane::new(Vec3::axis_y(), -1.0e10),
            max_slope_angle: degrees_to_radians(50.0),
            enhanced_internal_edge_removal: false,
            shape: None,
        }
    }
}

/// What the character stands on.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum EGroundState {
    /// On the ground, and can move freely.
    OnGround,
    /// On a slope that is too steep to go up.
    OnSteepGround,
    /// Touches something that does not support it, and must fall.
    NotSupported,
    /// Touches nothing.
    #[default]
    InAir,
}

impl BinaryState for EGroundState {
    fn save_binary_state(&self, stream: &mut dyn Write) -> Result<()> {
        (*self as u32).save_binary_state(stream)
    }

    fn restore_binary_state(&mut self, stream: &mut StreamIn) -> Result<()> {
        let mut value = *self as u32;
        value.restore_binary_state(stream)?;
        let states = [Self::OnGround, Self::OnSteepGround, Self::NotSupported, Self::InAir];
        *self = *states.get(value as usize).ok_or_else(|| invalid("Not an EGroundState"))?;
        Ok(())
    }
}

/// What [`Character`](crate::Character) and `CharacterVirtual` have in common: the shape, the slopes and the ground.
#[derive(Clone)]
pub struct CharacterBase {
    pub(crate) shape: Shape,
    pub(crate) up: Vec3,
    supporting_volume: Plane,
    cos_max_slope_angle: f32,
    pub(crate) ground_state: EGroundState,
    pub(crate) ground_body_id: BodyID,
    pub(crate) ground_sub_shape_id: SubShapeID,
    pub(crate) ground_position: RVec3,
    pub(crate) ground_normal: Vec3,
    pub(crate) ground_velocity: Vec3,
    pub(crate) ground_material: PhysicsMaterialRef,
    pub(crate) ground_user_data: u64,
}

impl CharacterBase {
    /// A character in the air. `Err` when the settings have no shape.
    pub fn new(settings: &CharacterBaseSettings) -> std::result::Result<Self, CreateBodyError> {
        let shape = settings.shape.clone();
        Ok(Self {
            shape: shape.ok_or_else(|| CreateBodyError::Shape(ShapeError("No shape present!".into())))?,
            up: settings.up,
            supporting_volume: settings.supporting_volume,
            cos_max_slope_angle: cos(settings.max_slope_angle),
            ground_state: EGroundState::InAir,
            ground_body_id: BodyID::INVALID,
            ground_sub_shape_id: SubShapeID::default(),
            ground_position: RVec3::zero(),
            ground_normal: Vec3::zero(),
            ground_velocity: Vec3::zero(),
            ground_material: default_physics_material().clone(),
            ground_user_data: 0,
        })
    }

    /// Sets the steepest slope that the character can walk on (radians).
    pub fn set_max_slope_angle(&mut self, max_slope_angle: f32) {
        self.cos_max_slope_angle = cos(max_slope_angle);
    }

    /// The cosine of the maximum slope angle.
    pub fn get_cos_max_slope_angle(&self) -> f32 {
        self.cos_max_slope_angle
    }

    /// Sets the up direction.
    pub fn set_up(&mut self, up: Vec3) {
        self.up = up;
    }

    /// The up direction.
    pub fn get_up(&self) -> Vec3 {
        self.up
    }

    /// Only a contact behind this plane can support the character.
    pub fn get_supporting_volume(&self) -> Plane {
        self.supporting_volume
    }

    /// See [`get_supporting_volume`](Self::get_supporting_volume).
    pub fn set_supporting_volume(&mut self, plane: Plane) {
        self.supporting_volume = plane;
    }

    /// If the system of slopes is off: the maximum angle is close to 0.
    #[allow(dead_code)] // For `CharacterVirtual`
    pub(crate) fn has_no_max_slope(&self) -> bool {
        self.cos_max_slope_angle > NO_MAX_SLOPE_ANGLE
    }

    /// If a surface with this normal is too steep to walk on.
    pub fn is_slope_too_steep(&self, normal: Vec3) -> bool {
        self.cos_max_slope_angle < NO_MAX_SLOPE_ANGLE && normal.dot(self.up) < self.cos_max_slope_angle
    }

    /// The current shape.
    pub fn get_shape(&self) -> &Shape {
        &self.shape
    }

    /// What the character stands on.
    pub fn get_ground_state(&self) -> EGroundState {
        self.ground_state
    }

    /// If the ground is [`OnGround`](EGroundState::OnGround) or [`OnSteepGround`](EGroundState::OnSteepGround).
    pub fn is_supported(&self) -> bool {
        matches!(self.ground_state, EGroundState::OnGround | EGroundState::OnSteepGround)
    }

    /// The contact point with the ground.
    pub fn get_ground_position(&self) -> RVec3 {
        self.ground_position
    }

    /// The contact normal with the ground.
    pub fn get_ground_normal(&self) -> Vec3 {
        self.ground_normal
    }

    /// The velocity of the ground in world space.
    pub fn get_ground_velocity(&self) -> Vec3 {
        self.ground_velocity
    }

    /// The material of the ground.
    pub fn get_ground_material(&self) -> &PhysicsMaterialRef {
        &self.ground_material
    }

    /// The body of the ground, which can be removed by now.
    pub fn get_ground_body_id(&self) -> BodyID {
        self.ground_body_id
    }

    /// The part of the ground body.
    pub fn get_ground_sub_shape_id(&self) -> SubShapeID {
        self.ground_sub_shape_id
    }

    /// The user data of the ground body.
    pub fn get_ground_user_data(&self) -> u64 {
        self.ground_user_data
    }

    /// Saves the ground, without its material and user data.
    pub fn save_state(&self, stream: &mut StateRecorder) -> Result<()> {
        self.ground_state.save_binary_state(stream)?;
        self.ground_body_id.save_binary_state(stream)?;
        self.ground_sub_shape_id.save_binary_state(stream)?;
        self.ground_position.save_binary_state(stream)?;
        self.ground_normal.save_binary_state(stream)?;
        self.ground_velocity.save_binary_state(stream)
    }

    /// Restores what [`save_state`](Self::save_state) saved. The material and the user data get their defaults.
    pub fn restore_state(&mut self, stream: &mut StateRecorder) -> Result<()> {
        let stream = &mut StreamIn::without_factory(stream);
        self.ground_state.restore_binary_state(stream)?;
        self.ground_body_id.restore_binary_state(stream)?;
        self.ground_sub_shape_id.restore_binary_state(stream)?;
        self.ground_position.restore_binary_state(stream)?;
        self.ground_normal.restore_binary_state(stream)?;
        self.ground_velocity.restore_binary_state(stream)?;
        self.ground_user_data = 0;
        self.ground_material = default_physics_material().clone();
        Ok(())
    }
}

/// The functions of [`CharacterBase`] that only read, for the `impl` of a character with a field `base`.
#[allow(unused_macros)] // Until the characters are there
macro_rules! character_base_getters {
    () => {
        /// The part that all characters have.
        pub fn base(&self) -> &crate::CharacterBase {
            &self.base
        }

        /// See [`CharacterBase::get_cos_max_slope_angle`](crate::CharacterBase::get_cos_max_slope_angle).
        pub fn get_cos_max_slope_angle(&self) -> f32 {
            self.base.get_cos_max_slope_angle()
        }

        /// The up direction.
        pub fn get_up(&self) -> rustyjolt_math::Vec3 {
            self.base.get_up()
        }

        /// Only a contact behind this plane can support the character.
        pub fn get_supporting_volume(&self) -> rustyjolt_geometry::Plane {
            self.base.get_supporting_volume()
        }

        /// If a surface with this normal is too steep to walk on.
        pub fn is_slope_too_steep(&self, normal: rustyjolt_math::Vec3) -> bool {
            self.base.is_slope_too_steep(normal)
        }

        /// The current shape.
        pub fn get_shape(&self) -> &crate::Shape {
            self.base.get_shape()
        }

        /// What the character stands on.
        pub fn get_ground_state(&self) -> crate::EGroundState {
            self.base.get_ground_state()
        }

        /// If the character stands on the ground, also on a steep one.
        pub fn is_supported(&self) -> bool {
            self.base.is_supported()
        }

        /// The contact point with the ground.
        pub fn get_ground_position(&self) -> rustyjolt_math::RVec3 {
            self.base.get_ground_position()
        }

        /// The contact normal with the ground.
        pub fn get_ground_normal(&self) -> rustyjolt_math::Vec3 {
            self.base.get_ground_normal()
        }

        /// The velocity of the ground in world space.
        pub fn get_ground_velocity(&self) -> rustyjolt_math::Vec3 {
            self.base.get_ground_velocity()
        }

        /// The material of the ground.
        pub fn get_ground_material(&self) -> &crate::PhysicsMaterialRef {
            self.base.get_ground_material()
        }

        /// The body of the ground, which can be removed by now.
        pub fn get_ground_body_id(&self) -> crate::BodyID {
            self.base.get_ground_body_id()
        }

        /// The part of the ground body.
        pub fn get_ground_sub_shape_id(&self) -> crate::SubShapeID {
            self.base.get_ground_sub_shape_id()
        }

        /// The user data of the ground body.
        pub fn get_ground_user_data(&self) -> u64 {
            self.base.get_ground_user_data()
        }
    };
}
#[allow(unused_imports)]
pub(crate) use character_base_getters;

#[cfg(test)]
mod tests {
    use super::*;

    fn character() -> CharacterBase {
        let shape = Some(SphereShape::new(1.0, None).unwrap().into());
        CharacterBase::new(&CharacterBaseSettings { shape, ..Default::default() }).unwrap()
    }

    #[test]
    fn slopes() {
        let mut c = character();
        assert!(!c.is_slope_too_steep(Vec3::axis_y()));
        assert!(c.is_slope_too_steep(Vec3::axis_x()));
        c.set_up(Vec3::axis_x());
        assert!(!c.is_slope_too_steep(Vec3::axis_x()));
        c.set_max_slope_angle(0.0);
        assert!(!c.is_slope_too_steep(Vec3::axis_y()) && c.has_no_max_slope());
        assert!(CharacterBase::new(&CharacterBaseSettings::default()).is_err());
    }

    #[test]
    fn state() {
        let mut c = character();
        assert!(!c.is_supported());
        c.ground_state = EGroundState::NotSupported;
        assert!(!c.is_supported());
        c.ground_state = EGroundState::OnSteepGround;
        c.ground_body_id = BodyID::new(3);
        c.ground_sub_shape_id = SubShapeID::from_value(7);
        c.ground_position = RVec3::new(1.0, 2.0, 3.0);
        c.ground_normal = Vec3::axis_z();
        c.ground_velocity = Vec3::new(4.0, 5.0, 6.0);
        let mut state = StateRecorder::default();
        c.save_state(&mut state).unwrap();
        let mut other = character();
        other.ground_user_data = 5;
        other.ground_material = std::sync::Arc::new(PhysicsMaterialSimple::default());
        other.restore_state(&mut state).unwrap();
        assert!(other.is_supported());
        assert_eq!(
            (other.get_ground_body_id(), other.get_ground_sub_shape_id()),
            (c.ground_body_id, c.ground_sub_shape_id)
        );
        assert_eq!((other.get_ground_position(), other.get_ground_normal()), (c.ground_position, Vec3::axis_z()));
        assert_eq!(other.get_ground_velocity(), c.ground_velocity);
        assert_eq!(other.get_ground_user_data(), 0);
        assert!(std::sync::Arc::ptr_eq(other.get_ground_material(), default_physics_material()));

        let mut bad = StateRecorder::default();
        4_u32.save_binary_state(&mut bad).unwrap();
        assert!(other.restore_state(&mut bad).is_err());
    }
}
