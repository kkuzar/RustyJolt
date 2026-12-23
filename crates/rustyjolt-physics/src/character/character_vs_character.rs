// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::*;
use rustyjolt_core::sync::RwLock;
use rustyjolt_geometry::ray_aabox_hits_direction;
use rustyjolt_math::{Quat, RMat44, RVec3, Vec3};
use std::sync::Arc;

/// The center of mass transform of the shape of a character, without the correction for the padding of C++.
pub(crate) fn character_center_of_mass_transform(
    position: RVec3,
    rotation: Quat,
    shape_offset: Vec3,
    shape: &Shape,
    padding_offset: Vec3,
) -> RMat44 {
    let transform = RMat44::rotation_translation(rotation, position);
    transform.pre_translated(shape_offset + shape.get_center_of_mass()).post_translated(padding_offset)
}

/// What other characters can read of a [`CharacterVirtual`].
#[derive(Clone)]
#[allow(missing_docs)]
pub struct CharacterState {
    pub position: RVec3,
    pub rotation: Quat,
    pub shape: Shape,
    pub shape_offset: Vec3,
    pub up: Vec3,
    pub character_padding: f32,
    pub linear_velocity: Vec3,
    pub user_data: u64,
    /// False after the character is destroyed or dropped.
    pub is_alive: bool,
}

impl CharacterState {
    /// See [`CharacterVirtual::get_center_of_mass_transform`].
    pub fn get_center_of_mass_transform(&self) -> RMat44 {
        let padding_offset = self.up * self.character_padding;
        character_center_of_mass_transform(self.position, self.rotation, self.shape_offset, &self.shape, padding_offset)
    }
}

/// A character as others see it, where C++ has a pointer to it. The character writes a copy of its state here after
/// each change, so no character ever borrows another one.
pub struct CharacterHandle {
    id: CharacterID,
    state: RwLock<CharacterState>,
}

impl CharacterHandle {
    pub(crate) fn new(id: CharacterID, state: CharacterState) -> Self {
        Self { id, state: RwLock::new(state) }
    }

    /// The ID of the character.
    pub fn get_id(&self) -> CharacterID {
        self.id
    }

    /// A copy of the state.
    pub fn get_state(&self) -> CharacterState {
        self.state.read().unwrap().clone()
    }

    pub(crate) fn set_state(&self, state: CharacterState) {
        *self.state.write().unwrap() = state;
    }

    pub(crate) fn set_dead(&self) {
        self.state.write().unwrap().is_alive = false;
    }
}

/// A collector of `CollideShape` that is told against which character it collides.
pub trait CharacterCollideShapeCollector:
    CollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape>
{
    /// The character of the next hits, `None` after the last one. C++ passes it in `SetUserData`.
    fn set_other_character(&mut self, other: Option<&Arc<CharacterHandle>>);
}

/// As [`CharacterCollideShapeCollector`], for `CastShape`.
pub trait CharacterCastShapeCollector: CollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape> {
    /// The character of the next hits, `None` after the last one. C++ passes it in `SetUserData`.
    fn set_other_character(&mut self, other: Option<&Arc<CharacterHandle>>);
}

/// Finds the collisions of a character with other characters.
pub trait CharacterVsCharacterCollision: Send + Sync {
    /// Collides `character` with the others. The shapes have no padding.
    fn collide_character(
        &self,
        character: &CharacterVirtual,
        center_of_mass_transform: RMat44,
        settings: &CollideShapeSettings,
        base_offset: RVec3,
        collector: &mut dyn CharacterCollideShapeCollector,
    );

    /// Casts the shape of `character` against the others. The shapes have no padding.
    fn cast_character(
        &self,
        character: &CharacterVirtual,
        center_of_mass_transform: RMat44,
        direction: Vec3,
        settings: &ShapeCastSettings,
        base_offset: RVec3,
        collector: &mut dyn CharacterCastShapeCollector,
    );
}

/// Tests all characters of a list, in the order in which they were added.
#[derive(Default)]
pub struct CharacterVsCharacterCollisionSimple {
    characters: RwLock<Vec<Arc<CharacterHandle>>>,
}

impl CharacterVsCharacterCollisionSimple {
    /// Adds a character, see [`CharacterVirtual::get_handle`].
    pub fn add(&self, character: Arc<CharacterHandle>) {
        self.characters.write().unwrap().push(character);
    }

    /// Removes a character, the others keep their order.
    pub fn remove(&self, character: &CharacterHandle) {
        let mut characters = self.characters.write().unwrap();
        if let Some(i) = characters.iter().position(|c| std::ptr::eq(c.as_ref(), character)) {
            characters.remove(i);
        }
    }

    /// The living characters other than `character`. A copy, so that no lock is held during a callback, which can
    /// change the list.
    fn others(&self, character: &CharacterVirtual) -> impl Iterator<Item = (Arc<CharacterHandle>, CharacterState)> {
        let own = Arc::as_ptr(character.get_handle());
        let characters = self.characters.read().unwrap().clone();
        characters.into_iter().filter(move |c| Arc::as_ptr(c) != own).filter_map(|c| {
            let state = c.get_state();
            state.is_alive.then_some((c, state))
        })
    }
}

impl CharacterVsCharacterCollision for CharacterVsCharacterCollisionSimple {
    fn collide_character(
        &self,
        character: &CharacterVirtual,
        center_of_mass_transform: RMat44,
        settings: &CollideShapeSettings,
        base_offset: RVec3,
        collector: &mut dyn CharacterCollideShapeCollector,
    ) {
        // Relative to the base offset. The shapes have no padding, the character corrects for that
        let transform1 = center_of_mass_transform.post_translated(-base_offset).to_mat44();
        let shape1 = character.get_shape();
        let bounds1 = shape1.get_world_space_bounds(transform1, Vec3::one());

        for (other, state) in self.others(character) {
            if collector.should_early_out() {
                break;
            }
            let transform2 = state.get_center_of_mass_transform().post_translated(-base_offset).to_mat44();
            // With the padding of the other one, to find its outer shell
            let mut settings2 = *settings;
            settings2.max_separation_distance = settings.max_separation_distance + state.character_padding;
            let mut bounds2 = state.shape.get_world_space_bounds(transform2, Vec3::one());
            bounds2.expand_by(Vec3::replicate(settings2.max_separation_distance));
            if !bounds1.overlaps(&bounds2) {
                continue;
            }
            collector.set_other_character(Some(&other));
            CollisionDispatch::collide_shape_vs_shape(
                shape1,
                &state.shape,
                Vec3::one(),
                Vec3::one(),
                &transform1,
                &transform2,
                SubShapeIDCreator::default(),
                SubShapeIDCreator::default(),
                &settings2,
                collector,
                ShapeFilterArg::default(),
            );
        }
        collector.set_other_character(None);
    }

    fn cast_character(
        &self,
        character: &CharacterVirtual,
        center_of_mass_transform: RMat44,
        direction: Vec3,
        settings: &ShapeCastSettings,
        base_offset: RVec3,
        collector: &mut dyn CharacterCastShapeCollector,
    ) {
        let transform1 = center_of_mass_transform.post_translated(-base_offset).to_mat44();
        let shape_cast = ShapeCast::new(character.get_shape(), Vec3::one(), transform1, direction);
        let origin = shape_cast.shape_world_bounds.get_center();
        let extents = shape_cast.shape_world_bounds.get_extent() + Vec3::replicate(settings.extra_convex_radius);

        for (other, state) in self.others(character) {
            if collector.should_early_out() {
                break;
            }
            let transform2 = state.get_center_of_mass_transform().post_translated(-base_offset).to_mat44();
            let mut settings2 = *settings;
            settings2.extra_convex_radius = settings.extra_convex_radius + state.character_padding;
            let mut bounds2 = state.shape.get_world_space_bounds(transform2, Vec3::one());
            bounds2.expand_by(extents + Vec3::replicate(state.character_padding));
            if !ray_aabox_hits_direction(origin, direction, &bounds2) {
                continue;
            }
            collector.set_other_character(Some(&other));
            CollisionDispatch::cast_shape_vs_shape_world_space(
                &shape_cast,
                &settings2,
                &state.shape,
                Vec3::one(),
                ShapeFilterArg::default(),
                &transform2,
                SubShapeIDCreator::default(),
                SubShapeIDCreator::default(),
                collector,
            );
        }
        collector.set_other_character(None);
    }
}
