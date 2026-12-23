// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::collectors::{ContactCastCollector, HitContext};
use crate::*;
use rustyjolt_geometry::{AddConvexRadius, GJKClosestPoint, PolygonConvexSupport, Support};
use rustyjolt_math::{Mat44, RMat44, RVec3, Vec3, std_max, std_min};

/// Casts the shape against a face with the padding, and lowers `fraction` to the first hit. C++:
/// `sCorrectFractionForCharacterPadding`.
fn correct_fraction_for_character_padding(
    shape: &Shape,
    start: Mat44,
    displacement: Vec3,
    scale: Vec3,
    polygon: &impl Support,
    fraction: &mut f32,
) -> bool {
    if shape.get_type() == EShapeType::Convex {
        let mut buffer = SupportBuffer::default();
        let Some(support) = shape.get_support_function(ESupportMode::IncludeConvexRadius, &mut buffer, scale) else {
            return false;
        };
        let mut gjk = GJKClosestPoint::default();
        let hit = gjk.cast_shape(start, displacement, DEFAULT_COLLISION_TOLERANCE, &support, polygon, *fraction);
        *fraction = hit.unwrap_or(*fraction);
        return hit.is_some();
    }
    match shape {
        Shape::RotatedTranslated(s) => correct_fraction_for_character_padding(
            s.get_inner_shape(),
            start * Mat44::rotation(s.get_rotation()),
            displacement,
            s.transform_scale(scale),
            polygon,
            fraction,
        ),
        Shape::Scaled(s) => correct_fraction_for_character_padding(
            s.get_inner_shape(),
            start,
            displacement,
            scale * s.get_scale(),
            polygon,
            fraction,
        ),
        // Each child runs, also after a hit
        _ if shape.get_type() == EShapeType::Compound => shape.compound_sub_shapes().iter().fold(false, |hit, s| {
            hit | correct_fraction_for_character_padding(
                s.get_shape(),
                start * s.get_local_transform_no_scale(scale),
                displacement,
                s.transform_scale(scale),
                polygon,
                fraction,
            )
        }),
        _ => false, // Not supported, as in C++
    }
}

impl CharacterVirtual {
    /// The first contact of a sweep of the shape with its padding, also one at the start.
    #[doc(hidden)]
    pub fn get_first_contact_for_sweep(
        &self,
        system: &PhysicsSystem,
        position: RVec3,
        displacement: Vec3,
        ignored_contacts: &[ContactKey],
        filters: &CharacterFilters,
    ) -> Option<CharacterContact> {
        let start = self.get_center_of_mass_transform_at(position, self.rotation, &self.base.shape);
        // The end of the cast counts too
        self.cast::<false>(system, start, displacement, 1.0 + f32::MIN_POSITIVE, ignored_contacts, filters)
    }

    /// The first contact that stops a movement, without those at the start. Its fraction keeps the padding away.
    #[doc(hidden)]
    pub fn validate_movement(
        &self,
        system: &PhysicsSystem,
        position: RVec3,
        displacement: Vec3,
        ignored_contacts: &[ContactKey],
        filters: &CharacterFilters,
    ) -> Option<CharacterContact> {
        let displacement_len_sq = displacement.length_sq();
        if displacement_len_sq < 1.0e-8 {
            return None;
        }
        let start = self.get_center_of_mass_transform_at(position, self.rotation, &self.base.shape);
        let padding_fraction = self.character_padding / displacement_len_sq.sqrt();
        let mut contact =
            self.cast::<true>(system, start, displacement, 1.0 + padding_fraction, ignored_contacts, filters)?;

        let mut character_padding = self.character_padding;
        let shape = if let Some(other) = &contact.character_b {
            let state = other.get_state();
            let com = state.get_center_of_mass_transform();
            character_padding += state.character_padding;
            TransformedShape::new(
                com.get_translation(),
                com.get_quaternion(),
                Some(state.shape),
                BodyID::INVALID,
                SubShapeIDCreator::default(),
            )
        } else {
            // Without a shape when the body is gone by now: then there is no face
            system.get_body_interface().get_transformed_shape(contact.key.body_b)
        };
        let mut face = Face::default();
        shape.get_supporting_face(
            contact.key.sub_shape_id_b,
            -contact.contact_normal,
            start.get_translation(),
            &mut face,
        );

        // Hit the face with the padding instead of the inner shape
        let corrected = face.len() >= 2
            && correct_fraction_for_character_padding(
                &self.base.shape,
                start.get_rotation(),
                displacement,
                Vec3::one(),
                &AddConvexRadius { object: PolygonConvexSupport(&face), radius: character_padding },
                &mut contact.fraction,
            );
        if !corrected {
            // Moves back, so that the padding does not hit the contact point
            contact.fraction = std_max(0.0, contact.fraction - padding_fraction);
        }
        contact.fraction = std_min(contact.fraction, 1.0);
        Some(contact)
    }

    /// The sweep of both functions: the contact with the lowest fraction below `max_fraction`.
    fn cast<const IGNORE_INITIAL_OVERLAP: bool>(
        &self,
        system: &PhysicsSystem,
        start: RMat44,
        displacement: Vec3,
        max_fraction: f32,
        ignored_contacts: &[ContactKey],
        filters: &CharacterFilters,
    ) -> Option<CharacterContact> {
        let mut settings = ShapeCastSettings {
            extra_convex_radius: if IGNORE_INITIAL_OVERLAP { 0.0 } else { self.character_padding },
            back_face_mode_triangles: self.back_face_mode,
            back_face_mode_convex: EBackFaceMode::IgnoreBackFaces,
            use_shrunken_shape_and_convex_radius: true,
            return_deepest_point: false,
            ..Default::default()
        };
        settings.base.active_edge_mode = EActiveEdgeMode::CollideOnlyWithActive;
        let body_filter = IgnoreSingleBodyFilterChained { body_id: self.inner_body_id, filter: filters.body };

        let base_offset = start.get_translation();
        // Only `validate_movement` changes the early out fraction
        let early_out = if IGNORE_INITIAL_OVERLAP {
            max_fraction
        } else {
            CollisionCollectorTraitsCastShape::INITIAL_EARLY_OUT_FRACTION
        };
        let mut collector = ContactCastCollector::<IGNORE_INITIAL_OVERLAP> {
            hits: HitContext::new(system, self, base_offset, early_out),
            displacement,
            ignored_contacts,
            contact: CharacterContact { fraction: max_fraction, ..Default::default() },
        };
        let shape_cast = RShapeCast::new(&self.base.shape, Vec3::one(), start, displacement);
        system.get_narrow_phase_query().cast_shape(
            &shape_cast,
            &settings,
            base_offset,
            &mut collector,
            filters.broad_phase_layer,
            filters.object_layer,
            &body_filter,
            filters.shape,
        );

        if let Some(characters) = &self.character_vs_character {
            collector.set_context(None);
            characters.cast_character(self, start, displacement, &settings, base_offset, &mut collector);
        }

        let contact = collector.contact;
        (!contact.key.body_b.is_invalid() || !contact.key.character_id_b.is_invalid()).then_some(contact)
    }
}
