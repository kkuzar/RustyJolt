// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{
    BodyID, CollisionResult, DEFAULT_COLLISION_TOLERANCE, DEFAULT_INTERNAL_EDGE_REMOVAL_VERTEX_TOLERANCE_SQ,
    DEFAULT_PENETRATION_TOLERANCE, SubShapeID,
};
use rustyjolt_core::StaticArray;
use rustyjolt_math::Vec3;
use std::ops::{Deref, DerefMut};

/// How to treat inactive edges. An edge is active when it has no neighbour, or when the angle between the two faces is
/// large.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum EActiveEdgeMode {
    /// No collisions with inactive edges. In a simulation this gives fewer ghost collisions.
    #[default]
    CollideOnlyWithActive,
    /// Collisions with all edges.
    CollideWithAll,
}

/// How to treat the back of a surface or triangle.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum EBackFaceMode {
    /// No collisions with the back.
    #[default]
    IgnoreBackFaces,
    /// Also collisions with the back.
    CollideWithBackFaces,
}

/// If the result of `CastShape` and `CollideShape` must have the colliding faces.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ECollectFacesMode {
    /// With faces.
    CollectFaces,
    /// Without faces.
    #[default]
    NoFaces,
}

/// The vertices of a colliding face, at most 32. C++ calls it `CollideShapeResult::Face`.
///
/// C++ does not initialize its 32 vertices. Here most faces need only the place for 4, because to fill and copy the
/// large array takes longer than a collision of two spheres.
#[derive(Clone, Debug)]
#[expect(clippy::large_enum_variant, reason = "the small variant is there to not touch the memory of the large one")]
pub enum Face {
    /// Nothing, an edge, a triangle or a rectangle.
    Few(StaticArray<Vec3, 4>),
    /// Any other polygon.
    Many(StaticArray<Vec3, 32>),
}

impl Face {
    /// Adds a vertex at the end; panics when there are 32.
    #[inline]
    pub fn push(&mut self, v: Vec3) {
        match self {
            Self::Few(few) if few.len() < 4 => few.push(v),
            Self::Few(few) => *self = Self::Many(few.iter().copied().chain([v]).collect()),
            Self::Many(many) => many.push(v),
        }
    }

    /// Removes all vertices.
    #[inline]
    pub fn clear(&mut self) {
        match self {
            Self::Few(few) => few.clear(),
            Self::Many(many) => many.clear(),
        }
    }
}

impl Default for Face {
    #[inline]
    fn default() -> Self {
        Self::Few(StaticArray::default())
    }
}

impl Deref for Face {
    type Target = [Vec3];

    #[inline]
    fn deref(&self) -> &[Vec3] {
        match self {
            Self::Few(few) => few,
            Self::Many(many) => many,
        }
    }
}

impl DerefMut for Face {
    #[inline]
    fn deref_mut(&mut self) -> &mut [Vec3] {
        match self {
            Self::Few(few) => few,
            Self::Many(many) => many,
        }
    }
}

impl FromIterator<Vec3> for Face {
    fn from_iter<I: IntoIterator<Item = Vec3>>(vertices: I) -> Self {
        let mut face = Self::default();
        vertices.into_iter().for_each(|v| face.push(v));
        face
    }
}

/// A collision of two shapes. Positions are in world space or relative to the base offset of the query.
#[derive(Clone, Debug, Default)]
pub struct CollideShapeResult {
    /// The contact point on the surface of shape 1.
    pub contact_point_on1: Vec3,
    /// The contact point on the surface of shape 2; equal to the other one when the penetration depth is 0.
    pub contact_point_on2: Vec3,
    /// The direction in which shape 2 leaves shape 1 over the shortest distance. Its length has no meaning.
    pub penetration_axis: Vec3,
    /// The distance to move shape 2. Negative when the shapes are apart, see
    /// [`CollideShapeSettings::max_separation_distance`]; then the contact points are the closest points.
    pub penetration_depth: f32,
    /// The face on shape 1.
    pub sub_shape_id1: SubShapeID,
    /// The face on shape 2.
    pub sub_shape_id2: SubShapeID,
    /// The body of shape 2.
    pub body_id2: BodyID,
    /// The colliding face of shape 1, if it was asked for.
    pub shape1_face: Face,
    /// The colliding face of shape 2, if it was asked for.
    pub shape2_face: Face,
}

impl CollideShapeResult {
    /// A result without faces.
    pub fn new(
        contact_point_on1: Vec3,
        contact_point_on2: Vec3,
        penetration_axis: Vec3,
        penetration_depth: f32,
        sub_shape_id1: SubShapeID,
        sub_shape_id2: SubShapeID,
        body_id2: BodyID,
    ) -> Self {
        Self {
            contact_point_on1,
            contact_point_on2,
            penetration_axis,
            penetration_depth,
            sub_shape_id1,
            sub_shape_id2,
            body_id2,
            shape1_face: Face::default(),
            shape2_face: Face::default(),
        }
    }

    /// The result with shape 1 and shape 2 exchanged. The body stays the same.
    pub fn reversed(&self) -> Self {
        Self {
            contact_point_on1: self.contact_point_on2,
            contact_point_on2: self.contact_point_on1,
            penetration_axis: -self.penetration_axis,
            penetration_depth: self.penetration_depth,
            sub_shape_id1: self.sub_shape_id2,
            sub_shape_id2: self.sub_shape_id1,
            body_id2: self.body_id2,
            shape1_face: self.shape2_face.clone(),
            shape2_face: self.shape1_face.clone(),
        }
    }
}

/// The deepest hit is the best.
impl CollisionResult for CollideShapeResult {
    fn get_early_out_fraction(&self) -> f32 {
        -self.penetration_depth
    }
}

/// The settings that `CollideShape` and `CastShape` share.
#[derive(Clone, Copy, Debug)]
pub struct CollideSettingsBase {
    /// How to treat edges.
    pub active_edge_mode: EActiveEdgeMode,
    /// If the result must have the colliding faces.
    pub collect_faces_mode: ECollectFacesMode,
    /// Shapes that are closer than this collide; for GJK (unit: meter).
    pub collision_tolerance: f32,
    /// The accuracy of the penetration depth. The algorithm stops when the squared distance changes less than this
    /// times the squared depth.
    pub penetration_tolerance: f32,
    /// The movement for [`EActiveEdgeMode::CollideOnlyWithActive`], or zero. At an inactive edge the normal of the
    /// triangle replaces the penetration axis only if it impedes this movement less.
    pub active_edge_movement_direction: Vec3,
}

impl Default for CollideSettingsBase {
    fn default() -> Self {
        Self {
            active_edge_mode: EActiveEdgeMode::default(),
            collect_faces_mode: ECollectFacesMode::default(),
            collision_tolerance: DEFAULT_COLLISION_TOLERANCE,
            penetration_tolerance: DEFAULT_PENETRATION_TOLERANCE,
            active_edge_movement_direction: Vec3::zero(),
        }
    }
}

/// The settings of `CollideShape`.
#[derive(Clone, Copy, Debug)]
pub struct CollideShapeSettings {
    /// The base class of C++.
    pub base: CollideSettingsBase,
    /// Also finds shapes that are not further apart than this. Their penetration depth is negative (unit: meter).
    pub max_separation_distance: f32,
    /// How to treat the back of triangles.
    pub back_face_mode: EBackFaceMode,
    /// The squared distance at which two vertices are the same, to find shared edges (unit: meter^2).
    pub internal_edge_removal_vertex_tolerance_sq: f32,
}

impl Default for CollideShapeSettings {
    fn default() -> Self {
        Self {
            base: CollideSettingsBase::default(),
            max_separation_distance: 0.0,
            back_face_mode: EBackFaceMode::default(),
            internal_edge_removal_vertex_tolerance_sq: DEFAULT_INTERNAL_EDGE_REMOVAL_VERTEX_TOLERANCE_SQ,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_face_keeps_its_vertices_when_it_grows() {
        let vertices: Vec<Vec3> = (0..32).map(|i| Vec3::replicate(i as f32)).collect();
        let mut face = Face::default();
        for (i, &v) in vertices.iter().enumerate() {
            assert_eq!(*face, vertices[..i]);
            assert_eq!(*face.clone(), *face);
            face.push(v);
        }
        assert_eq!(*face, *vertices);
        face[31] = Vec3::zero();
        assert_eq!(face[31], Vec3::zero());
        face.clear();
        assert!(face.is_empty());
        face.push(vertices[7]);
        assert_eq!(*face, [vertices[7]]);
    }

    #[test]
    #[should_panic(expected = "out of bounds")]
    fn a_face_has_at_most_32_vertices() {
        let _ = (0..33).map(|_| Vec3::zero()).collect::<Face>();
    }
}
