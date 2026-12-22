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

/// The vertices of a colliding face. C++ calls it `CollideShapeResult::Face`.
pub type Face = StaticArray<Vec3, 32>;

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
