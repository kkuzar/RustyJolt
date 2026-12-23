// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

/// The switches for drawing that are static variables in C++. All are off.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct DrawSwitches {
    /// `ContactConstraintManager::sDrawContactPoint`
    pub contact_point: bool,
    /// `ContactConstraintManager::sDrawSupportingFaces`
    pub supporting_faces: bool,
    /// `ContactConstraintManager::sDrawContactPointReduction`
    pub contact_point_reduction: bool,
    /// `ContactConstraintManager::sDrawContactManifolds`
    pub contact_manifolds: bool,
    /// `PhysicsSystem::sDrawMotionQualityLinearCast`
    pub motion_quality_linear_cast: bool,
    /// `Shape::sDrawSubmergedVolumes`
    pub submerged_volumes: bool,
    /// `CharacterVirtual::sDrawConstraints`
    pub character_constraints: bool,
    /// `CharacterVirtual::sDrawWalkStairs`
    pub walk_stairs: bool,
    /// `CharacterVirtual::sDrawStickToFloor`
    pub stick_to_floor: bool,
    /// `CharacterVirtual::sDrawSupportingVolume`
    pub supporting_volume: bool,
    /// `ConvexHullShape::sDrawFaceOutlines`
    pub convex_hull_face_outlines: bool,
    /// `HeightFieldShape::sDrawTriangleOutlines`
    pub height_field_triangle_outlines: bool,
    /// `MeshShape::sDrawTriangleGroups`
    pub mesh_triangle_groups: bool,
    /// `MeshShape::sDrawTriangleOutlines`
    pub mesh_triangle_outlines: bool,
}
