// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{PhysicsMaterialRef, default_physics_material};
use rustyjolt_math::{Float3, Mat44, Quat};
use rustyjolt_stream::rtti;
use std::borrow::Cow;
use std::fmt::{Display, Formatter};

/// Why the settings of a soft body cannot be used.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct SoftBodyError(pub Cow<'static, str>);

impl Display for SoftBodyError {
    fn fmt(&self, f: &mut Formatter) -> std::fmt::Result {
        f.write_str(&self.0)
    }
}

impl std::error::Error for SoftBodyError {}

/// The type of bend constraint that `create_constraints` makes.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum EBendType {
    /// No bend constraints.
    None,
    /// A distance constraint.
    #[default]
    Distance,
    /// A dihedral bend constraint. It costs the most, but the triangles need not be in one plane at the start.
    Dihedral,
}

/// The type of long range attachment (LRA) constraint that `create_constraints` makes.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ELRAType {
    /// No LRA constraints.
    #[default]
    None,
    /// The maximum is from the straight distance to the closest kinematic vertex.
    EuclideanDistance,
    /// The maximum is from the distance along the edges to the closest kinematic vertex.
    GeodesicDistance,
}

/// What `create_constraints` makes at a vertex. An edge and a bend use the average compliance of their two vertices.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct VertexAttributes {
    /// The compliance of the edges. `f32::MAX` disables the edges of this vertex.
    pub compliance: f32,
    /// The compliance of the shear edges. `f32::MAX` disables them.
    pub shear_compliance: f32,
    /// The compliance of the bend constraints. `f32::MAX` disables them.
    pub bend_compliance: f32,
    /// The type of LRA constraint.
    pub lra_type: ELRAType,
    /// A factor for the maximum distance of the LRA constraint.
    pub lra_max_distance_multiplier: f32,
}

impl Default for VertexAttributes {
    fn default() -> Self {
        Self::new(0.0, 0.0, f32::MAX, ELRAType::None, 1.0)
    }
}

impl VertexAttributes {
    /// All values.
    pub fn new(
        compliance: f32,
        shear_compliance: f32,
        bend_compliance: f32,
        lra_type: ELRAType,
        lra_max_distance_multiplier: f32,
    ) -> Self {
        Self { compliance, shear_compliance, bend_compliance, lra_type, lra_max_distance_multiplier }
    }
}

/// A particle at the start of the simulation. C++: `SoftBodySharedSettings::Vertex`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SoftBodySharedSettingsVertex {
    /// The position.
    pub position: Float3,
    /// The velocity.
    pub velocity: Float3,
    /// The inverse of the mass, 0 for a kinematic vertex.
    pub inv_mass: f32,
}

impl Default for SoftBodySharedSettingsVertex {
    fn default() -> Self {
        Self::new(Float3::default(), Float3::default(), 1.0)
    }
}

impl SoftBodySharedSettingsVertex {
    /// All values.
    pub fn new(position: Float3, velocity: Float3, inv_mass: f32) -> Self {
        Self { position, velocity, inv_mass }
    }
}

/// A triangle of the surface.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Face {
    /// The indices of the vertices.
    pub vertex: [u32; 3],
    /// The index in [`SoftBodySharedSettings::materials`].
    pub material_index: u32,
}

impl Face {
    /// All values.
    pub fn new(vertex1: u32, vertex2: u32, vertex3: u32, material_index: u32) -> Self {
        Self { vertex: [vertex1, vertex2, vertex3], material_index }
    }

    /// If two corners are the same vertex.
    pub fn is_degenerate(&self) -> bool {
        let [a, b, c] = self.vertex;
        a == b || a == c || b == c
    }
}

/// A spring that keeps two vertices at a distance.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Edge {
    /// The indices of the vertices.
    pub vertex: [u32; 2],
    /// The length at rest.
    pub rest_length: f32,
    /// The inverse of the stiffness.
    pub compliance: f32,
}

impl Default for Edge {
    fn default() -> Self {
        Self::new(0, 0, 0.0)
    }
}

impl Edge {
    /// An edge with a rest length of 1.
    pub fn new(vertex1: u32, vertex2: u32, compliance: f32) -> Self {
        Self { vertex: [vertex1, vertex2], rest_length: 1.0, compliance }
    }

    /// The lowest vertex index.
    pub fn get_min_vertex_index(&self) -> u32 {
        self.vertex[0].min(self.vertex[1])
    }
}

/// Keeps the angle between two triangles with a shared edge.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct DihedralBend {
    /// The indices of the vertices. The first two are the shared edge.
    pub vertex: [u32; 4],
    /// The inverse of the stiffness.
    pub compliance: f32,
    /// The angle at rest.
    pub initial_angle: f32,
}

impl DihedralBend {
    /// A constraint with an initial angle of 0.
    pub fn new(vertex1: u32, vertex2: u32, vertex3: u32, vertex4: u32, compliance: f32) -> Self {
        Self { vertex: [vertex1, vertex2, vertex3, vertex4], compliance, initial_angle: 0.0 }
    }

    /// The lowest vertex index.
    pub fn get_min_vertex_index(&self) -> u32 {
        let [a, b, c, d] = self.vertex;
        a.min(b).min(c.min(d))
    }
}

/// Keeps the volume of a tetrahedron.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Volume {
    /// The indices of the vertices.
    pub vertex: [u32; 4],
    /// 6 times the volume at rest.
    pub six_rest_volume: f32,
    /// The inverse of the stiffness.
    pub compliance: f32,
}

impl Default for Volume {
    fn default() -> Self {
        Self::new(0, 0, 0, 0, 0.0)
    }
}

impl Volume {
    /// A constraint with a six rest volume of 1.
    pub fn new(vertex1: u32, vertex2: u32, vertex3: u32, vertex4: u32, compliance: f32) -> Self {
        Self { vertex: [vertex1, vertex2, vertex3, vertex4], six_rest_volume: 1.0, compliance }
    }

    /// The lowest vertex index.
    pub fn get_min_vertex_index(&self) -> u32 {
        let [a, b, c, d] = self.vertex;
        a.min(b).min(c.min(d))
    }
}

/// Takes a skinned vertex from its bind pose into the space of a joint.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct InvBind {
    /// The joint.
    pub joint_index: u32,
    /// The inverse bind matrix.
    pub inv_bind: Mat44,
}

impl Default for InvBind {
    fn default() -> Self {
        Self::new(0, Mat44::identity())
    }
}

impl InvBind {
    /// All values.
    pub fn new(joint_index: u32, inv_bind: Mat44) -> Self {
        Self { joint_index, inv_bind }
    }
}

/// A joint and its weight.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SkinWeight {
    /// The index in [`SoftBodySharedSettings::inv_bind_matrices`].
    pub inv_bind_index: u32,
    /// The weight.
    pub weight: f32,
}

impl SkinWeight {
    /// All values.
    pub fn new(inv_bind_index: u32, weight: f32) -> Self {
        Self { inv_bind_index, weight }
    }
}

/// Skins a vertex to joints and limits how far the simulated vertex can be from the skinned position.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Skinned {
    /// The index of the vertex.
    pub vertex: u32,
    /// The first weight of 0 ends the list. The weights must add up to 1.
    pub weights: [SkinWeight; Skinned::MAX_SKIN_WEIGHTS],
    /// `f32::MAX` disables it, 0 is hard skinning.
    pub max_distance: f32,
    /// The distance behind the vertex where the back stop sphere starts. Disabled if not less than `max_distance`.
    pub back_stop_distance: f32,
    /// The radius of the back stop sphere.
    pub back_stop_radius: f32,
    /// Where the faces of the normal are: the start in the low 24 bits, the number in the high 8 bits.
    /// `calculate_skinned_constraint_normals` sets it.
    pub normal_info: u32,
}

impl Default for Skinned {
    fn default() -> Self {
        Self::new(0, f32::MAX, f32::MAX, 40.0)
    }
}

impl Skinned {
    /// C++: `cMaxSkinWeights`.
    pub const MAX_SKIN_WEIGHTS: usize = 4;

    /// A constraint without weights.
    pub fn new(vertex: u32, max_distance: f32, back_stop_distance: f32, back_stop_radius: f32) -> Self {
        let weights = [SkinWeight::default(); Self::MAX_SKIN_WEIGHTS];
        Self { vertex, weights, max_distance, back_stop_distance, back_stop_radius, normal_info: 0 }
    }

    /// Makes the weights add up to 1. Without a positive total nothing changes.
    pub fn normalize_weights(&mut self) {
        let mut total = 0.0;
        for w in &self.weights {
            total += w.weight;
        }
        if total > 0.0 {
            for w in &mut self.weights {
                w.weight /= total;
            }
        }
    }
}

/// A long range attachment: the maximum distance between a kinematic and a dynamic vertex.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LRA {
    /// The kinematic vertex, then the dynamic one.
    pub vertex: [u32; 2],
    /// The maximum distance.
    pub max_distance: f32,
}

impl LRA {
    /// All values.
    pub fn new(vertex1: u32, vertex2: u32, max_distance: f32) -> Self {
        Self { vertex: [vertex1, vertex2], max_distance }
    }

    /// The lowest vertex index.
    pub fn get_min_vertex_index(&self) -> u32 {
        self.vertex[0].min(self.vertex[1])
    }
}

/// A Cosserat rod between two vertices, with a fixed length and a rotation. It limits stretch and shear.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RodStretchShear {
    /// The indices of the vertices.
    pub vertex: [u32; 2],
    /// The length.
    pub length: f32,
    /// The inverse of the mass, 0 for a static rod.
    pub inv_mass: f32,
    /// The inverse of the stiffness.
    pub compliance: f32,
    /// The rotation at rest, without twist towards the adjacent rods.
    pub bishop: Quat,
}

impl Default for RodStretchShear {
    fn default() -> Self {
        Self::new(0, 0, 0.0)
    }
}

impl RodStretchShear {
    /// A rod with a length and an inverse mass of 1. `calculate_rod_properties` sets these and the rotation.
    pub fn new(vertex1: u32, vertex2: u32, compliance: f32) -> Self {
        Self { vertex: [vertex1, vertex2], length: 1.0, inv_mass: 1.0, compliance, bishop: Quat::zero() }
    }

    /// The lowest vertex index.
    pub fn get_min_vertex_index(&self) -> u32 {
        self.vertex[0].min(self.vertex[1])
    }
}

/// Limits bend and twist between two rods.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RodBendTwist {
    /// The indices in [`SoftBodySharedSettings::rod_stretch_shear_constraints`].
    pub rod: [u32; 2],
    /// The inverse of the stiffness.
    pub compliance: f32,
    /// The rotation between the rods at rest.
    pub omega0: Quat,
}

impl Default for RodBendTwist {
    fn default() -> Self {
        Self::new(0, 0, 0.0)
    }
}

impl RodBendTwist {
    /// A constraint of which `calculate_rod_properties` sets `omega0`.
    pub fn new(rod1: u32, rod2: u32, compliance: f32) -> Self {
        Self { rod: [rod1, rod2], compliance, omega0: Quat::zero() }
    }
}

/// Where `optimize` moved the constraints: for each old index the new index.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct OptimizationResults {
    /// Edges.
    pub edge_remap: Vec<u32>,
    /// LRA constraints.
    pub lra_remap: Vec<u32>,
    /// Rod stretch shear constraints.
    pub rod_stretch_shear_constraint_remap: Vec<u32>,
    /// Rod bend twist constraints.
    pub rod_bend_twist_constraint_remap: Vec<u32>,
    /// Dihedral bend constraints.
    pub dihedral_bend_remap: Vec<u32>,
    /// Volume constraints.
    pub volume_remap: Vec<u32>,
    /// Skinned constraints.
    pub skinned_remap: Vec<u32>,
}

/// The kinematic vertex that is closest to a vertex.
#[allow(dead_code)] // Until `create_constraints` is ported
#[derive(Clone, Copy, Debug)]
pub(super) struct ClosestKinematic {
    pub(super) vertex: u32,
    pub(super) hops: u32,
    pub(super) distance: f32,
}

impl Default for ClosestKinematic {
    fn default() -> Self {
        Self { vertex: u32::MAX, hops: u32::MAX, distance: f32::MAX }
    }
}

/// The end index of each constraint list for one group of constraints that can run in parallel with the other groups.
#[allow(dead_code)] // Until `optimize` is ported
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(super) struct UpdateGroup {
    pub(super) edge_end_index: u32,
    pub(super) lra_end_index: u32,
    pub(super) rod_stretch_shear_end_index: u32,
    pub(super) rod_bend_twist_end_index: u32,
    pub(super) dihedral_bend_end_index: u32,
    pub(super) volume_end_index: u32,
    pub(super) skinned_end_index: u32,
}

/// The particles of a soft body and their constraints. Bodies share it as an `Arc`, and then it does not change.
pub struct SoftBodySharedSettings {
    /// The particles.
    pub vertices: Vec<SoftBodySharedSettingsVertex>,
    /// The surface.
    pub faces: Vec<Face>,
    /// The springs.
    pub edge_constraints: Vec<Edge>,
    /// The dihedral bend constraints.
    pub dihedral_bend_constraints: Vec<DihedralBend>,
    /// The volume constraints.
    pub volume_constraints: Vec<Volume>,
    /// The skinned vertices.
    pub skinned_constraints: Vec<Skinned>,
    /// The inverse bind matrices for skinning.
    pub inv_bind_matrices: Vec<InvBind>,
    /// The long range attachments.
    pub lra_constraints: Vec<LRA>,
    /// The rods.
    pub rod_stretch_shear_constraints: Vec<RodStretchShear>,
    /// The bend and twist constraints between rods.
    pub rod_bend_twist_constraints: Vec<RodBendTwist>,
    /// The materials of the faces.
    pub materials: Vec<Option<PhysicsMaterialRef>>,
    /// A cache of `create_constraints`, which `optimize` frees.
    #[allow(dead_code)] // Until `create_constraints` is ported
    pub(super) closest_kinematic: Vec<ClosestKinematic>,
    /// Set by `optimize`.
    pub(super) update_groups: Vec<UpdateGroup>,
    /// Indices in `faces`, set by `calculate_skinned_constraint_normals`.
    pub(super) skinned_constraint_normals: Vec<u32>,
}

impl Default for SoftBodySharedSettings {
    fn default() -> Self {
        Self {
            vertices: Vec::new(),
            faces: Vec::new(),
            edge_constraints: Vec::new(),
            dihedral_bend_constraints: Vec::new(),
            volume_constraints: Vec::new(),
            skinned_constraints: Vec::new(),
            inv_bind_matrices: Vec::new(),
            lra_constraints: Vec::new(),
            rod_stretch_shear_constraints: Vec::new(),
            rod_bend_twist_constraints: Vec::new(),
            materials: vec![Some(default_physics_material().clone())],
            closest_kinematic: Vec::new(),
            update_groups: Vec::new(),
            skinned_constraint_normals: Vec::new(),
        }
    }
}

/// As `Clone` of C++: without the cache of the closest kinematic vertices.
impl Clone for SoftBodySharedSettings {
    fn clone(&self) -> Self {
        Self {
            vertices: self.vertices.clone(),
            faces: self.faces.clone(),
            edge_constraints: self.edge_constraints.clone(),
            dihedral_bend_constraints: self.dihedral_bend_constraints.clone(),
            volume_constraints: self.volume_constraints.clone(),
            skinned_constraints: self.skinned_constraints.clone(),
            inv_bind_matrices: self.inv_bind_matrices.clone(),
            lra_constraints: self.lra_constraints.clone(),
            rod_stretch_shear_constraints: self.rod_stretch_shear_constraints.clone(),
            rod_bend_twist_constraints: self.rod_bend_twist_constraints.clone(),
            materials: self.materials.clone(),
            closest_kinematic: Vec::new(),
            update_groups: self.update_groups.clone(),
            skinned_constraint_normals: self.skinned_constraint_normals.clone(),
        }
    }
}

impl SoftBodySharedSettings {
    /// Adds a face.
    pub fn add_face(&mut self, face: Face) {
        debug_assert!(!face.is_degenerate());
        self.faces.push(face);
    }
}

rtti!(SoftBodySharedSettingsVertex, "SoftBodySharedSettings::Vertex" {
    "mPosition": position, "mVelocity": velocity, "mInvMass": inv_mass
});
rtti!(Face, "SoftBodySharedSettings::Face" { "mVertex": vertex, "mMaterialIndex": material_index });
rtti!(Edge, "SoftBodySharedSettings::Edge" {
    "mVertex": vertex, "mRestLength": rest_length, "mCompliance": compliance
});
rtti!(RodStretchShear, "SoftBodySharedSettings::RodStretchShear" {
    "mVertex": vertex, "mLength": length, "mInvMass": inv_mass, "mCompliance": compliance, "mBishop": bishop
});
rtti!(RodBendTwist, "SoftBodySharedSettings::RodBendTwist" {
    "mRod": rod, "mCompliance": compliance, "mOmega0": omega0
});
rtti!(DihedralBend, "SoftBodySharedSettings::DihedralBend" {
    "mVertex": vertex, "mCompliance": compliance, "mInitialAngle": initial_angle
});
rtti!(Volume, "SoftBodySharedSettings::Volume" {
    "mVertex": vertex, "mSixRestVolume": six_rest_volume, "mCompliance": compliance
});
rtti!(InvBind, "SoftBodySharedSettings::InvBind" { "mJointIndex": joint_index, "mInvBind": inv_bind });
rtti!(SkinWeight, "SoftBodySharedSettings::SkinWeight" { "mInvBindIndex": inv_bind_index, "mWeight": weight });
rtti!(Skinned, "SoftBodySharedSettings::Skinned" {
    "mVertex": vertex,
    "mWeights": weights,
    "mMaxDistance": max_distance,
    "mBackStopDistance": back_stop_distance,
    "mBackStopRadius": back_stop_radius
});
rtti!(LRA, "SoftBodySharedSettings::LRA" { "mVertex": vertex, "mMaxDistance": max_distance });
rtti!(SoftBodySharedSettings, "SoftBodySharedSettings" {
    "mVertices": vertices,
    "mFaces": faces,
    "mEdgeConstraints": edge_constraints,
    "mDihedralBendConstraints": dihedral_bend_constraints,
    "mVolumeConstraints": volume_constraints,
    "mSkinnedConstraints": skinned_constraints,
    "mInvBindMatrices": inv_bind_matrices,
    "mLRAConstraints": lra_constraints,
    "mRodStretchShearConstraints": rod_stretch_shear_constraints,
    "mRodBendTwistConstraints": rod_bend_twist_constraints,
    "mMaterials": materials
});

#[cfg(all(test, not(loom)))]
mod tests {
    use super::*;

    /// The values of the constructors of C++.
    #[test]
    fn defaults() {
        let a = VertexAttributes::default();
        assert_eq!((a.compliance, a.shear_compliance, a.bend_compliance), (0.0, 0.0, f32::MAX));
        assert_eq!((a.lra_type, a.lra_max_distance_multiplier), (ELRAType::None, 1.0));
        assert_eq!(EBendType::default(), EBendType::Distance);
        let v = SoftBodySharedSettingsVertex::default();
        assert_eq!((v.position, v.velocity, v.inv_mass), (Float3::default(), Float3::default(), 1.0));
        assert_eq!((Edge::default().rest_length, Edge::default().compliance), (1.0, 0.0));
        assert_eq!(Volume::default().six_rest_volume, 1.0);
        assert_eq!(InvBind::default().inv_bind, Mat44::identity());
        let s = Skinned::default();
        assert_eq!((s.max_distance, s.back_stop_distance, s.back_stop_radius), (f32::MAX, f32::MAX, 40.0));
        assert_eq!(s.weights, [SkinWeight::default(); 4]);
        let r = RodStretchShear::default();
        assert_eq!((r.length, r.inv_mass, r.bishop), (1.0, 1.0, Quat::zero()));
        assert_eq!(RodBendTwist::default().omega0, Quat::zero());
        assert_eq!(DihedralBend::new(4, 3, 2, 5, 0.0).get_min_vertex_index(), 2);
        assert_eq!(SoftBodySharedSettings::default().materials.len(), 1);
    }

    #[test]
    fn add_face() {
        let mut settings = SoftBodySharedSettings::default();
        settings.add_face(Face::new(0, 1, 2, 3));
        assert_eq!(settings.faces, [Face { vertex: [0, 1, 2], material_index: 3 }]);
        assert!([[0, 0, 1], [0, 1, 0], [1, 0, 0]].into_iter().all(|[a, b, c]| Face::new(a, b, c, 0).is_degenerate()));
    }

    #[test]
    fn normalize_weights() {
        let mut skinned = Skinned::default();
        skinned.normalize_weights();
        assert_eq!(skinned, Skinned::default());
        skinned.weights = [1.0, 2.0, 5.0, 0.0].map(|w| SkinWeight::new(0, w));
        skinned.normalize_weights();
        assert_eq!(skinned.weights.map(|w| w.weight), [0.125, 0.25, 0.625, 0.0]);
    }

    #[test]
    fn clone_without_closest_kinematic() {
        let mut settings = SoftBodySharedSettings { materials: Vec::new(), ..Default::default() };
        settings.vertices.push(SoftBodySharedSettingsVertex::default());
        settings.closest_kinematic.push(ClosestKinematic::default());
        settings.update_groups.push(UpdateGroup::default());
        settings.skinned_constraint_normals.push(1);
        let clone = settings.clone();
        assert!(clone.closest_kinematic.is_empty() && clone.materials.is_empty());
        assert_eq!(clone.vertices, settings.vertices);
        assert_eq!((clone.update_groups, clone.skinned_constraint_normals), (settings.update_groups, vec![1]));
    }
}
