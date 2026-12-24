// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `face.bin`, the head of `HairTest`: a mesh, the joints of its animation and hulls to collide with.

use crate::Error;
use crate::assets::read_asset;
use rustyjolt_geometry::IndexedTriangleNoMaterial;
use rustyjolt_math::{Float3, Mat44, Quat, Vec3, Vec4, std_max};
use rustyjolt_physics::hair::SkinWeight;

/// A hull that moves with a joint, or with none for `u32::MAX`.
pub(super) struct Hull {
    pub joint_index: u32,
    pub points: Vec<Vec3>,
}

pub(super) struct Face {
    pub head_joint: u32,
    pub vertices: Vec<Float3>,
    pub triangles: Vec<IndexedTriangleNoMaterial>,
    pub inverse_bind_pose: Vec<Mat44>,
    pub num_skin_weights_per_vertex: u32,
    pub skin_weights: Vec<SkinWeight>,
    /// The transform of each joint in each frame.
    pub animation: Vec<Vec<Mat44>>,
    pub hulls: Vec<Hull>,
}

struct Reader<'a>(&'a [u8]);

impl Reader<'_> {
    fn u32(&mut self) -> Result<u32, Error> {
        let (bytes, rest) = self.0.split_first_chunk().ok_or_else(too_short)?;
        self.0 = rest;
        Ok(u32::from_le_bytes(*bytes))
    }

    fn f32(&mut self) -> Result<f32, Error> {
        self.u32().map(f32::from_bits)
    }

    fn float3(&mut self) -> Result<Float3, Error> {
        Ok(Float3::new(self.f32()?, self.f32()?, self.f32()?))
    }

    fn column(&mut self) -> Result<Vec4, Error> {
        Ok(Vec4::new(self.f32()?, self.f32()?, self.f32()?, self.f32()?))
    }

    /// `count` things, which need at least `size` bytes each, so that the count cannot ask for too much memory.
    fn list<T>(
        &mut self,
        count: u64,
        size: usize,
        mut read: impl FnMut(&mut Self) -> Result<T, Error>,
    ) -> Result<Vec<T>, Error> {
        if count > (self.0.len() / size) as u64 {
            return Err(too_short());
        }
        (0..count).map(|_| read(self)).collect()
    }
}

fn too_short() -> Error {
    Error("face.bin is too short".into())
}

impl Face {
    pub(super) fn read() -> Result<Self, Error> {
        let data = read_asset("face.bin")?;
        let mut stream = Reader(&data);

        let head_joint = stream.u32()?;
        let num_vertices = stream.u32()?;
        let vertices = stream.list(num_vertices.into(), 12, Reader::float3)?;
        let num_triangles = stream.u32()?;
        let triangles = stream.list(num_triangles.into(), 12, |s| {
            let idx = [s.u32()?, s.u32()?, s.u32()?];
            let valid = idx.iter().all(|&i| i < num_vertices);
            valid.then_some(IndexedTriangleNoMaterial { idx }).ok_or(Error("face.bin has a bad triangle".into()))
        })?;
        let num_joints = stream.u32()?;
        let inverse_bind_pose = stream
            .list(num_joints.into(), 64, |s| Ok(Mat44::new(s.column()?, s.column()?, s.column()?, s.column()?)))?;
        let num_skin_weights_per_vertex = stream.u32()?;
        let num_weights = u64::from(num_skin_weights_per_vertex) * u64::from(num_vertices);
        let skin_weights = stream.list(num_weights, 8, |s| Ok(SkinWeight { joint_idx: s.u32()?, weight: s.f32()? }))?;
        let num_frames = stream.u32()?;
        let animation = stream.list(num_frames.into(), 24 * num_joints.max(1) as usize, |s| {
            s.list(num_joints.into(), 24, |s| {
                let translation = s.float3()?;
                let rotation = s.float3()?;
                let w = std_max(0.0, 1.0 - Vec3::from(rotation).length_sq()).sqrt();
                let rotation = Quat::new(rotation.x, rotation.y, rotation.z, w);
                Ok(Mat44::rotation_translation(rotation, Vec3::from(translation)))
            })
        })?;
        let num_hulls = stream.u32()?;
        let hulls = stream.list(num_hulls.into(), 8, |s| {
            let joint_index = s.u32()?;
            let num_points = s.u32()?;
            let points = s.list(num_points.into(), 12, |s| s.float3().map(Vec3::from))?;
            let valid = joint_index == u32::MAX || joint_index < num_joints;
            valid.then_some(Hull { joint_index, points }).ok_or(Error("face.bin has a bad hull".into()))
        })?;
        if head_joint >= num_joints || animation.is_empty() {
            return Err(Error("face.bin has no animation of the head".into()));
        }
        Ok(Self {
            head_joint,
            vertices,
            triangles,
            inverse_bind_pose,
            num_skin_weights_per_vertex,
            skin_weights,
            animation,
            hulls,
        })
    }
}
