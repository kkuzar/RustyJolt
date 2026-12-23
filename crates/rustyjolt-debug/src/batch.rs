// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use rustyjolt_geometry::AABox;
use rustyjolt_math::{LARGE_FLOAT, Vec3, square};
use std::any::Any;
use std::fmt;
use std::sync::Arc;
use std::sync::atomic::{AtomicU64, Ordering};

/// The data that a renderer keeps for a list of triangles. Only the renderer that made it knows its type.
#[derive(Clone)]
pub struct Batch(Arc<dyn Any + Send + Sync>);

impl Batch {
    /// Wraps the data of a renderer.
    pub fn new<T: Any + Send + Sync>(data: T) -> Self {
        Self(Arc::new(data))
    }

    /// The data, or `None` when another type of renderer made this batch.
    pub fn downcast_ref<T: Any>(&self) -> Option<&T> {
        self.0.downcast_ref()
    }
}

impl fmt::Debug for Batch {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        f.write_str("Batch")
    }
}

/// A single level of detail.
#[derive(Clone, Debug)]
pub struct Lod {
    /// The triangles.
    pub batch: Batch,
    /// Used up to this distance to the camera, see [`Geometry::get_lod`].
    pub distance: f32,
}

/// Triangle batches for the levels of detail, the most detailed one first.
#[derive(Debug)]
pub struct Geometry {
    id: u64,
    /// The levels of detail.
    pub lods: Vec<Lod>,
    /// Encapsulates all levels.
    pub bounds: AABox,
}

/// A geometry that is shared. C++ calls it `GeometryRef`.
pub type GeometryRef = Arc<Geometry>;

impl Geometry {
    /// A geometry without levels of detail yet.
    pub fn new(bounds: AABox) -> Self {
        static NEXT: AtomicU64 = AtomicU64::new(0);
        Self { id: NEXT.fetch_add(1, Ordering::Relaxed), lods: Vec::new(), bounds }
    }

    /// A geometry with one batch for all distances.
    pub fn with_batch(batch: Batch, bounds: AABox) -> Self {
        let mut geometry = Self::new(bounds);
        geometry.lods.push(Lod { batch, distance: LARGE_FLOAT });
        geometry
    }

    /// A number that no other geometry of this process has. C++ uses the address.
    pub fn id(&self) -> u64 {
        self.id
    }

    /// The level of detail for a camera. `lod_scale_sq` is the squared scale of the model matrix. `None` only when
    /// there are no levels, which this crate never makes.
    pub fn get_lod(&self, camera_position: Vec3, world_space_bounds: &AABox, lod_scale_sq: f32) -> Option<&Lod> {
        let dist_sq = world_space_bounds.get_sq_distance_to(camera_position);
        self.lods.iter().find(|lod| dist_sq <= lod_scale_sq * square(lod.distance)).or(self.lods.last())
    }
}
