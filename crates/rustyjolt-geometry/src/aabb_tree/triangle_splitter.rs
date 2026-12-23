// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{AABox, IndexedTriangle};
use rustyjolt_math::{Float3, Vec3, clamp, std_min};

/// How to split a list of triangles into two parts. C++ has a class for each.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum TriangleSplitter {
    /// `TriangleSplitterBinning`: slower to build, faster to query. See: Realtime Ray Tracing on GPU with BVH-based
    /// Packet Traversal by Johannes Gunther et al.
    #[default]
    Binning,
    /// `TriangleSplitterMean`: splits at the mean of the axis on which the centroids deviate most.
    Mean,
}

const MIN_NUM_BINS: usize = 8;
const MAX_NUM_BINS: usize = 128;
const NUM_TRIANGLES_PER_BIN: usize = 6;

#[derive(Clone, Default)]
struct Bin {
    bounds: AABox,
    min_centroid: f32,
    num_triangles: u32,

    /// From the first bin up to this one, without this one.
    accumulated_left: (AABox, u32),
    /// From this bin up to the last one.
    accumulated_right: (AABox, u32),
}

/// The triangles while the tree is built. A part of the tree is a range of `sorted`.
pub(super) struct SplitterState<'a> {
    pub vertices: &'a [Float3],
    pub triangles: &'a [IndexedTriangle],
    pub sorted: Vec<u32>,
    centroids: Vec<Vec3>,
    bins: Vec<Bin>,
}

impl<'a> SplitterState<'a> {
    pub fn new(vertices: &'a [Float3], triangles: &'a [IndexedTriangle]) -> Self {
        Self {
            vertices,
            triangles,
            sorted: (0..triangles.len() as u32).collect(),
            centroids: triangles.iter().map(|t| t.get_centroid(vertices)).collect(),
            bins: vec![Bin::default(); MAX_NUM_BINS * 3],
        }
    }

    /// Sorts the range `begin..end` into two parts and returns where the second one starts, `None` when one is empty.
    pub fn split(&mut self, splitter: TriangleSplitter, begin: usize, end: usize) -> Option<usize> {
        let (dimension, split) = match splitter {
            TriangleSplitter::Binning => self.find_split_binning(begin, end)?,
            TriangleSplitter::Mean => self.find_split_mean(begin, end),
        };

        let centroid = |s: &Self, i: usize| s.centroids[s.sorted[i] as usize][dimension];
        let (mut left, mut right) = (begin, end);
        while left < right {
            while left < right && centroid(self, left) < split {
                left += 1;
            }
            while left < right && centroid(self, right - 1) >= split {
                right -= 1;
            }
            if left < right {
                right -= 1;
                self.sorted.swap(left, right);
                left += 1;
            }
        }
        (begin < left && left < end).then_some(left)
    }

    fn find_split_binning(&mut self, begin: usize, end: usize) -> Option<(usize, f32)> {
        let Self { vertices, triangles, ref sorted, ref centroids, ref mut bins } = *self;
        let sorted = &sorted[begin..end];

        let mut centroid_bounds = AABox::default();
        sorted.iter().for_each(|&t| centroid_bounds.encapsulate(centroids[t as usize]));

        // Prevent a division by zero if one of the dimensions is zero
        const MIN_SIZE: f32 = 1.0e-5;
        let bounds_min = centroid_bounds.min;
        let bounds_size = Vec3::max(centroid_bounds.max - bounds_min, Vec3::replicate(MIN_SIZE));

        let num_bins = clamp(sorted.len() / NUM_TRIANGLES_PER_BIN, MIN_NUM_BINS, MAX_NUM_BINS);
        for dim in 0..3 {
            for (b, bin) in bins[num_bins * dim..][..num_bins].iter_mut().enumerate() {
                bin.bounds.set_empty();
                bin.min_centroid = bounds_min[dim] + bounds_size[dim] * (b + 1) as f32 / num_bins as f32;
                bin.num_triangles = 0;
            }
        }

        // Bin all triangles in all dimensions at once
        for &t in sorted {
            let centroid = centroids[t as usize];
            let triangle_bounds = AABox::from_triangle(vertices, &triangles[t as usize]);
            let bin_no = ((centroid - bounds_min) / bounds_size * num_bins as f32).to_int().store_int4();
            for dim in 0..3 {
                let bin = &mut bins[num_bins * dim + std_min(bin_no[dim] as usize, num_bins - 1)];
                bin.bounds.encapsulate_box(&triangle_bounds);
                bin.min_centroid = std_min(bin.min_centroid, centroid[dim]);
                bin.num_triangles += 1;
            }
        }

        let (mut best_cost, mut best) = (f32::MAX, None);
        for dim in 0..3 {
            // Skip the axis if it is too small
            if bounds_size[dim] <= MIN_SIZE {
                continue;
            }
            let bins = &mut bins[num_bins * dim..][..num_bins];

            let mut left = (AABox::default(), 0);
            for bin in bins.iter_mut() {
                bin.accumulated_left = left; // Without this bin, because the split is on its left side
                left.0.encapsulate_box(&bin.bounds);
                left.1 += bin.num_triangles;
            }
            let mut right = (AABox::default(), 0);
            for bin in bins.iter_mut().rev() {
                right.0.encapsulate_box(&bin.bounds);
                right.1 += bin.num_triangles;
                bin.accumulated_right = right;
            }

            // The surface area heuristic. A split at bin 0 would put everything on the right side.
            for bin in &bins[1..] {
                let cost = |(bounds, count): &(AABox, u32)| bounds.get_surface_area() * *count as f32;
                let cost = cost(&bin.accumulated_left) + cost(&bin.accumulated_right);
                if cost < best_cost {
                    best_cost = cost;
                    best = Some((dim, bin.min_centroid));
                }
            }
        }
        best
    }

    fn find_split_mean(&self, begin: usize, end: usize) -> (usize, f32) {
        let centroids = || self.sorted[begin..end].iter().map(|&t| self.centroids[t as usize]);
        let factor = 1.0 / (end - begin) as f32;

        let mean = centroids().fold(Vec3::zero(), |sum, c| sum + c) * factor;
        let deviation = centroids().map(|c| c - mean).fold(Vec3::zero(), |sum, delta| sum + delta * delta) * factor;
        let dimension = deviation.get_highest_component_index();
        (dimension, mean[dimension])
    }
}
