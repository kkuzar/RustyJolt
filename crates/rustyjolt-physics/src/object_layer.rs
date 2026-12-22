// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

// The casts are for layers of 16 bits
#![cfg_attr(feature = "object-layer-32", allow(clippy::unnecessary_cast))]

use crate::bits::{get_bit, set_bit};

/// The layer of an object, which decides with which other objects it collides.
#[cfg(not(feature = "object-layer-32"))]
pub type ObjectLayer = u16;
/// The layer of an object, which decides with which other objects it collides.
#[cfg(feature = "object-layer-32")]
pub type ObjectLayer = u32;

/// The number of no layer. C++ calls it `cObjectLayerInvalid`.
pub const OBJECT_LAYER_INVALID: ObjectLayer = ObjectLayer::MAX;

/// Selects the layers of a query. `()` selects all.
pub trait ObjectLayerFilter {
    /// If the query must test objects of this layer.
    fn should_collide(&self, _layer: ObjectLayer) -> bool {
        true
    }
}

impl ObjectLayerFilter for () {}

/// Decides if the objects of two layers collide in the simulation. With `()` all do.
pub trait ObjectLayerPairFilter: Send + Sync {
    /// If the layers collide.
    fn should_collide(&self, _layer1: ObjectLayer, _layer2: ObjectLayer) -> bool {
        true
    }
}

impl ObjectLayerPairFilter for () {}

/// Selects the layers that collide with a layer.
#[allow(missing_docs)]
pub struct DefaultObjectLayerFilter<'a> {
    pub object_layer_pair_filter: &'a dyn ObjectLayerPairFilter,
    pub layer: ObjectLayer,
}

impl ObjectLayerFilter for DefaultObjectLayerFilter<'_> {
    fn should_collide(&self, layer: ObjectLayer) -> bool {
        self.object_layer_pair_filter.should_collide(self.layer, layer)
    }
}

/// Selects one layer.
#[derive(Clone, Copy, Debug)]
pub struct SpecifiedObjectLayerFilter(pub ObjectLayer);

impl ObjectLayerFilter for SpecifiedObjectLayerFilter {
    fn should_collide(&self, layer: ObjectLayer) -> bool {
        self.0 == layer
    }
}

/// An [`ObjectLayerPairFilter`] for layers that consist of group bits and mask bits. Two layers collide when each group
/// has a bit of the other mask. Use it with [`BroadPhaseLayerInterfaceMask`] and [`ObjectVsBroadPhaseLayerFilterMask`].
///
/// [`BroadPhaseLayerInterfaceMask`]: crate::BroadPhaseLayerInterfaceMask
/// [`ObjectVsBroadPhaseLayerFilterMask`]: crate::ObjectVsBroadPhaseLayerFilterMask
#[derive(Clone, Copy, Debug, Default)]
pub struct ObjectLayerPairFilterMask;

impl ObjectLayerPairFilterMask {
    /// The number of group bits, and of mask bits.
    pub const NUM_BITS: u32 = ObjectLayer::BITS / 2;
    /// All group bits or all mask bits.
    pub const MASK: u32 = (1 << Self::NUM_BITS) - 1;

    /// A layer from group bits and mask bits. The default mask of C++ is [`MASK`](Self::MASK).
    pub const fn get_object_layer(group: u32, mask: u32) -> ObjectLayer {
        debug_assert!(group & !Self::MASK == 0);
        debug_assert!(mask & !Self::MASK == 0);
        (group & Self::MASK | mask << Self::NUM_BITS) as ObjectLayer
    }

    /// The group bits of a layer.
    pub const fn get_group(layer: ObjectLayer) -> u32 {
        layer as u32 & Self::MASK
    }

    /// The mask bits of a layer.
    pub const fn get_mask(layer: ObjectLayer) -> u32 {
        layer as u32 >> Self::NUM_BITS
    }
}

impl ObjectLayerPairFilter for ObjectLayerPairFilterMask {
    fn should_collide(&self, layer1: ObjectLayer, layer2: ObjectLayer) -> bool {
        Self::get_group(layer1) & Self::get_mask(layer2) != 0 && Self::get_group(layer2) & Self::get_mask(layer1) != 0
    }
}

/// An [`ObjectLayerPairFilter`] with a table that has one bit for each pair of layers.
#[derive(Clone, Debug)]
pub struct ObjectLayerPairFilterTable {
    num_object_layers: u32,
    /// The rows of the triangle below the diagonal, with the diagonal: the greater layer is the row.
    table: Vec<u8>,
}

impl ObjectLayerPairFilterTable {
    /// No layers collide.
    pub fn new(num_object_layers: u32) -> Self {
        let n = num_object_layers as usize;
        Self { num_object_layers, table: vec![0; (n * (n + 1) / 2).div_ceil(8)] }
    }

    fn get_bit(&self, layer1: ObjectLayer, layer2: ObjectLayer) -> usize {
        let (low, high) = if layer1 > layer2 { (layer2, layer1) } else { (layer1, layer2) };
        debug_assert!((high as u32) < self.num_object_layers);
        let (low, high) = (low as usize, high as usize);
        high * (high + 1) / 2 + low
    }

    /// The number of layers.
    pub fn get_num_object_layers(&self) -> u32 {
        self.num_object_layers
    }

    /// Two layers do not collide. Panics when one does not exist.
    pub fn disable_collision(&mut self, layer1: ObjectLayer, layer2: ObjectLayer) {
        let bit = self.get_bit(layer1, layer2);
        set_bit(&mut self.table, bit, false);
    }

    /// Two layers collide. Panics when one does not exist.
    pub fn enable_collision(&mut self, layer1: ObjectLayer, layer2: ObjectLayer) {
        let bit = self.get_bit(layer1, layer2);
        set_bit(&mut self.table, bit, true);
    }
}

/// Panics when a layer does not exist.
impl ObjectLayerPairFilter for ObjectLayerPairFilterTable {
    fn should_collide(&self, layer1: ObjectLayer, layer2: ObjectLayer) -> bool {
        get_bit(&self.table, self.get_bit(layer1, layer2))
    }
}
