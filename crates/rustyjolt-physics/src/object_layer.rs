// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

// The casts are for layers of 16 bits
#![cfg_attr(feature = "object-layer-32", allow(clippy::unnecessary_cast))]

use crate::bits::{get_bit, set_bit};
use rustyjolt_stream::{BinaryState, StreamIn, enum_attribute};
use std::io::{Result, Write};

#[cfg(not(feature = "object-layer-32"))]
type Bits = u16;
#[cfg(feature = "object-layer-32")]
type Bits = u32;

/// The layer of an object, which decides with which other objects it collides. A `u16`, or a `u32` with the feature
/// `object-layer-32`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord)]
pub struct ObjectLayer(pub Bits);

enum_attribute!(ObjectLayer(Bits));

impl ObjectLayer {
    /// The number of bits of a layer.
    pub const BITS: u32 = Bits::BITS;

    /// The first `num_object_layers` layers. Panics when there are not so many; the last number is no layer.
    pub(crate) fn first(num_object_layers: u32) -> impl Iterator<Item = Self> {
        assert!(num_object_layers <= OBJECT_LAYER_INVALID.0 as u32, "too many object layers");
        (0..num_object_layers as Bits).map(Self)
    }
}

impl BinaryState for ObjectLayer {
    fn save_binary_state(&self, stream: &mut dyn Write) -> Result<()> {
        self.0.save_binary_state(stream)
    }

    fn restore_binary_state(&mut self, stream: &mut StreamIn) -> Result<()> {
        self.0.restore_binary_state(stream)
    }
}

/// The number of no layer. C++ calls it `cObjectLayerInvalid`.
pub const OBJECT_LAYER_INVALID: ObjectLayer = ObjectLayer(Bits::MAX);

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
        ObjectLayer((group & Self::MASK | mask << Self::NUM_BITS) as Bits)
    }

    /// The group bits of a layer.
    pub const fn get_group(layer: ObjectLayer) -> u32 {
        layer.0 as u32 & Self::MASK
    }

    /// The mask bits of a layer.
    pub const fn get_mask(layer: ObjectLayer) -> u32 {
        layer.0 as u32 >> Self::NUM_BITS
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

    /// `None` when a layer does not exist.
    fn get_bit(&self, layer1: ObjectLayer, layer2: ObjectLayer) -> Option<usize> {
        let (low, high) = if layer1 > layer2 { (layer2, layer1) } else { (layer1, layer2) };
        let (low, high) = (low.0 as usize, high.0 as usize);
        (high < self.num_object_layers as usize).then(|| high * (high + 1) / 2 + low)
    }

    /// The number of layers.
    pub fn get_num_object_layers(&self) -> u32 {
        self.num_object_layers
    }

    /// Two layers do not collide. Panics when one does not exist.
    pub fn disable_collision(&mut self, layer1: ObjectLayer, layer2: ObjectLayer) {
        let bit = self.get_bit(layer1, layer2).expect("an object layer does not exist");
        set_bit(&mut self.table, bit, false);
    }

    /// Two layers collide. Panics when one does not exist.
    pub fn enable_collision(&mut self, layer1: ObjectLayer, layer2: ObjectLayer) {
        let bit = self.get_bit(layer1, layer2).expect("an object layer does not exist");
        set_bit(&mut self.table, bit, true);
    }
}

/// A layer that does not exist collides with all.
impl ObjectLayerPairFilter for ObjectLayerPairFilterTable {
    fn should_collide(&self, layer1: ObjectLayer, layer2: ObjectLayer) -> bool {
        let bit = self.get_bit(layer1, layer2);
        debug_assert!(bit.is_some());
        bit.is_none_or(|bit| get_bit(&self.table, bit))
    }
}
