// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::bits::{get_bit, set_bit};
use crate::{ObjectLayer, ObjectLayerPairFilter, ObjectLayerPairFilterMask};
use std::sync::Arc;

/// A layer of the broad phase. The objects of one layer are in one tree. Each object layer belongs to one of these;
/// usually objects that do not collide with each other get different layers.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct BroadPhaseLayer(pub u8);

/// The number of no layer. C++ calls it `cBroadPhaseLayerInvalid`.
pub const BROAD_PHASE_LAYER_INVALID: BroadPhaseLayer = BroadPhaseLayer(0xff);

/// Gives each object layer a broad phase layer.
pub trait BroadPhaseLayerInterface: Send + Sync {
    /// The number of broad phase layers.
    fn get_num_broad_phase_layers(&self) -> u32;

    /// The broad phase layer of an object layer.
    fn get_broad_phase_layer(&self, layer: ObjectLayer) -> BroadPhaseLayer;

    /// The name of a broad phase layer, for debugging.
    fn get_broad_phase_layer_name(&self, _layer: BroadPhaseLayer) -> &str {
        "Undefined"
    }
}

/// Decides if an object layer collides with a broad phase layer in the simulation. With `()` all do.
pub trait ObjectVsBroadPhaseLayerFilter: Send + Sync {
    /// If the layers collide.
    fn should_collide(&self, _layer1: ObjectLayer, _layer2: BroadPhaseLayer) -> bool {
        true
    }
}

impl ObjectVsBroadPhaseLayerFilter for () {}

/// Selects the broad phase layers of a query. `()` selects all.
pub trait BroadPhaseLayerFilter {
    /// If the query must test objects of this layer.
    fn should_collide(&self, _layer: BroadPhaseLayer) -> bool {
        true
    }
}

impl BroadPhaseLayerFilter for () {}

/// Selects the broad phase layers that collide with an object layer.
#[allow(missing_docs)]
pub struct DefaultBroadPhaseLayerFilter<'a> {
    pub object_vs_broad_phase_layer_filter: &'a dyn ObjectVsBroadPhaseLayerFilter,
    pub layer: ObjectLayer,
}

impl BroadPhaseLayerFilter for DefaultBroadPhaseLayerFilter<'_> {
    fn should_collide(&self, layer: BroadPhaseLayer) -> bool {
        self.object_vs_broad_phase_layer_filter.should_collide(self.layer, layer)
    }
}

/// Selects one broad phase layer.
#[derive(Clone, Copy, Debug)]
pub struct SpecifiedBroadPhaseLayerFilter(pub BroadPhaseLayer);

impl BroadPhaseLayerFilter for SpecifiedBroadPhaseLayerFilter {
    fn should_collide(&self, layer: BroadPhaseLayer) -> bool {
        self.0 == layer
    }
}

/// A [`BroadPhaseLayerInterface`] for the layers of [`ObjectLayerPairFilterMask`]. An object gets the first broad phase
/// layer that includes one of its groups and excludes none, or else the last one.
#[derive(Clone, Debug)]
pub struct BroadPhaseLayerInterfaceMask(Vec<Mapping>);

#[derive(Clone, Debug)]
struct Mapping {
    groups_to_include: u32,
    groups_to_exclude: u32,
    name: &'static str,
}

impl BroadPhaseLayerInterfaceMask {
    /// No layer includes a group. Panics unless there are 1 to 255 layers.
    pub fn new(num_broad_phase_layers: u32) -> Self {
        assert!((1..=255).contains(&num_broad_phase_layers), "wrong number of broad phase layers");
        let mapping = Mapping { groups_to_include: 0, groups_to_exclude: !0, name: "Undefined" };
        Self(vec![mapping; num_broad_phase_layers as usize])
    }

    /// Sets the groups of a layer.
    pub fn configure_layer(&mut self, layer: BroadPhaseLayer, groups_to_include: u32, groups_to_exclude: u32) {
        let mapping = &mut self.0[usize::from(layer.0)];
        mapping.groups_to_include = groups_to_include;
        mapping.groups_to_exclude = groups_to_exclude;
    }

    /// Sets the name of a layer.
    pub fn set_broad_phase_layer_name(&mut self, layer: BroadPhaseLayer, name: &'static str) {
        self.0[usize::from(layer.0)].name = name;
    }

    /// If an object layer collides with a broad phase layer. The last one can contain every group.
    pub fn should_collide(&self, layer1: ObjectLayer, layer2: BroadPhaseLayer) -> bool {
        let layer2 = usize::from(layer2.0);
        debug_assert!(layer2 < self.0.len());
        layer2 + 1 >= self.0.len()
            || self.0[layer2].groups_to_include & ObjectLayerPairFilterMask::get_mask(layer1) != 0
    }
}

impl BroadPhaseLayerInterface for BroadPhaseLayerInterfaceMask {
    fn get_num_broad_phase_layers(&self) -> u32 {
        self.0.len() as u32
    }

    fn get_broad_phase_layer(&self, layer: ObjectLayer) -> BroadPhaseLayer {
        let group = ObjectLayerPairFilterMask::get_group(layer);
        let found = self.0.iter().position(|m| group & m.groups_to_include != 0 && group & m.groups_to_exclude == 0);
        BroadPhaseLayer(found.unwrap_or(self.0.len() - 1) as u8)
    }

    fn get_broad_phase_layer_name(&self, layer: BroadPhaseLayer) -> &str {
        self.0[usize::from(layer.0)].name
    }
}

/// A [`BroadPhaseLayerInterface`] with a table.
#[derive(Clone, Debug)]
pub struct BroadPhaseLayerInterfaceTable {
    object_to_broad_phase: Vec<BroadPhaseLayer>,
    names: Vec<&'static str>,
}

impl BroadPhaseLayerInterfaceTable {
    /// All object layers get broad phase layer 0.
    pub fn new(num_object_layers: u32, num_broad_phase_layers: u32) -> Self {
        Self {
            object_to_broad_phase: vec![BroadPhaseLayer(0); num_object_layers as usize],
            names: vec!["Undefined"; num_broad_phase_layers as usize],
        }
    }

    /// Sets the broad phase layer of an object layer. Panics when one does not exist.
    pub fn map_object_to_broad_phase_layer(&mut self, object_layer: ObjectLayer, broad_phase_layer: BroadPhaseLayer) {
        assert!(usize::from(broad_phase_layer.0) < self.names.len(), "a broad phase layer does not exist");
        self.object_to_broad_phase[object_layer.0 as usize] = broad_phase_layer;
    }

    /// Sets the name of a layer.
    pub fn set_broad_phase_layer_name(&mut self, layer: BroadPhaseLayer, name: &'static str) {
        self.names[usize::from(layer.0)] = name;
    }
}

/// Panics when a layer does not exist.
impl BroadPhaseLayerInterface for BroadPhaseLayerInterfaceTable {
    fn get_num_broad_phase_layers(&self) -> u32 {
        self.names.len() as u32
    }

    fn get_broad_phase_layer(&self, layer: ObjectLayer) -> BroadPhaseLayer {
        self.object_to_broad_phase[layer.0 as usize]
    }

    fn get_broad_phase_layer_name(&self, layer: BroadPhaseLayer) -> &str {
        self.names[usize::from(layer.0)]
    }
}

/// An [`ObjectVsBroadPhaseLayerFilter`] for [`BroadPhaseLayerInterfaceMask`].
#[derive(Clone, Debug)]
pub struct ObjectVsBroadPhaseLayerFilterMask(pub Arc<BroadPhaseLayerInterfaceMask>);

impl ObjectVsBroadPhaseLayerFilter for ObjectVsBroadPhaseLayerFilterMask {
    fn should_collide(&self, layer1: ObjectLayer, layer2: BroadPhaseLayer) -> bool {
        self.0.should_collide(layer1, layer2)
    }
}

/// An [`ObjectVsBroadPhaseLayerFilter`] with a table that has one bit for each pair of layers.
#[derive(Clone, Debug)]
pub struct ObjectVsBroadPhaseLayerFilterTable {
    num_broad_phase_layers: u32,
    num_object_layers: u32,
    table: Vec<u8>,
}

impl ObjectVsBroadPhaseLayerFilterTable {
    /// An object layer collides with a broad phase layer when it collides with one of the object layers in it.
    /// Panics when there are more object layers than `ObjectLayer` has numbers, or when a broad phase layer does not
    /// exist.
    pub fn new(
        broad_phase_layer_interface: &dyn BroadPhaseLayerInterface,
        num_broad_phase_layers: u32,
        object_layer_pair_filter: &dyn ObjectLayerPairFilter,
        num_object_layers: u32,
    ) -> Self {
        let bits = num_broad_phase_layers as usize * num_object_layers as usize;
        let mut filter = Self { num_broad_phase_layers, num_object_layers, table: vec![0; bits.div_ceil(8)] };
        for layer1 in ObjectLayer::first(num_object_layers) {
            for layer2 in ObjectLayer::first(num_object_layers) {
                let broad_phase_layer = broad_phase_layer_interface.get_broad_phase_layer(layer2);
                let bit = filter.get_bit(layer1, broad_phase_layer).expect("a broad phase layer does not exist");
                if object_layer_pair_filter.should_collide(layer1, layer2) {
                    set_bit(&mut filter.table, bit, true);
                }
            }
        }
        filter
    }

    /// `None` when a layer does not exist.
    fn get_bit(&self, layer1: ObjectLayer, layer2: BroadPhaseLayer) -> Option<usize> {
        let (layer1, layer2) = (layer1.0 as usize, usize::from(layer2.0));
        let num_broad_phase_layers = self.num_broad_phase_layers as usize;
        (layer1 < self.num_object_layers as usize && layer2 < num_broad_phase_layers)
            .then(|| layer1 * num_broad_phase_layers + layer2)
    }

    /// The number of broad phase layers.
    pub fn get_num_broad_phase_layers(&self) -> u32 {
        self.num_broad_phase_layers
    }
}

/// A layer that does not exist collides with all.
impl ObjectVsBroadPhaseLayerFilter for ObjectVsBroadPhaseLayerFilterTable {
    fn should_collide(&self, layer1: ObjectLayer, layer2: BroadPhaseLayer) -> bool {
        let bit = self.get_bit(layer1, layer2);
        debug_assert!(bit.is_some());
        bit.is_none_or(|bit| get_bit(&self.table, bit))
    }
}
