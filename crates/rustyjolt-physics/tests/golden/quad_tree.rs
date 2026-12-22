// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Random operations on a tree, equal to those of `oracle/src/PhysQuadTree.cpp`.

use rustyjolt_core::hash_combine;
use rustyjolt_geometry::{AABox, OrientedBox};
use rustyjolt_math::{Mat44, Quat, Vec3};
use rustyjolt_physics::*;
use rustyjolt_testkit::{Golden, In, Out, Random};
use std::sync::Arc;

fn range(random: &mut Random, min: f32, max: f32) -> f32 {
    min + (max - min) * ((random.bits() >> 8) as f32 / 16_777_216.0)
}

fn range3(random: &mut Random, min: f32, max: f32) -> Vec3 {
    let [x, y, z] = [(); 3].map(|()| range(random, min, max));
    Vec3::new(x, y, z)
}

/// 0: anywhere, 1: on a grid with many equal centers, 2: all centers equal, 3: far apart, for a deep tree.
fn random_box(random: &mut Random, style: u32) -> AABox {
    let (mut center, mut half) = (Vec3::new(3.0, 4.0, 5.0), Vec3::one());
    match style {
        0 => {
            center = range3(random, -100.0, 100.0);
            half = range3(random, 0.1, 5.0);
        }
        1 => {
            let r = random.bits();
            center = Vec3::new((r % 10) as f32, (r / 10 % 10) as f32, (r / 100 % 10) as f32) * 4.0;
        }
        2 => half = range3(random, 0.1, 50.0),
        _ => center.set_component(0, (1 << (random.bits() % 24)) as f32),
    }
    AABox::new(center - half, center + half)
}

struct NotLayer(u32);

impl ObjectLayerFilter for NotLayer {
    fn should_collide(&self, layer: ObjectLayer) -> bool {
        u32::from(layer.0) != self.0
    }
}

/// Hashes the hits in their order. With a limit it stops after so many hits.
struct Hits<'a> {
    hash: &'a mut u64,
    limit: u32,
    closest: bool,
    count: u32,
    early_out_fraction: f32,
}

macro_rules! hits {
    ($Result:ty, $Traits:ty, |$self:ident, $hit:ident| $add:block) => {
        impl CollisionCollector<$Result, $Traits> for Hits<'_> {
            fn get_early_out_fraction(&self) -> f32 {
                self.early_out_fraction
            }
            fn reset_early_out_fraction(&mut self, fraction: f32) {
                self.early_out_fraction = fraction;
            }
            fn set_context(&mut self, _: Option<&TransformedShape>) {}
            fn get_context(&self) -> Option<&TransformedShape> {
                None
            }
            fn add_hit(&mut $self, $hit: &$Result) {
                $add
                $self.count += 1;
                if $self.count == $self.limit {
                    $self.early_out_fraction = <$Traits>::SHOULD_EARLY_OUT_FRACTION;
                }
            }
        }
    };
}

macro_rules! cast_hits {
    ($Traits:ty) => {
        hits!(BroadPhaseCastResult, $Traits, |self, hit| {
            hash_combine(self.hash, &hit.body_id.get_index_and_sequence_number());
            hash_combine(self.hash, &hit.fraction.to_bits());
            if self.closest && hit.fraction < self.early_out_fraction {
                self.early_out_fraction = hit.fraction;
            }
        });
    };
}

cast_hits!(CollisionCollectorTraitsCastRay);
cast_hits!(CollisionCollectorTraitsCastShape);
hits!(BodyID, CollisionCollectorTraitsCollideShape, |self, hit| {
    hash_combine(self.hash, &hit.get_index_and_sequence_number());
});

struct World {
    random: Random,
    hash: u64,
    arrays: BodyArrays,
    tracking: Vec<Tracking>,
    tree: QuadTree,
}

impl World {
    fn new(seed: u32, max_bodies: u32) -> Self {
        Self {
            random: Random::new(seed),
            hash: 0,
            arrays: BodyArrays::new(max_bodies),
            tracking: (0..max_bodies).map(|_| Tracking::default()).collect(),
            tree: QuadTree::new(Arc::new(QuadTree::new_allocator(4 * max_bodies))),
        }
    }

    /// Moves some elements from one list to the other.
    fn take(&mut self, from: &mut Vec<BodyID>, max: u32) -> Vec<BodyID> {
        let r = self.random.bits();
        let n = if r.is_multiple_of(4) { 1 } else { 1 + (r >> 2) % max };
        (0..n.min(from.len() as u32)).map(|_| from.swap_remove(self.random.bits() as usize % from.len())).collect()
    }

    fn set_bounds(&mut self, ids: &[BodyID], style: u32) {
        ids.iter().for_each(|id| self.arrays.set_bounds(id.get_index(), &random_box(&mut self.random, style)));
    }

    fn add(&mut self, ids: &mut [BodyID], abort: bool) {
        for id in &*ids {
            let index = id.get_index();
            self.tracking[index as usize].set_layers(BroadPhaseLayer(0), self.arrays.get_object_layer(index));
        }
        let state = self.tree.add_bodies_prepare(&self.arrays, &self.tracking, ids).unwrap();
        ids.iter().for_each(|id| hash_combine(&mut self.hash, &id.get_index_and_sequence_number()));
        if abort {
            self.tree.add_bodies_abort(&self.tracking, state);
        } else {
            self.tree.add_bodies_finalize(&self.tracking, ids.len() as u32, state).unwrap();
        }
    }

    fn update(&mut self, full_rebuild: bool) {
        let full_rebuild = full_rebuild || !self.tree.has_bodies();
        self.tree.discard_old_tree();
        let state = self.tree.update_prepare(&self.arrays, &self.tracking, full_rebuild).unwrap();
        self.tree.update_finalize(&self.arrays, &self.tracking, state);
    }

    fn queries(&mut self, style: u32) {
        let Self { random, hash, tracking, tree, .. } = self;
        let filter = &NotLayer(random.bits() % 5);
        let limit = if random.bits().is_multiple_of(3) { 1 + random.bits() % 6 } else { 0 };
        let closest = random.bits().is_multiple_of(2);
        let box_ = random_box(random, if style == 3 { 3 } else { 0 });
        let (center, mut direction) = (range3(random, -20.0, 60.0), range3(random, -200.0, 200.0));
        let axis = random.bits() as usize % 6;
        if axis < 3 {
            let mut along = Vec3::zero();
            along.set_component(axis, direction[axis]);
            direction = along;
        }
        let radius = range(random, 0.1, 50.0);
        let x = range(random, 0.1, 1.0);
        let [y, z, w] = [(); 3].map(|()| range(random, -1.0, 1.0));
        let orientation = Mat44::rotation_translation(Quat::new(x, y, z, w).normalized(), center);
        let oriented_box = OrientedBox { orientation, half_extents: range3(random, 0.1, 50.0) };

        let mut query = |early_out_fraction, f: &dyn Fn(&mut Hits)| {
            let mut hits = Hits { hash: &mut *hash, limit, closest, count: 0, early_out_fraction };
            f(&mut hits);
            let count = hits.count;
            hash_combine(hash, &count);
        };
        query(1.0 + f32::EPSILON, &|c| tree.cast_ray(&RayCast { origin: center, direction }, c, filter, tracking));
        query(f32::MAX, &|c| tree.collide_aabox(&box_, c, filter, tracking));
        query(f32::MAX, &|c| tree.collide_sphere(center, radius, c, filter, tracking));
        query(f32::MAX, &|c| tree.collide_point(center, c, filter, tracking));
        query(f32::MAX, &|c| tree.collide_oriented_box(&oriented_box, c, filter, tracking));
        query(1.0 + f32::EPSILON, &|c| tree.cast_aabox(&AABoxCast { box_, direction }, c, filter, tracking));
    }

    /// All nodes with their index, links and boxes.
    fn hash_tree(&mut self) {
        let mut put = |v: u32| hash_combine(&mut self.hash, &v);
        self.tree.dump().iter().flatten().for_each(|&word| put(word));
        let bounds = self.tree.get_bounds();
        (0..3).for_each(|i| [bounds.min[i], bounds.max[i]].iter().for_each(|v| put(v.to_bits())));
        put(self.tree.has_bodies().into());
        put(self.tree.is_dirty().into());
    }
}

const SIZES: [u32; 4] = [1, 10, 300, 3000];

fn operations(i: &mut In, o: &mut Out) {
    let (seed, max_bodies, style) = (i.u32(), SIZES[i.u32() as usize], i.u32());
    let mut world = World::new(seed, max_bodies);
    for b in 0..max_bodies {
        world.arrays.set_layers(b, ObjectLayer((world.random.bits() % 4) as _), BroadPhaseLayer(0));
    }
    let mut outside: Vec<_> = (0..max_bodies).map(|b| BodyID::with_sequence_number(b, 1)).collect();
    let mut inside = Vec::new();
    let max_group = (max_bodies / 4).max(1);
    for _ in 0..60 {
        match world.random.bits() % 16 {
            0..6 => {
                let mut ids = world.take(&mut outside, max_group);
                if !ids.is_empty() {
                    world.set_bounds(&ids, style);
                    let abort = world.random.bits().is_multiple_of(8);
                    world.add(&mut ids, abort);
                    if abort { &mut outside } else { &mut inside }.extend(ids);
                }
            }
            6..8 => {
                let ids = world.take(&mut inside, max_group);
                if !ids.is_empty() {
                    world.tree.remove_bodies(&world.tracking, &ids);
                }
                outside.extend(ids);
            }
            8..11 => {
                let ids = world.take(&mut inside, max_group);
                world.set_bounds(&ids, style);
                world.tree.notify_bodies_aabb_changed(&world.arrays, &world.tracking, &ids);
                inside.extend(ids);
            }
            11..13 => {
                let full_rebuild = world.random.bits().is_multiple_of(3);
                world.update(full_rebuild);
            }
            _ => world.queries(style),
        }
        world.hash_tree();
        o.u64(world.hash);
    }
}

#[test]
fn quad_tree() {
    let g = Golden::load("physics.quad_tree");
    g.check("operations", operations);
}
