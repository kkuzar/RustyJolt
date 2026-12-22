// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Random operations on both broad phases, equal to those of `oracle/src/PhysBroadPhase.cpp`.
#![cfg_attr(not(feature = "double-precision"), expect(clippy::useless_conversion))] // `RVec3` to `Vec3`

use rustyjolt_core::hash_combine;
use rustyjolt_geometry::{AABox, OrientedBox};
use rustyjolt_math::{Mat44, Quat, RVec3, Vec3};
use rustyjolt_physics::*;
use rustyjolt_stream::{binary_state, rtti};
use rustyjolt_testkit::{Golden, In, Out, Random};
use std::sync::{Arc, Mutex};

struct Layers;

impl BroadPhaseLayerInterface for Layers {
    fn get_num_broad_phase_layers(&self) -> u32 {
        4
    }

    fn get_broad_phase_layer(&self, layer: ObjectLayer) -> BroadPhaseLayer {
        BroadPhaseLayer(layer.0 as u8 & 3)
    }
}

/// All filters in one: a number selects what does not collide.
struct Filter(u32);

impl BroadPhaseLayerFilter for Filter {
    fn should_collide(&self, layer: BroadPhaseLayer) -> bool {
        u32::from(layer.0) != self.0 % 6
    }
}

impl ObjectLayerFilter for Filter {
    fn should_collide(&self, layer: ObjectLayer) -> bool {
        u32::from(layer.0) != self.0 % 11
    }
}

impl ObjectVsBroadPhaseLayerFilter for Filter {
    fn should_collide(&self, layer1: ObjectLayer, layer2: BroadPhaseLayer) -> bool {
        (u32::from(layer1.0) + u32::from(layer2.0)) % 5 != self.0 % 7
    }
}

impl ObjectLayerPairFilter for Filter {
    fn should_collide(&self, layer1: ObjectLayer, layer2: ObjectLayer) -> bool {
        u32::from(layer1.0 + layer2.0) % 7 != self.0 % 9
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

/// Hashes which pairs it was asked, in their order.
#[derive(Default)]
struct GroupCalls(Mutex<(u64, u32)>);

rtti!(GroupCalls, "GroupCalls": dyn GroupFilter);
binary_state!(GroupCalls {});

impl GroupFilter for GroupCalls {
    fn can_collide(&self, group1: &CollisionGroup, group2: &CollisionGroup) -> bool {
        let (hash, count) = &mut *self.0.lock().unwrap();
        hash_combine(hash, &group1.sub_group_id);
        hash_combine(hash, &group2.sub_group_id);
        *count += 1;
        !group1.sub_group_id.wrapping_add(group2.sub_group_id.wrapping_mul(2)).is_multiple_of(5)
    }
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
            hash_combine(self.hash, &hit.body_id);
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
    hash_combine(self.hash, hit);
});
hits!(BodyPair, CollisionCollectorTraitsCollideShape, |self, hit| {
    hash_combine(self.hash, &hit.body_a);
    hash_combine(self.hash, &hit.body_b);
});

struct World {
    random: Random,
    hash: u64,
    bodies: BodyManager,
    broad_phase: Box<dyn BroadPhase>,
    outside: Vec<BodyID>,
    inside: Vec<BodyID>,
    group_calls: Option<Arc<GroupCalls>>,
}

fn range(random: &mut Random, min: f32, max: f32) -> f32 {
    min + (max - min) * ((random.bits() >> 8) as f32 / 16_777_216.0)
}

fn range3(random: &mut Random, min: f32, max: f32) -> Vec3 {
    let [x, y, z] = [(); 3].map(|()| range(random, min, max));
    Vec3::new(x, y, z)
}

/// Half of them on a grid, so that there are equal centers.
fn random_position(random: &mut Random) -> RVec3 {
    let r = random.bits();
    if !r.is_multiple_of(2) {
        return range3(random, 0.0, 40.0).into();
    }
    (Vec3::new(((r >> 1) % 5) as f32, ((r >> 5) % 5) as f32, ((r >> 9) % 5) as f32) * 4.0).into()
}

impl World {
    fn new(seed: u32, max_bodies: u32, is_brute_force: bool) -> Self {
        let bodies = BodyManager::new(max_bodies, 1, Arc::new(Layers));
        let broad_phase: Box<dyn BroadPhase> = if is_brute_force {
            Box::new(BroadPhaseBruteForce::new(&bodies))
        } else {
            Box::new(BroadPhaseQuadTree::new(&bodies))
        };
        let mut random = Random::new(seed);
        let add = |_| {
            let r = random.bits();
            let half = Vec3::new(0.5 + (r % 4) as f32, 1.0, 2.0);
            let shape = BoxShape::new(half, DEFAULT_CONVEX_RADIUS, None).unwrap();
            let motion_type =
                [EMotionType::Static, EMotionType::Kinematic, EMotionType::Dynamic][(r >> 2) as usize % 3];
            let (position, layer) = (random_position(&mut random), ObjectLayer(((r >> 4) % 8) as _));
            let mut settings = BodyCreationSettings::new(shape, position, Quat::identity(), motion_type, layer);
            settings.is_sensor = (r >> 7).is_multiple_of(8);
            settings.collide_kinematic_vs_non_dynamic = (r >> 10).is_multiple_of(8);
            bodies.add_body(Body::new(&settings, &Layers).unwrap()).ok().unwrap()
        };
        let outside = (0..max_bodies).map(add).collect();
        Self { random, hash: 0, bodies, broad_phase, outside, inside: Vec::new(), group_calls: None }
    }

    /// Gives two thirds of the bodies a group filter.
    fn add_group_filter(&mut self) {
        let calls = Arc::new(GroupCalls::default());
        for (b, &id) in (0..).zip(&self.outside).filter(|(b, _)| b % 3 != 0) {
            let group = CollisionGroup { group_filter: Some(calls.clone()), group_id: 0, sub_group_id: b };
            self.bodies.body_lock_interface().write(id).unwrap().body().set_collision_group(group);
        }
        self.group_calls = Some(calls);
    }

    fn take(&mut self, is_inside: bool) -> Vec<BodyID> {
        let from = if is_inside { &mut self.inside } else { &mut self.outside };
        let r = self.random.bits();
        let n = 1 + if r.is_multiple_of(2) { 0 } else { (r >> 1) % (self.bodies.get_max_bodies() / 8 + 1) };
        (0..n.min(from.len() as u32)).map(|_| from.swap_remove(self.random.bits() as usize % from.len())).collect()
    }

    fn hash(&mut self, ids: &[BodyID]) {
        for id in ids {
            hash_combine(&mut self.hash, id);
            let is_inside = self.bodies.arrays().get_flag(id.get_index(), body_flags::IS_IN_BROAD_PHASE);
            hash_combine(&mut self.hash, &u32::from(is_inside));
        }
    }

    fn query(&mut self, limit: u32, closest: bool, is_cast: bool, f: impl FnOnce(&dyn BroadPhase, &mut Hits)) {
        let early_out_fraction = if is_cast { 1.0 + f32::EPSILON } else { f32::MAX };
        let mut hits = Hits { hash: &mut self.hash, limit, closest, count: 0, early_out_fraction };
        f(&*self.broad_phase, &mut hits);
        let count = hits.count;
        hash_combine(&mut self.hash, &count);
    }

    fn queries(&mut self) {
        let random = &mut self.random;
        let filter = &Filter(random.bits());
        let limit = if random.bits().is_multiple_of(3) { 1 + random.bits() % 6 } else { 0 };
        let closest = random.bits().is_multiple_of(2);
        let [mut center, half] = [(-5.0, 45.0), (0.1, 20.0)].map(|(min, max)| range3(random, min, max));
        let mut direction = range3(random, -60.0, 60.0);
        let mut radius = range(random, 0.1, 20.0);
        let x = range(random, 0.1, 1.0);
        let [y, z, w] = [(); 3].map(|()| range(random, -1.0, 1.0));
        let r = random.bits();
        if r.is_multiple_of(2) {
            // Spheres that touch a box, and boxes at the same fraction
            let step = |shift: u32| 2.0 * ((r >> shift) % 12) as f32 - 4.0;
            center = Vec3::new(step(1), step(6), step(11));
            radius = (1 + (r >> 16) % 8) as f32;
            direction = Vec3::new(if (r >> 19).is_multiple_of(2) { 64.0 } else { -64.0 }, 0.0, 0.0);
        }
        let orientation = Mat44::rotation_translation(Quat::new(x, y, z, w).normalized(), center);
        let oriented_box = OrientedBox { orientation, half_extents: half };
        let box_ = AABox::new(center - half, center + half);
        let cast = &AABoxCast { box_, direction };
        self.query(limit, closest, true, |b, c| b.cast_ray(&RayCast { origin: center, direction }, c, filter, filter));
        self.query(limit, closest, false, |b, c| b.collide_aabox(&box_, c, filter, filter));
        self.query(limit, closest, false, |b, c| b.collide_sphere(center, radius, c, filter, filter));
        self.query(limit, closest, false, |b, c| b.collide_point(center, c, filter, filter));
        self.query(limit, closest, false, |b, c| b.collide_oriented_box(&oriented_box, c, filter, filter));
        self.query(limit, closest, true, |b, c| b.cast_aabox(cast, c, filter, filter));
        self.query(limit, closest, true, |b, c| b.cast_aabox_no_lock(cast, c, filter, filter));
    }

    fn operation(&mut self) {
        match self.random.bits() % 16 {
            0..5 => {
                let mut ids = self.take(false);
                let state = self.broad_phase.add_bodies_prepare(&mut ids).unwrap();
                let abort = self.random.bits().is_multiple_of(8);
                if abort {
                    self.broad_phase.add_bodies_abort(&mut ids, state);
                } else {
                    self.broad_phase.add_bodies_finalize(&mut ids, state).unwrap();
                    if self.random.bits().is_multiple_of(2) {
                        self.bodies.activate_bodies(self.bodies.body_lock_interface().write_multi(&ids).steps());
                    }
                }
                self.hash(&ids);
                if abort { &mut self.outside } else { &mut self.inside }.extend(ids);
            }
            5..7 => {
                let mut ids = self.take(true);
                self.bodies.deactivate_bodies(self.bodies.body_lock_interface().write_multi(&ids).steps());
                self.broad_phase.remove_bodies(&mut ids);
                self.hash(&ids);
                self.outside.extend(ids);
            }
            7..10 => {
                let mut ids = self.take(true);
                for &id in &ids {
                    let position = random_position(&mut self.random);
                    let mut lock = self.bodies.body_lock_interface().write(id).unwrap();
                    lock.body().set_position_and_rotation_internal(position, Quat::identity(), true);
                }
                self.broad_phase.notify_bodies_aabb_changed(&mut ids, true);
                self.hash(&ids);
                self.inside.extend(ids);
            }
            10..12 => {
                let mut ids = self.take(true);
                for &id in &ids {
                    let layer = ObjectLayer((self.random.bits() % 8) as _);
                    self.bodies
                        .body_lock_interface()
                        .write(id)
                        .unwrap()
                        .body()
                        .set_object_layer_internal(layer, &Layers);
                }
                self.broad_phase.notify_bodies_layer_changed(&mut ids).unwrap();
                self.hash(&ids);
                self.inside.extend(ids);
            }
            12 => self.broad_phase.optimize().unwrap(),
            13..15 => (0..8).for_each(|_| self.queries()),
            _ => {
                let mut ids = self.bodies.active_bodies().get_active_bodies(EBodyType::RigidBody);
                ids.truncate(ids.len().div_ceil(2));
                let filter = &Filter(self.random.bits());
                let distance = range(&mut self.random, 0.0, 1.0);
                let mut hits =
                    Hits { hash: &mut self.hash, limit: 0, closest: false, count: 0, early_out_fraction: f32::MAX };
                let lock = self.bodies.lock_all_bodies();
                self.broad_phase.find_colliding_pairs(lock.bodies(), &mut ids, distance, filter, filter, &mut hits);
                let count = hits.count;
                hash_combine(&mut self.hash, &count);
                if let Some(calls) = &self.group_calls {
                    let (hash, count) = *calls.0.lock().unwrap();
                    hash_combine(&mut self.hash, &hash);
                    hash_combine(&mut self.hash, &count);
                }
                ids.iter().for_each(|id| hash_combine(&mut self.hash, id));
            }
        }
    }

    /// As in a step, with a query between the two parts.
    fn update(&mut self) {
        self.broad_phase.frame_sync();
        let state = {
            let _lock = self.broad_phase.lock_modifications();
            self.broad_phase.update_prepare().unwrap()
        };
        self.hash_all();
        let _lock = self.broad_phase.lock_modifications();
        self.broad_phase.update_finalize(state);
    }

    /// The order of the hits shows the order in the trees.
    fn hash_all(&mut self) {
        let all = AABox::new(Vec3::replicate(-1000.0), Vec3::replicate(1000.0));
        self.query(0, false, false, |b, c| b.collide_aabox(&all, c, &(), &()));
        let bounds = self.broad_phase.get_bounds();
        for i in 0..3 {
            hash_combine(&mut self.hash, &bounds.min[i].to_bits());
            hash_combine(&mut self.hash, &bounds.max[i].to_bits());
        }
    }
}

fn operations(i: &mut In, o: &mut Out, is_brute_force: bool, has_group_filter: bool) {
    let seed = i.u32();
    let mut world = World::new(seed, [1, 10, 100, 500][i.u32() as usize], is_brute_force);
    if has_group_filter {
        world.add_group_filter();
    }
    world.hash_all();
    for step in 0..80 {
        world.operation();
        if step % 4 == 3 {
            world.update();
        }
        world.hash_all();
        o.u64(world.hash);
    }
}

#[test]
fn broad_phase() {
    let g = Golden::load("physics.broad_phase");
    g.check("brute_force", |i, o| operations(i, o, true, false));
    g.check("quad_tree", |i, o| operations(i, o, false, false));
    g.check("quad_tree_group_filter", |i, o| operations(i, o, false, true));
}
