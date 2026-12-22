// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{BodyID, BodyPair, SubShapeID, SubShapeIDPair};
use rustyjolt_core::sync::{AtomicU32, Ordering::Relaxed};
use rustyjolt_core::{KeyValue, StaticArray};
use rustyjolt_math::Float3;
use rustyjolt_stream::binary_state;

/// A stable manifold needs at most 4 contact points.
pub const MAX_CONTACT_POINTS: usize = 4;
/// The handle of no manifold: the end of a list of manifolds. C++ `ManifoldMap::cInvalidHandle`.
pub const INVALID_MANIFOLD_HANDLE: u32 = u32::MAX;

// The sizes in words, for the same bytes as C++.
const POINT_WORDS: usize = 7;
const HEAD_WORDS: usize = 8;
const FLAGS_AND_NUM_POINTS: usize = 7;
pub(super) const BODY_PAIR_WORDS: u32 = 7;

#[inline]
fn float(words: &[AtomicU32], i: usize) -> f32 {
    f32::from_bits(words[i].load(Relaxed))
}

#[inline]
fn float3(words: &[AtomicU32], i: usize) -> Float3 {
    Float3::new(float(words, i), float(words, i + 1), float(words, i + 2))
}

fn store<const N: usize>(words: &[AtomicU32], values: [u32; N]) {
    words[..N].iter().zip(values).for_each(|(word, value)| word.store(value, Relaxed));
}

/// A contact point in local space, to keep its impulse for the next step.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct CachedContactPoint {
    /// The position in the space of body 1.
    pub position1: Float3,
    /// The position in the space of body 2.
    pub position2: Float3,
    /// The total impulse of the last update.
    pub non_penetration_lambda: f32,
}

binary_state!(CachedContactPoint { position1, position2, non_penetration_lambda });

impl CachedContactPoint {
    #[inline]
    fn load(words: &[AtomicU32; POINT_WORDS]) -> Self {
        Self { position1: float3(words, 0), position2: float3(words, 3), non_penetration_lambda: float(words, 6) }
    }

    #[inline]
    fn store(&self, words: &[AtomicU32; POINT_WORDS]) {
        let (a, b) = (self.position1, self.position2);
        store(words, [a.x, a.y, a.z, b.x, b.y, b.z, self.non_penetration_lambda].map(f32::to_bits));
    }
}

/// The contact of two sub shapes.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct CachedManifold {
    /// The handle of the next manifold of the same body pair, or [`INVALID_MANIFOLD_HANDLE`].
    pub next_with_same_body_pair: u32,
    /// The normal in the space of body 2.
    pub contact_normal: Float3,
    /// The total friction impulses of the last update.
    pub friction_lambda: [f32; 2],
    /// The total angular friction impulse of the last update.
    pub angular_friction_lambda: f32,
    /// [`CONTACT_PERSISTED`](Self::CONTACT_PERSISTED) and [`CCD_CONTACT`](Self::CCD_CONTACT).
    pub flags: u16,
    /// The contact points. A CCD contact has none.
    pub contact_points: StaticArray<CachedContactPoint, MAX_CONTACT_POINTS>,
}

// As in C++, the caller saves the number of points before this and the points after it.
binary_state!(CachedManifold { contact_normal, friction_lambda, angular_friction_lambda });

impl CachedManifold {
    /// The next step also has this contact.
    pub const CONTACT_PERSISTED: u16 = 1;
    /// Continuous collision detection found this contact. It only shows that the listener knows the contact.
    pub const CCD_CONTACT: u16 = 2;

    /// A contact of continuous collision detection.
    pub fn ccd_contact() -> Self {
        Self { next_with_same_body_pair: INVALID_MANIFOLD_HANDLE, flags: Self::CCD_CONTACT, ..Self::default() }
    }

    /// The size of the entry: there is always space for one point.
    #[inline]
    pub(super) fn words(&self) -> u32 {
        (HEAD_WORDS + self.contact_points.len().max(1) * POINT_WORDS) as u32
    }

    /// Writes all [`words`](Self::words), because they hold old data.
    #[inline]
    pub(super) fn store(&self, words: &[AtomicU32]) {
        let (n, [f1, f2]) = (self.contact_normal, self.friction_lambda);
        let [x, y, z, f1, f2, angular] = [n.x, n.y, n.z, f1, f2, self.angular_friction_lambda].map(f32::to_bits);
        let flags_and_num_points = u32::from(self.flags) | (self.contact_points.len() as u32) << 16;
        store(words, [self.next_with_same_body_pair, x, y, z, f1, f2, angular, flags_and_num_points]);
        let (points, _) = words[HEAD_WORDS..].as_chunks();
        self.contact_points.iter().zip(points).for_each(|(point, words)| point.store(words));
        if self.contact_points.is_empty() {
            CachedContactPoint::default().store(&points[0]);
        }
    }
}

/// An entry of the cache: a [`SubShapeIDPair`] and its [`CachedManifold`].
#[derive(Clone, Copy)]
pub struct MKeyValue<'a>(pub(super) KeyValue<'a, 4>);

impl<'a> MKeyValue<'a> {
    #[inline]
    pub(super) fn words(key: &SubShapeIDPair) -> [u32; 4] {
        [
            key.body1_id.get_index_and_sequence_number(),
            key.sub_shape_id1.get_value(),
            key.body2_id.get_index_and_sequence_number(),
            key.sub_shape_id2.get_value(),
        ]
    }

    /// C++ `ToHandle`: a number for [`ManifoldCache::from_handle`](crate::ManifoldCache::from_handle).
    #[inline]
    pub fn handle(&self) -> u32 {
        self.0.handle()
    }

    /// The key.
    #[inline]
    pub fn key(&self) -> SubShapeIDPair {
        let [body1, sub_shape1, body2, sub_shape2] = self.0.key();
        SubShapeIDPair {
            body1_id: BodyID::new(body1),
            sub_shape_id1: SubShapeID::from_value(sub_shape1),
            body2_id: BodyID::new(body2),
            sub_shape_id2: SubShapeID::from_value(sub_shape2),
        }
    }

    /// A copy of the manifold.
    #[inline]
    pub fn get(&self) -> CachedManifold {
        let words = self.0.value();
        CachedManifold {
            next_with_same_body_pair: words[0].load(Relaxed),
            contact_normal: float3(words, 1),
            friction_lambda: [float(words, 4), float(words, 5)],
            angular_friction_lambda: float(words, 6),
            flags: self.flags(),
            contact_points: self.contact_points().collect(),
        }
    }

    /// The flags of the manifold.
    #[inline]
    pub fn flags(&self) -> u16 {
        self.0.value()[FLAGS_AND_NUM_POINTS].load(Relaxed) as u16
    }

    /// Adds flags. Other threads can do the same.
    #[inline]
    pub fn add_flags(&self, flags: u16) {
        // They share the word with the number of points, so do not store it.
        self.0.value()[FLAGS_AND_NUM_POINTS].fetch_or(flags.into(), Relaxed);
    }

    /// The contact points of the manifold.
    #[inline]
    pub fn contact_points(&self) -> impl ExactSizeIterator<Item = CachedContactPoint> + use<'a> {
        let words = self.0.value();
        let num_points = (words[FLAGS_AND_NUM_POINTS].load(Relaxed) >> 16) as usize;
        words[HEAD_WORDS..][..num_points * POINT_WORDS].as_chunks().0.iter().map(CachedContactPoint::load)
    }

    /// The words of the manifold, to copy it.
    #[inline]
    pub(super) fn value(&self) -> &'a [AtomicU32] {
        let words = self.0.value();
        let num_points = (words[FLAGS_AND_NUM_POINTS].load(Relaxed) >> 16) as usize;
        &words[..HEAD_WORDS + num_points.max(1) * POINT_WORDS]
    }

    /// Removes the points of a new manifold for which there is no constraint. Only for the thread that created it.
    pub fn clear_contact_points(&self) {
        self.0.value()[FLAGS_AND_NUM_POINTS].store(0, Relaxed);
    }

    /// Saves the total impulses for the next step: of each contact point, of the friction and of the angular friction.
    #[inline]
    pub fn store_applied_impulses(
        &self,
        non_penetration: impl IntoIterator<Item = f32>,
        friction: [f32; 2],
        angular_friction: f32,
    ) {
        let words = self.0.value();
        for (point, lambda) in words[HEAD_WORDS..].chunks_exact(POINT_WORDS).zip(non_penetration) {
            point[6].store(lambda.to_bits(), Relaxed);
        }
        store(&words[4..], [friction[0], friction[1], angular_friction].map(f32::to_bits));
    }
}

/// Two bodies that were tested for collision, with or without contacts.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct CachedBodyPair {
    /// The position of body B relative to body A, in the space of A.
    pub delta_position: Float3,
    /// The rotation of body B relative to body A: X, Y and Z. W is not negative.
    pub delta_rotation: Float3,
    /// The handle of the first manifold, or [`INVALID_MANIFOLD_HANDLE`].
    pub first_cached_manifold: u32,
}

binary_state!(CachedBodyPair { delta_position, delta_rotation });

impl CachedBodyPair {
    pub(super) fn store(&self, words: &[AtomicU32]) {
        let (p, r) = (self.delta_position, self.delta_rotation);
        let [px, py, pz, rx, ry, rz] = [p.x, p.y, p.z, r.x, r.y, r.z].map(f32::to_bits);
        store(words, [px, py, pz, rx, ry, rz, self.first_cached_manifold]);
    }
}

/// An entry of the cache: a [`BodyPair`] and its [`CachedBodyPair`]. Also the `BodyPairHandle` of C++.
#[derive(Clone, Copy)]
pub struct BPKeyValue<'a>(pub(super) KeyValue<'a, 2>);

impl BPKeyValue<'_> {
    #[inline]
    pub(super) fn words(key: &BodyPair) -> [u32; 2] {
        [key.body_a, key.body_b].map(BodyID::get_index_and_sequence_number)
    }

    /// The key.
    #[inline]
    pub fn key(&self) -> BodyPair {
        let [body_a, body_b] = self.0.key().map(BodyID::new);
        BodyPair { body_a, body_b }
    }

    /// A copy of the body pair.
    #[inline]
    pub fn get(&self) -> CachedBodyPair {
        let words = self.0.value();
        CachedBodyPair {
            delta_position: float3(words, 0),
            delta_rotation: float3(words, 3),
            first_cached_manifold: words[6].load(Relaxed),
        }
    }

    /// Makes this manifold the first one of the pair. Only for the thread that created the pair.
    #[inline]
    pub fn set_first_cached_manifold(&self, handle: u32) {
        self.0.value()[6].store(handle, Relaxed);
    }
}
