// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

/// The seed of [`hash_bytes`] for the first block of data.
pub const HASH_SEED: u64 = 0xcbf2_9ce4_8422_2325;

/// The FNV-1a hash of `data`. `seed` is [`HASH_SEED`] or the hash of the previous data.
///
/// Also `HashString` of C++, which gives another result for characters outside ASCII where `char` is signed.
pub const fn hash_bytes(data: &[u8], seed: u64) -> u64 {
    let mut hash = seed;
    let mut i = 0;
    while i < data.len() {
        hash = (hash ^ data[i] as u64).wrapping_mul(0x100_0000_01b3);
        i += 1;
    }
    hash
}

/// A 64 bit hash function by Thomas Wang, Jan 1997.
pub const fn hash64(value: u64) -> u64 {
    let mut hash = (!value).wrapping_add(value << 21);
    hash ^= hash >> 24;
    hash = hash.wrapping_mul(265);
    hash ^= hash >> 14;
    hash = hash.wrapping_mul(21);
    hash ^= hash >> 28;
    hash.wrapping_add(hash << 31)
}

/// `Hash<T>` of C++. The order of the elements in an [`UnorderedMap`](crate::UnorderedMap) depends on it.
pub trait Hash {
    /// Calculates the hash.
    fn get_hash(&self) -> u64;
}

macro_rules! hash {
    ($($type:ty: $value:ident => $bytes:expr),* $(,)?) => {
        $(impl Hash for $type {
            fn get_hash(&self) -> u64 {
                let $value = self;
                hash_bytes($bytes, HASH_SEED)
            }
        })*
    };
}

hash! {
    i32: v => &v.to_le_bytes(),
    u32: v => &v.to_le_bytes(),
    u64: v => &v.to_le_bytes(),
    // -0 and 0 are equal, so they need the same hash
    f32: v => &(if *v == 0.0 { 0.0 } else { *v }).to_le_bytes(),
    f64: v => &(if *v == 0.0 { 0.0 } else { *v }).to_le_bytes(),
    str: v => v.as_bytes(),
    String: v => v.as_bytes(),
}

impl<T: Hash + ?Sized> Hash for &T {
    fn get_hash(&self) -> u64 {
        (**self).get_hash()
    }
}

/// Adds the hash of `value` to `seed`. Based on <https://github.com/jonmaiga/mx3> by Jon Maiga.
pub fn hash_combine(seed: &mut u64, value: &(impl Hash + ?Sized)) {
    const C: u64 = 0xbea2_25f9_eb34_556d;

    // mix_stream(h, x)
    let mut x = value.get_hash().wrapping_mul(C);
    x ^= x >> 39;
    let mut h = seed.wrapping_add(x.wrapping_mul(C)).wrapping_mul(C);

    // mix(h)
    h = (h ^ (h >> 32)).wrapping_mul(C);
    h = (h ^ (h >> 29)).wrapping_mul(C);
    h = (h ^ (h >> 32)).wrapping_mul(C);
    *seed = h ^ (h >> 29);
}

/// The hash of several values, for the [`Hash`] of a struct. C++ uses it in `JPH_MAKE_HASHABLE`.
pub fn hash_combine_args(first: &impl Hash, rest: &[impl Hash]) -> u64 {
    let mut seed = first.get_hash();
    rest.iter().for_each(|value| hash_combine(&mut seed, value));
    seed
}
