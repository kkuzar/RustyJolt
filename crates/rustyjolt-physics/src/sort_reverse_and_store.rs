// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The order in which a walk visits the 4 children of a node. The walk takes the last one first.
#![allow(dead_code, reason = "for the compounds and the height field")]

use rustyjolt_math::{UVec4, Vec4};

/// Sorts from high to low and keeps the values that are less than `max_value`, with their identifiers. Returns how many.
#[inline(always)]
pub(crate) fn sort_reverse_and_store(
    mut values: Vec4,
    max_value: f32,
    identifiers: &mut UVec4,
    sorted_values: &mut [f32; 4],
) -> usize {
    Vec4::sort4_reverse(&mut values, identifiers);
    let num_results = Vec4::less(values, Vec4::replicate(max_value)).count_trues() as usize;

    // Shift out the values that are too high, which come first
    *sorted_values = values.reinterpret_as_int().shift_components4_minus(num_results).store_int4().map(f32::from_bits);
    *identifiers = identifiers.shift_components4_minus(num_results);
    num_results
}

/// Moves the identifiers for which `value` is true to the front, in the same order. Returns how many.
#[inline(always)]
pub(crate) fn count_and_sort_trues(value: UVec4, identifiers: &mut UVec4) -> usize {
    *identifiers = UVec4::sort4_true(value, *identifiers);
    value.count_trues() as usize
}

#[cfg(test)]
mod tests {
    use super::*;
    use rustyjolt_testkit::Random;
    use std::collections::BTreeSet;

    #[test]
    fn keeps_the_low_values() {
        let mut random = Random::default();
        for _ in 0..10_000 {
            let values: [f32; 4] = std::array::from_fn(|_| (random.bits() % 6) as f32);
            let max = (random.bits() % 7) as f32;
            let (mut ids, mut sorted) = (UVec4::new(0, 1, 2, 3), [0.0; 4]);
            let [x, y, z, w] = values;
            let num = sort_reverse_and_store(Vec4::new(x, y, z, w), max, &mut ids, &mut sorted);
            assert_eq!(num, values.iter().filter(|&&v| v < max).count());
            assert!(sorted[..num].is_sorted_by(|a, b| a >= b));
            let ids = &ids.store_int4()[..num];
            assert!(ids.iter().zip(sorted).all(|(&id, v)| values[id as usize] == v && v < max));
            assert_eq!(ids.iter().collect::<BTreeSet<_>>().len(), num);
        }
    }

    #[test]
    fn keeps_the_trues() {
        for bits in 0..16_u32 {
            let is_true = |i: u32| bits >> i & 1 != 0;
            let [x, y, z, w] = [0, 1, 2, 3].map(|i| if is_true(i) { !0 } else { 0 });
            let mut ids = UVec4::new(0, 1, 2, 3);
            let num = count_and_sort_trues(UVec4::new(x, y, z, w), &mut ids);
            assert!(ids.store_int4()[..num].iter().copied().eq((0..4).filter(|&i| is_true(i))));
        }
    }
}
