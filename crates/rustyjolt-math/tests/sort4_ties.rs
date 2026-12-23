// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Where the identifiers of equal values go depends on the order of the sorting network. That order is the one of C++.

use rustyjolt_math::{UVec4, Vec4};

/// The 3 passes of `sSort4` of C++, one after the other.
fn network(mut values: [f32; 4], swaps: fn(f32, f32) -> bool) -> [u32; 4] {
    let mut ids = [0, 1, 2, 3];
    for pass in [&[(0, 2), (1, 3)][..], &[(0, 1), (2, 3)], &[(1, 2)]] {
        for &(a, b) in pass {
            if swaps(values[b], values[a]) {
                values.swap(a, b);
                ids.swap(a, b);
            }
        }
    }
    ids
}

#[test]
fn equal_values_keep_the_places_of_cpp() {
    for combination in 0..81_u32 {
        let values: [f32; 4] = std::array::from_fn(|i| (combination / 3_u32.pow(i as u32) % 3) as f32);
        for (sort, swaps) in [
            (Vec4::sort4 as fn(&mut Vec4, &mut UVec4), (|b, a| b < a) as fn(f32, f32) -> bool),
            (Vec4::sort4_reverse, |b, a| b > a),
        ] {
            let [x, y, z, w] = values;
            let (mut sorted, mut ids) = (Vec4::new(x, y, z, w), UVec4::new(0, 1, 2, 3));
            sort(&mut sorted, &mut ids);
            assert_eq!(ids.store_int4(), network(values, swaps), "{values:?}");
        }
    }
    // Two of the places, written out, so that a change of both networks shows
    let (mut values, mut ids) = (Vec4::new(1.0, 1.0, 0.0, 0.0), UVec4::new(0, 1, 2, 3));
    Vec4::sort4(&mut values, &mut ids);
    assert_eq!(ids.store_int4(), [2, 3, 0, 1]);
}
