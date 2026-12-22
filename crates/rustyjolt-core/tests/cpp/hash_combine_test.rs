// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use rustyjolt_core::*;

// CPP: HashCombineTest::TestHashBytes
#[test]
fn test_hash_bytes() {
    assert_eq!(hash_bytes(b"This is a test", HASH_SEED), 2733878766136413408);
}

// CPP: HashCombineTest::TestHashString
#[test]
fn test_hash_string() {
    // C++ has a second function because a string there ends with a zero
    const HASH: u64 = hash_bytes("This is a test".as_bytes(), HASH_SEED);
    assert_eq!(HASH, 2733878766136413408);
}

// CPP: HashCombineTest::TestHashStruct
#[test]
fn test_hash_struct() {
    let char_test: &&str = &"This is a test";
    assert_eq!(Hash::get_hash(char_test), 2733878766136413408);

    let str_view_test: &str = "This is a test";
    assert_eq!(str_view_test.get_hash(), 2733878766136413408);

    let str_test = String::from("This is a test");
    assert_eq!(str_test.get_hash(), 2733878766136413408);
}

// CPP: HashCombineTest::TestHashCombine
#[test]
fn test_hash_combine() {
    let val1 = 0;
    let val1_hash = val1.get_hash();
    let val2 = 1;
    let val2_hash = val2.get_hash();

    // Check non-commutative
    let mut seed1 = val1_hash;
    hash_combine(&mut seed1, &val2);
    let mut seed2 = val2_hash;
    hash_combine(&mut seed2, &val1);
    assert_ne!(seed1, seed2);

    // Check that adding a 0 changes the hash
    let mut seed3 = val1_hash;
    hash_combine(&mut seed3, &val1);
    assert_ne!(seed3, val1_hash);
}
