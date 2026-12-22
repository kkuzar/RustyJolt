// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `StringTools.h` has no Rust code of its own. These tests show that the standard library gives the same results.

// CPP: StringToolsTest::TestStringFormat
#[test]
fn test_string_format() {
    let value = 1234;
    assert_eq!(format!("Test: {value}"), "Test: 1234");
}

// CPP: StringToolsTest::TestConvertToString
#[test]
fn test_convert_to_string() {
    assert_eq!(1234.to_string(), "1234");
    assert_eq!((-1).to_string(), "-1");
    assert_eq!(0x7fff_ffff_ffff_ffff_u64.to_string(), "9223372036854775807");
}

// CPP: StringToolsTest::StringReplace
#[test]
fn string_replace() {
    let mut value = String::from("Hello this si si a test");
    value = value.replace("si", "is");
    assert_eq!(value, "Hello this is is a test");
    value = value.replace("is is", "is");
    assert_eq!(value, "Hello this is a test");
    value = value.replace("Hello", "Bye");
    assert_eq!(value, "Bye this is a test");
    value = value.replace("a test", "complete");
    assert_eq!(value, "Bye this is complete");
}

// CPP: StringToolsTest::StringToVector
#[test]
fn string_to_vector() {
    // C++ gives no elements for an empty string, `split` gives one empty element
    let split = |s: &'static str, d| s.split(d).filter(|_| !s.is_empty()).collect::<Vec<_>>();

    assert!(split("", ",").is_empty());

    let value = split("a,b,c", ",");
    assert_eq!(value[0], "a");
    assert_eq!(value[1], "b");
    assert_eq!(value[2], "c");

    let value = split("a,.b,.c,", ".");
    assert_eq!(value[0], "a,");
    assert_eq!(value[1], "b,");
    assert_eq!(value[2], "c,");
}

// CPP: StringToolsTest::VectorToString
#[test]
fn vector_to_string() {
    assert!(Vec::<String>::new().join(",").is_empty());

    let input = ["a", "b", "c"];
    assert_eq!(input.join(","), "a,b,c");
    assert_eq!(input.join(", "), "a, b, c");
}

// CPP: StringToolsTest::ToLower
#[test]
fn to_lower() {
    assert_eq!("123 HeLlO!".to_ascii_lowercase(), "123 hello!");
}

// CPP: StringToolsTest::NibbleToBinary
#[test]
fn nibble_to_binary() {
    let nibble_to_binary = |nibble: u32| format!("{:04b}", nibble & 0xf);
    assert_eq!(nibble_to_binary(0b0000), "0000");
    assert_eq!(nibble_to_binary(0b0001), "0001");
    assert_eq!(nibble_to_binary(0b0010), "0010");
    assert_eq!(nibble_to_binary(0b0011), "0011");
    assert_eq!(nibble_to_binary(0b0100), "0100");
    assert_eq!(nibble_to_binary(0b0101), "0101");
    assert_eq!(nibble_to_binary(0b0110), "0110");
    assert_eq!(nibble_to_binary(0b0111), "0111");
    assert_eq!(nibble_to_binary(0b1000), "1000");
    assert_eq!(nibble_to_binary(0b1001), "1001");
    assert_eq!(nibble_to_binary(0b1010), "1010");
    assert_eq!(nibble_to_binary(0b1011), "1011");
    assert_eq!(nibble_to_binary(0b1100), "1100");
    assert_eq!(nibble_to_binary(0b1101), "1101");
    assert_eq!(nibble_to_binary(0b1110), "1110");
    assert_eq!(nibble_to_binary(0b1111), "1111");

    assert_eq!(nibble_to_binary(0xfffffff0), "0000");
}
