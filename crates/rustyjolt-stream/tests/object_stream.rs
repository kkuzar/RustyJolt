// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Files of ObjectStream that are wrong, or that someone made to do harm, and what `enum_attribute!` accepts.

#[path = "common/test_serializable.rs"]
mod test_serializable;

use rustyjolt_stream::*;
use rustyjolt_testkit::Random;
use std::io::{ErrorKind, Result};
use std::sync::{Arc, Weak};
use test_serializable::*;

/// A class of an application, with each way to put an object in another one.
#[derive(Default)]
struct Node {
    value: u8,
    flags: Flags,
    text: Vec<String>,
    children: Vec<Node>,
    next: Option<Arc<Node>>,
    parent: Weak<Node>,
    base: Option<Arc<dyn Base>>,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct Flags(u8);

enum_attribute!(Flags(u8));
rtti!(dyn Base, "TestSerializableBase" { ..TestSerializableBase });
rtti!(Node, "Node" {
    "value": value, "flags": flags, "text": text, "children": children, "next": next, "parent": parent, "base": base,
});

fn factory() -> Factory {
    let mut factory = Factory::default();
    assert!(factory.register(Node::RTTI) && factory.register(TestSerializable::RTTI));
    factory
}

fn read(file: &str) -> Result<Arc<Node>> {
    read_object(format!("TOS 1.00 {file}").as_bytes(), &factory())
}

fn kind(file: &str) -> ErrorKind {
    read(file).err().expect("an error").kind()
}

fn write(object: &dyn SerializableObject, stream_type: EStreamType) -> Vec<u8> {
    let mut bytes = Vec::new();
    write_object(object, stream_type, &mut bytes).unwrap();
    bytes
}

/// A binary file from numbers and strings.
fn binary(parts: &[&dyn BinaryState]) -> Vec<u8> {
    let mut bytes = b"BOS 1.00".to_vec();
    parts.iter().for_each(|part| part.save_binary_state(&mut bytes).unwrap());
    bytes
}

#[test]
fn unknown_things_are_skipped() {
    // Also an array of arrays with different lengths, where C++ loses its place
    let node = read(
        "declare Gone 2 a string b array pointer Gone
         declare Node 5 x array array instance Gone value uint8 y mat44 next instance Node z array array int
         object Gone 9 \"text\" 1 7
         object Node 1  2 1 \"a\" 0 2 \"b\" 1 5 \"c\" 0  7  1 2 3 4 5 6 7 8 9 10 11 12 13 14 15 16  2  3 0 2 1 2 1 3
         object Node 2  0  8  1 2 3 4 5 6 7 8 9 10 11 12 13 14 15 16  0  0",
    )
    .unwrap();
    assert_eq!((node.value, node.next.as_ref().unwrap().value), (7, 8));
}

#[test]
fn wrong_references_are_null() {
    let start = "declare Node 3 value uint8 next instance Node base instance TestSerializableBase \
                 declare TestSerializable 1 mUInt8 uint8";
    // An object that does not exist, and one of another class
    let node = read(&format!("{start} object Node 1 5 9 1")).unwrap();
    assert!(node.next.is_none() && node.base.is_none());
    let node = read(&format!("{start} object Node 1 5 2 2 object TestSerializable 2 6")).unwrap();
    assert!(node.next.is_none());
    assert_eq!(node.base.as_ref().unwrap().base().uint8, 6);
    // A cycle
    let node = read(&format!("{start} object Node 1 5 2 0 object Node 2 6 1 0")).unwrap();
    let next = node.next.as_ref().unwrap();
    assert!(next.value == 6 && next.next.is_none());
    // Of two objects with one number the first counts, as in C++
    let node = read(&format!("{start} object Node 1 5 2 0 object Node 2 6 0 0 object Node 2 7 0 0")).unwrap();
    assert_eq!(node.next.as_ref().unwrap().value, 6);
}

#[test]
fn enums() {
    let flags = |number: &str| read(&format!("declare Node 1 flags uint32 object Node 1 {number}")).map(|n| n.flags);
    assert_eq!(flags("0").unwrap(), Flags(0));
    assert_eq!(flags("255").unwrap(), Flags(255));
    assert_eq!(flags("256").unwrap_err().kind(), ErrorKind::InvalidData);
    let node = Node { flags: Flags(0b101010), ..Default::default() };
    for stream_type in [EStreamType::Text, EStreamType::Binary] {
        let node: Arc<Node> = read_object(&write(&node, stream_type), &factory()).unwrap();
        assert_eq!(node.flags, Flags(0b101010));
    }
    let read = |number: u32| {
        let file = format!("TOS 1.00 declare TestSerializable 1 mEnum uint32 object TestSerializable 1 {number}");
        read_object::<TestSerializable>(file.as_bytes(), &factory()).map(|o| o.test_enum)
    };
    assert_eq!(read(2).unwrap(), TestEnum::C);
    assert_eq!(read(3).unwrap_err().kind(), ErrorKind::InvalidData);
}

#[test]
fn files_with_errors() {
    use ErrorKind::{InvalidData, UnexpectedEof};
    assert!(read_object::<Node>(b"TOS 2.00", &factory()).is_err() && read_object::<Node>(b"TOS", &factory()).is_err());
    for (file, error) in [
        ("", InvalidData),
        ("value", InvalidData),
        ("int", InvalidData),
        ("object Node 1", InvalidData),
        ("declare Node 0 declare Node 0", InvalidData),
        ("declare Node 1 value object object Node 1 5", InvalidData),
        ("declare Node 1 value uint8 object Node 1 300", InvalidData),
        ("declare Node 1 value uint8 object Node 1 5x", InvalidData),
        ("declare Node 1 value uint8 object Node 1 \u{e9}", InvalidData),
        ("declare Node 1 value uint8 object Node 0 5", InvalidData),
        ("declare Node 1 value uint8 object Node 1", UnexpectedEof),
        ("declare Node 1 value uint8 object Node 1 5 object", UnexpectedEof),
        ("declare Node 2 value uint8", UnexpectedEof),
        ("declare Node 1 x instance Other object Node 1", InvalidData),
        ("declare Node 1 text array string object Node 1 1 x", InvalidData),
        ("declare Node 1 text array string object Node 1 1 \"x", UnexpectedEof),
        ("declare Other 0 object Other 1", InvalidData),
    ] {
        assert_eq!(kind(file), error, "{file}");
    }
    // The first object is of another class
    let file = "declare TestSerializable 0 declare Node 0 object TestSerializable 1 object Node 2";
    assert_eq!(kind(file), InvalidData);
}

#[test]
fn lengths_that_the_file_does_not_hold() {
    for attribute in ["text array string", "children array instance Node", "x array int", "x array array int"] {
        let file = format!("declare Node 1 {attribute} object Node 1 4294967295 ");
        assert_eq!(kind(&file), ErrorKind::UnexpectedEof, "{attribute}");
    }
    assert_eq!(kind("declare Node 4294967295 "), ErrorKind::UnexpectedEof);
    let length = 0x7fff_ffff_u32;
    assert!(read_object::<Node>(&binary(&[&0_u32, &length, &0_u32]), &factory()).is_err());
}

#[test]
fn instances_without_data() {
    // C++ reads 4 billion instances here
    for class in ["Node", "Empty"] {
        let file = format!("declare Empty 0 declare Node 1 children array instance {class} object Node 1 4294967295 ");
        assert_ne!(read(&file).err().map(|e| e.kind()), None, "{class}");
        let file = format!("declare Empty 0 declare Node 1 x array instance {class} object Node 1 4294967295 ");
        assert_ne!(read(&file).err().map(|e| e.kind()), None, "{class}");
    }
    // A few are possible
    assert!(read("declare Empty 0 declare Node 1 x array instance Empty object Node 1 3").is_ok());
    // 2^90 instances
    let mut file = String::from("declare C0 0 ");
    for i in 1..90 {
        file += &format!("declare C{i} 2 a instance C{0} b instance C{0} ", i - 1);
    }
    assert_eq!(kind(&format!("{file} declare Node 1 x instance C89 object Node 1")), ErrorKind::InvalidData);
}

#[test]
fn objects_in_objects() {
    let max = StreamIn::MAX_DEPTH as usize;
    // An instance that contains itself
    assert_eq!(kind("declare X 1 x instance X declare Node 1 x instance X object Node 1"), ErrorKind::InvalidData);
    let arrays = |n: usize| format!("declare Node 1 x {} int object Node 1 {}", "array ".repeat(n), "1 ".repeat(n + 1));
    assert!(read(&arrays(8)).is_ok());
    assert!(read(&arrays(9)).is_err() && read(&arrays(100_000)).is_err());
    let children =
        |n: usize| read(&format!("declare Node 1 children array instance Node object Node 1 {}0", "1 ".repeat(n - 1)));
    assert!(children(max).is_ok() && children(max + 1).is_err() && children(100_000).is_err());
    // Chains of references, from the first object and from the last
    let chain = |ids: &mut dyn Iterator<Item = usize>| {
        let start = String::from("declare Node 1 next instance Node ");
        read(&ids.fold(start, |file, id| file + &format!("object Node {id:X} {:X} ", id - 1)))
    };
    assert!(chain(&mut (1..=max).rev()).is_ok());
    assert!(chain(&mut (1..=max + 1).rev()).is_err() && chain(&mut (1..=100_000).rev()).is_err());
    assert!(chain(&mut (1..=100_000)).is_ok());
}

/// The largest use of the stack: skipped arrays in instances.
#[test]
fn arrays_in_instances() {
    let max = StreamIn::MAX_DEPTH as usize;
    let file = |levels: usize| {
        let arrays = "array ".repeat(8);
        format!("declare X 1 x {arrays} instance X declare Node 1 x {arrays} instance X object Node 1 ")
            + &"1 ".repeat(8 * levels - 1)
            + "0"
    };
    assert!(read(&file(max)).is_ok() && read(&file(max + 1)).is_err());
}

/// Each object is at a small depth when it is read, but the chain is longer than the limit.
#[test]
fn a_long_chain_in_parts() {
    let max = StreamIn::MAX_DEPTH as usize;
    let file = |length: usize| {
        // The first object has all others as children, the last of the chain first
        let mut file =
            format!("declare Node 2 next instance Node children array instance Node object Node 1 0 {length} ");
        (0..length).for_each(|i| file += &format!("{:X} 0 ", i + 2));
        (0..length).for_each(|i| file += &format!("object Node {:X} {:X} 0 ", i + 2, if i == 0 { 0 } else { i + 1 }));
        file
    };
    assert!(read(&file(max - 2)).is_ok());
    assert_eq!(kind(&file(max - 1)), ErrorKind::InvalidData);
    assert_eq!(kind(&file(50_000)), ErrorKind::InvalidData);
}

#[test]
fn repeated_strings() {
    // One string of 100 KB, then 100000 times its number: 10 GB
    let (declare, object, array, string) = (0_u32, 1_u32, 4_u32, 12_u32);
    let (node, text) = (String::from("Node"), String::from("text"));
    let file = |count: u32| {
        let ids = vec![0x8000_0002_u32; count as usize - 1];
        let mut file = binary(&[&declare, &node, &1_u32, &text, &array, &string, &object, &0x8000_0000_u32, &1_u32]);
        count.save_binary_state(&mut file).unwrap();
        "x".repeat(100_000).save_binary_state(&mut file).unwrap();
        ids.iter().for_each(|id| id.save_binary_state(&mut file).unwrap());
        file
    };
    let node: Arc<Node> = read_object(&file(60), &factory()).unwrap();
    assert!(node.text.len() == 60 && node.text.iter().all(|text| text.len() == 100_000));
    assert_eq!(read_object::<Node>(&file(100_000), &factory()).err().unwrap().kind(), ErrorKind::InvalidData);
    // Long names
    let name = |length: usize| format!("declare {} 0 declare Node 0 object Node 1", "x".repeat(length));
    assert!(read(&name(255)).is_ok() && read(&name(256)).is_err());
    // A string that comes later or does not exist
    assert!(read_object::<Node>(&binary(&[&declare, &0x8000_0000_u32]), &factory()).is_err());
}

#[test]
fn text_that_is_not_utf8_is_latin_1() {
    let file = b"TOS 1.00 declare Node 2 g\xe4 int text array string object Node 1 5 1 \"\xe4\"";
    assert_eq!(read_object::<Node>(file, &factory()).unwrap().text, ["ä"]);
}

#[test]
fn numbers_in_text() {
    let read = |word: &str| {
        let file = format!("TOS 1.00 declare TestSerializable 1 mFloat float object TestSerializable 1 {word}");
        read_object::<TestSerializable>(file.as_bytes(), &factory()).map(|o| o.base.float.to_bits())
    };
    let mut random = Random::new(1);
    let special =
        [0, 1 << 31, 1, 0x007f_ffff, f32::INFINITY.to_bits(), f32::NEG_INFINITY.to_bits(), f32::NAN.to_bits()];
    for bits in special.into_iter().chain((0..2000).map(|_| random.bits())) {
        let float = f32::from_bits(bits);
        let base = TestSerializableBase { float, double: float.into(), ..Default::default() };
        let file = write(&TestSerializable { base, ..Default::default() }, EStreamType::Text);
        let object: Arc<TestSerializable> = read_object(&file, &factory()).unwrap();
        if float.is_nan() {
            assert!(object.base.float.is_nan() && object.base.double.is_nan());
        } else {
            assert_eq!((object.base.float.to_bits(), object.base.double), (bits, float.into()));
        }
    }
    for word in ["nan", "-nan", "NaN"] {
        assert!(f32::from_bits(read(word).unwrap()).is_nan(), "{word}"); // C++ on Linux can write -nan
    }
    assert!(read("1e39").is_err() && read("-1e39").is_err() && read("1.5.").is_err());
}

/// What `write_object` accepts, `read_object` accepts too.
#[test]
fn limits_of_the_writer() {
    let max = StreamIn::MAX_DEPTH as usize;
    let both = |node: &Node, good: bool| {
        for stream_type in [EStreamType::Text, EStreamType::Binary] {
            let mut bytes = Vec::new();
            assert_eq!(write_object(node, stream_type, &mut bytes).is_ok(), good);
            assert_eq!(read_object::<Node>(&bytes, &factory()).is_ok(), good);
        }
    };
    // Objects in a chain, the first with some levels of instances around the reference
    let chain = |objects: usize| (0..objects).fold(None, |next, _| Some(Arc::new(Node { next, ..Default::default() })));
    let instances = |levels: usize, next: Option<Arc<Node>>| {
        let inner = Node { next, ..Default::default() };
        (1..levels).fold(inner, |node, _| Node { children: vec![node], ..Default::default() })
    };
    for levels in [1, 2, 50, max] {
        both(&instances(levels, chain(max - levels)), true);
        both(&instances(levels, chain(max - levels + 1)), false);
    }
    // The end of the chain is read before the start
    let long = chain(max).unwrap();
    let last = std::iter::successors(Some(&long), |node| node.next.as_ref()).last().cloned();
    both(&Node { children: vec![instances(1, last), instances(1, Some(long))], ..Default::default() }, false);
    // Each object has a weak reference to the one before it: the reader follows these too
    let siblings = |count: usize| {
        let mut parent = Weak::new();
        let mut children = Vec::new();
        for _ in 0..count {
            let node = Arc::new(Node { parent, ..Default::default() });
            parent = Arc::downgrade(&node);
            children.push(Node { next: Some(node), ..Default::default() });
        }
        Node { children, ..Default::default() }
    };
    both(&siblings(max - 2), true);
    both(&siblings(max - 1), false);
    let mut many = siblings(100_000);
    many.children.reverse();
    both(&many, false);
    // A cycle is no chain
    let cycle = Arc::new_cyclic(|parent| {
        let next = Some(Arc::new(Node { parent: parent.clone(), ..Default::default() }));
        Node { next, ..Default::default() }
    });
    both(&cycle, true);

    let text = |count: usize| Node { text: vec!["x".repeat(400); count], ..Default::default() };
    both(&text(1000), true);
    let empty = |count: usize| Many { all: vec![Empty; count] };
    let mut factory = Factory::default();
    assert!(factory.register(Many::RTTI));
    let mut bytes = Vec::new();
    write_object(&empty(500_000), EStreamType::Binary, &mut bytes).unwrap();
    assert_eq!(read_object::<Many>(&bytes, &factory).unwrap().all.len(), 500_000);
    bytes.clear();
    assert!(write_object(&empty(550_000), EStreamType::Binary, &mut bytes).is_err());
    assert!(read_object::<Many>(&bytes, &factory).is_err());
}

#[derive(Clone, Default)]
struct Empty;
rtti!(Empty, "Empty");

#[derive(Default)]
struct Many {
    all: Vec<Empty>,
}
rtti!(Many, "Many" { "all": all });

/// `WheelSettings` is a base class that can also be created. The order of the classes in the factory must not matter.
#[test]
fn a_base_class_that_can_be_created() {
    trait Wheel: SerializableObject {}
    #[derive(Default)]
    struct WheelSettings {
        radius: f32,
    }
    #[derive(Default)]
    struct WheelSettingsWV {
        base: WheelSettings,
    }
    #[derive(Default)]
    struct Car {
        wheels: Vec<Option<Arc<dyn Wheel>>>,
    }
    impl Wheel for WheelSettings {}
    impl Wheel for WheelSettingsWV {}
    rtti!(dyn Wheel, "WheelSettings" { ..WheelSettings, });
    rtti!(WheelSettings, "WheelSettings": dyn Wheel { "mRadius": radius });
    rtti!(WheelSettingsWV, "WheelSettingsWV": dyn Wheel { ..base });
    rtti!(Car, "Car" { "mWheels": wheels });

    let wheel = || WheelSettings { radius: 2.0 };
    let car = Car { wheels: vec![Some(Arc::new(wheel())), Some(Arc::new(WheelSettingsWV { base: wheel() }))] };
    let bytes = write(&car, EStreamType::Binary);
    let classes = [Car::RTTI, WheelSettings::RTTI, WheelSettingsWV::RTTI];
    for order in [[0, 1, 2], [0, 2, 1], [1, 0, 2], [1, 2, 0], [2, 0, 1], [2, 1, 0]] {
        let mut factory = Factory::default();
        assert!(order.into_iter().all(|class: usize| factory.register(classes[class])));
        let car: Arc<Car> = read_object(&bytes, &factory).unwrap();
        assert!(car.wheels.iter().all(Option::is_some), "{order:?}");
        assert_eq!(write(&*car, EStreamType::Binary), bytes);
    }
}

#[test]
fn damaged_files() {
    let factory = factory();
    let mut random = Random::new(1);
    for stream_type in [EStreamType::Text, EStreamType::Binary] {
        let good = write(&create_test_object(), stream_type);
        for at in 0..good.len() {
            let _ = read_object::<TestSerializable>(&good[..at], &factory);
            for _ in 0..4 {
                let mut file = good.clone();
                for _ in 0..=random.bits() % 3 {
                    let at = random.bits() as usize % file.len();
                    file[at] = if random.bits() & 1 == 0 {
                        random.bits() as u8
                    } else {
                        good[random.bits() as usize % good.len()]
                    };
                }
                if let Ok(object) = read_object::<TestSerializable>(&file, &factory) {
                    write(&*object, stream_type);
                }
            }
        }
    }
}

#[test]
fn errors_of_the_writer_reach_the_caller() {
    let mut space = [0; 100];
    let error = write_object(&create_test_object(), EStreamType::Binary, &mut &mut space[..]);
    assert_eq!(error.unwrap_err().kind(), ErrorKind::WriteZero);
}

#[test]
fn a_sub_type_has_one_class() {
    let mut factory = Factory::new();
    assert!(factory.find_sub_type(15).is_none());
    assert!(factory.register_sub_type(15, Node::RTTI) && factory.register_sub_type(15, Node::RTTI));
    assert!(!factory.register_sub_type(15, TestSerializable::RTTI));
    assert_eq!(factory.find_sub_type(15).unwrap().name, "Node");
    assert!(factory.find("Node").is_none());
}
