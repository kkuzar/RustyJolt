// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Compares the bytes with C++, and when reading them fails. See `oracle/src/CoreStream.cpp` and
//! `CoreObjectStream.cpp`.

mod common;
#[path = "common/test_serializable.rs"]
mod test_serializable;

use common::PhysicsMaterialSimple;
use rustyjolt_math::*;
use rustyjolt_stream::*;
use rustyjolt_testkit::{Golden, In, Out};
use std::io::{ErrorKind, Result, Write};
use std::sync::Arc;
use test_serializable::*;

/// `write` and `read` do the same as the arguments of `sWriteRead`. `read` also has to give the bytes back.
fn write_read(
    i: &mut In,
    o: &mut Out,
    write: impl Fn(&mut dyn Write) -> Result<()>,
    read: impl Fn(&mut StreamIn, &mut dyn Write) -> Result<()>,
) {
    let mut factory = Factory::default();
    assert!(factory.register(PhysicsMaterialSimple::RTTI));
    let mut bytes = Vec::new();
    write(&mut bytes).unwrap();

    let mut again = Vec::new();
    read(&mut StreamIn::new(&mut &bytes[..], &factory), &mut again).unwrap();
    assert_eq!(again, bytes);

    let cut = i.u32() as usize % (bytes.len() + 1);
    let result = read(&mut StreamIn::new(&mut &bytes[..cut], &factory), &mut Vec::new());
    assert!(result.as_ref().err().is_none_or(|e| e.kind() == ErrorKind::UnexpectedEof));
    o.bool(result.is_err());

    push_bytes(o, bytes);
}

/// The number of bytes and the bytes, padded to 4.
fn push_bytes(o: &mut Out, mut bytes: Vec<u8>) {
    o.u32(bytes.len() as u32);
    bytes.resize(bytes.len().next_multiple_of(4), 0);
    bytes.chunks(4).for_each(|c| o.u32(u32::from_le_bytes([c[0], c[1], c[2], c[3]])));
}

/// Writes the values, and reads them into values of the same types.
macro_rules! check {
    ($i:ident, $o:ident, $($v:ident: $type:ty),*) => {
        write_read(
            $i,
            $o,
            |s| {
                $($v.save_binary_state(s)?;)*
                Ok(())
            },
            |s, again| {
                $(let mut $v = <$type>::default();
                $v.restore_binary_state(s)?;
                $v.save_binary_state(again)?;)*
                Ok(())
            },
        )
    };
}

fn text(i: &mut In) -> String {
    (0..i.u32()).map(|_| char::from(i.u32() as u8)).collect()
}

fn float3(i: &mut In) -> Float3 {
    let [x, y, z] = i.f32s();
    Float3::new(x, y, z)
}

fn double3(i: &mut In) -> Double3 {
    let [x, y, z] = i.f64s();
    Double3::new(x, y, z)
}

fn vec4(i: &mut In) -> Vec4 {
    let [x, y, z, w] = i.f32s();
    Vec4::new(x, y, z, w)
}

fn dmat44(i: &mut In) -> DMat44 {
    DMat44::with_translation(vec4(i), vec4(i), vec4(i), double3(i).into())
}

fn color(i: &mut In) -> Color {
    let [r, g, b, a] = i.u32().to_le_bytes();
    Color { r, g, b, a }
}

fn list<T>(i: &mut In, element: impl Fn(&mut In) -> T) -> Vec<T> {
    (0..i.u32()).map(|_| element(i)).collect()
}

#[test]
fn stream() {
    let g = Golden::load("core.stream");
    g.check("numbers", |i, o| {
        let (a, b, c, d) = (i.u32() as u8, i.u32() as u16, i.i32(), i.u32());
        let e = u64::from(i.u32()) | u64::from(i.u32()) << 32;
        let (f, g, h, r) = (i.f32(), i.f64(), i.u32() != 0, i.f64() as Real);
        check!(i, o, a: u8, b: u16, c: i32, d: u32, e: u64, f: f32, g: f64, h: bool, r: Real);
    });
    g.check("vectors", |i, o| {
        let (a, b, c) = (Vec3::from(float3(i)), DVec3::from(double3(i)), vec4(i));
        let (d, e) = (UVec4::load_int4(&i.u32s()), Quat::from(vec4(i)));
        let (f, g) = (Mat44::new(vec4(i), vec4(i), vec4(i), vec4(i)), dmat44(i));
        let (h, j, k, l) = (float3(i), vec4(i).store_float4(), double3(i), color(i));
        let [x, y, z] = i.f64s();
        let r = RVec3::new(x as Real, y as Real, z as Real);
        check!(i, o, a: Vec3, b: DVec3, c: Vec4, d: UVec4, e: Quat, f: Mat44, g: DMat44, h: Float3, j: Float4,
            k: Double3, l: Color, r: RVec3);
    });
    g.check("arrays", |i, o| {
        let a = list(i, |i| i.u32() as u8);
        let b = list(i, |i| Vec3::from(float3(i)));
        let c = list(i, |i| DVec3::from(double3(i)));
        let (d, e, f) = (list(i, dmat44), list(i, float3), list(i, text));
        let (g, h): ([f32; 3], _) = (i.f32s(), text(i));
        check!(i, o, a: Vec<u8>, b: Vec<Vec3>, c: Vec<DVec3>, d: Vec<DMat44>, e: Vec<Float3>, f: Vec<String>,
            g: [f32; 3], h: String);
    });
    g.check("linear_curve", |i, o| {
        let mut curve = LinearCurve::default();
        for _ in 0..i.u32() * i.u32() {
            curve.add_point(0.3 * i.i32() as f32, i.f32());
        }
        curve.sort();
        (0..10).for_each(|_| o.f32(curve.get_value(0.1 * i.i32() as f32)));
        check!(i, o, curve: LinearCurve);
    });
    g.check("unsorted_curve", |i, o| {
        let x = |i: &mut In| Some(i.i32()).filter(|&x| x != 6).map_or(f32::NAN, |x| 0.3 * x as f32);
        let mut curve = LinearCurve::default();
        for _ in 0..i.u32() {
            curve.add_point(x(i), i.f32());
        }
        (0..10).for_each(|_| o.f32(curve.get_value(x(i))));
    });
    g.check("class_hash", |_, o| {
        o.u32s(&[LinearCurve::RTTI, LinearCurvePoint::RTTI, PhysicsMaterialSimple::RTTI].map(RTTI::get_hash));
    });
    g.check("objects", |i, o| {
        let mut materials: [Option<Arc<dyn common::PhysicsMaterial>>; 4] = [const { None }; 4];
        for material in &mut materials[1..] {
            *material = Some(Arc::new(PhysicsMaterialSimple { debug_name: text(i), debug_color: color(i) }));
        }
        let array = list(i, |i| materials[i.u32() as usize].clone());
        let write = |array: &[_], one: [Option<&Arc<_>>; 2], s: &mut dyn Write| {
            let mut map = ObjectToIDMap::default();
            save_object_array(array, Some(&mut map), s)?;
            save_object_reference(one[0], Some(&mut map), s)?;
            save_object_reference(one[1], None, s)
        };
        write_read(
            i,
            o,
            |s| write(&array, [materials[1].as_ref(); 2], s),
            |s, again| {
                let mut map = IDToObjectMap::<dyn common::PhysicsMaterial>::default();
                let array = restore_object_array(&mut map, s)?;
                let one = [restore_object_reference(&mut map, s)?, restore_object_reference(&mut map, s)?];
                // Gives the same bytes only when shared objects are shared again
                write(&array, [one[0].as_ref(), one[1].as_ref()], again)
            },
        );
    });
}

fn fill(i: &mut In) -> TestSerializable {
    let base = TestSerializableBase {
        uint8: i.u32() as u8,
        uint16: i.u32() as u16,
        int: i.i32(),
        uint32: i.u32(),
        uint64: u64::from(i.u32()) | u64::from(i.u32()) << 32,
        float: i.f32(),
        double: i.f64(),
        bool: i.u32() != 0,
        float3: float3(i),
        float4: vec4(i).store_float4(),
        double3: double3(i),
        quat: vec4(i).into(),
        vec3: float3(i).into(),
        dvec3: double3(i).into(),
        vec4: vec4(i),
        uvec4: UVec4::load_int4(&i.u32s()),
        mat44: Mat44::new(vec4(i), vec4(i), vec4(i), vec4(i)),
        dmat44: dmat44(i),
        string: list(i, |i| i.u32()).into_iter().map(|c| char::from(b"\"\\\n\t ntx{"[c as usize])).collect(),
    };
    TestSerializable {
        base,
        second: TestSerializableBase2 { base2: i.u32() },
        test_enum: [TestEnum::A, TestEnum::B, TestEnum::C][i.u32() as usize],
        int_vector: list(i, |i| i.i32()),
        bool_vector: list(i, |i| i.u32() != 0).into_iter().collect(),
        float_vector: i.f32s(),
        array_of_vector: std::array::from_fn(|_| list(i, |i| i.f32())),
        vector_of_vector: list(i, |i| list(i, |i| i.i32())),
        ..Default::default()
    }
}

/// Writes the object, and checks that reading the bytes gives an object with the same bytes.
fn write_and_read<T: SerializableObject + HasRTTI>(object: &T, stream_type: EStreamType) -> Vec<u8> {
    let mut factory = Factory::default();
    assert!(factory.register(T::RTTI));
    let (mut bytes, mut again) = (Vec::new(), Vec::new());
    write_object(object, stream_type, &mut bytes).unwrap();
    write_object(&*read_object::<T>(&bytes, &factory).unwrap(), stream_type, &mut again).unwrap();
    assert_eq!(bytes, again);
    bytes
}

/// The text that a float has as `mFloat`, or a double as `mDouble`.
fn text_of(base: TestSerializableBase, line: usize) -> Vec<u8> {
    let bytes = write_and_read(&base, EStreamType::Text);
    let text = String::from_utf8(bytes).unwrap();
    // The attributes are the last lines
    text.lines().rev().nth(TestSerializableBase::default().attributes().len() - 1 - line).unwrap().trim().into()
}

fn push_f32(o: &mut Out, float: f32) {
    push_bytes(o, text_of(TestSerializableBase { float, ..Default::default() }, 5));
}

fn push_f64(o: &mut Out, double: f64) {
    push_bytes(o, text_of(TestSerializableBase { double, ..Default::default() }, 6));
}

#[test]
fn object_stream() {
    let g = Golden::load("core.object_stream");
    g.check("float_text", |i, o| {
        (0..16).for_each(|_| push_f32(o, i.f32()));
    });
    g.check("double_text", |i, o| {
        (0..12).for_each(|_| push_f64(o, i.f64()));
    });
    g.check("special_text", |_, o| {
        let (inf, nan) = (f32::INFINITY, f32::NAN);
        for v in [0.0, -0.0, inf, -inf, nan, f32::MIN_POSITIVE, f32::MAX, -f32::MAX, 1.0e-45, -1.0e-45] {
            push_f32(o, v);
        }
        for v in [0.0001, 0.00001, 999999999.0, 1.0e9, 123456789.0, 100000.0] {
            push_f32(o, v);
        }
        let (inf, nan) = (f64::INFINITY, f64::NAN);
        for v in [0.0, -0.0, inf, -inf, nan, f64::MIN_POSITIVE, f64::MAX, -f64::MAX, f64::from_bits(1)] {
            push_f64(o, v);
        }
        for v in [0.0001, 0.00001, 99999999999999999.0, 1.0e16, 1.0e17, 0.1] {
            push_f64(o, v);
        }
    });
    g.check("write_object", |i, o| {
        let mut objects = [fill(i), fill(i), TestSerializable::default()];
        let links: [[usize; 2]; 3] = std::array::from_fn(|_| i.u32s().map(|n| n as usize));
        // The last object first, because an object must be complete before others share it
        let mut shared: [Option<Arc<TestSerializable>>; 4] = [const { None }; 4];
        for n in (0..3).rev() {
            let mut object = std::mem::take(&mut objects[n]);
            object.reference = shared[links[n][0]].clone();
            object.pointer = object.reference.as_ref().map(Arc::downgrade).unwrap_or_default();
            object.reference_const = shared[links[n][1]].clone();
            shared[n] = Some(Arc::new(object));
        }
        let stream_type = if i.u32() != 0 { EStreamType::Text } else { EStreamType::Binary };
        push_bytes(o, write_and_read(&**shared[0].as_ref().unwrap(), stream_type));
    });
    g.check("write_curve", |i, o| {
        let curve = LinearCurve { points: list(i, |i| LinearCurvePoint { x: i.f32(), y: i.f32() }) };
        push_bytes(o, write_and_read(&curve, EStreamType::Text));
        push_bytes(o, write_and_read(&curve, EStreamType::Binary));
    });
    g.check("read_other", |i, o| {
        let length = i.u32() as usize;
        let mut file: Vec<u8> = (0..length.div_ceil(4)).flat_map(|_| i.u32().to_le_bytes()).collect();
        file.truncate(length);
        let mut factory = Factory::default();
        assert!(factory.register(TestSerializable::RTTI));
        let object = read_object::<TestSerializable>(&file, &factory);
        o.bool(object.is_ok());
        if let Ok(object) = object {
            let mut again = Vec::new();
            write_object(&*object, EStreamType::Binary, &mut again).unwrap();
            push_bytes(o, again);
        }
    });
}
