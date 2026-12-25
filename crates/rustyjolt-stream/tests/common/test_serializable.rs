// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The classes of `third_party/JoltPhysics/UnitTests/ObjectStream/ObjectStreamTest.cpp`.

#![allow(dead_code)] // No test file uses all

use rustyjolt_core::StaticArray;
use rustyjolt_math::*;
use rustyjolt_stream::{SerializableObject, enum_attribute, rtti};
use std::sync::{Arc, Weak};

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub enum TestEnum {
    #[default]
    A,
    B,
    C,
}

enum_attribute!(TestEnum { A, B, C });

#[derive(Debug, PartialEq)]
pub struct TestSerializableBase {
    pub uint8: u8,
    pub uint16: u16,
    pub int: i32,
    pub uint32: u32,
    pub uint64: u64,
    pub float: f32,
    pub double: f64,
    pub bool: bool,
    pub float3: Float3,
    pub float4: Float4,
    pub double3: Double3,
    pub quat: Quat,
    pub vec3: Vec3,
    pub dvec3: DVec3,
    pub vec4: Vec4,
    pub uvec4: UVec4,
    pub mat44: Mat44,
    pub dmat44: DMat44,
    pub string: String,
}

impl Default for TestSerializableBase {
    fn default() -> Self {
        Self {
            uint8: 0,
            uint16: 0,
            int: 0,
            uint32: 0,
            uint64: 0,
            float: 0.0,
            double: 0.0,
            bool: false,
            float3: Float3::default(),
            float4: Float4::default(),
            double3: Double3::default(),
            quat: Quat::identity(),
            vec3: Vec3::zero(),
            dvec3: DVec3::zero(),
            vec4: Vec4::zero(),
            uvec4: UVec4::zero(),
            mat44: Mat44::identity(),
            dmat44: DMat44::identity(),
            string: String::new(),
        }
    }
}

rtti!(TestSerializableBase, "TestSerializableBase" {
    "mUInt8": uint8, "mUInt16": uint16, "mInt": int, "mUInt32": uint32, "mUInt64": uint64, "mFloat": float,
    "mDouble": double, "mBool": bool, "mFloat3": float3, "mFloat4": float4, "mDouble3": double3, "mQuat": quat,
    "mVec3": vec3, "mDVec3": dvec3, "mVec4": vec4, "mUVec4": uvec4, "mMat44": mat44, "mDMat44": dmat44,
    "mString": string,
});

#[derive(Debug, Default, PartialEq)]
pub struct TestSerializableBase2 {
    pub base2: u32,
}

rtti!(TestSerializableBase2, "TestSerializableBase2" { "mBase2": base2 });

/// The two base classes, for `dynamic_cast`.
pub trait Base: SerializableObject {
    fn base(&self) -> &TestSerializableBase;
}

pub trait Base2: SerializableObject {
    fn base2(&self) -> &TestSerializableBase2;
}

impl Base for TestSerializable {
    fn base(&self) -> &TestSerializableBase {
        &self.base
    }
}

impl Base2 for TestSerializable {
    fn base2(&self) -> &TestSerializableBase2 {
        &self.second
    }
}

#[derive(Debug, Default)]
pub struct TestSerializable {
    pub base: TestSerializableBase,
    pub second: TestSerializableBase2,
    pub test_enum: TestEnum,
    pub int_vector: Vec<i32>,
    pub bool_vector: StaticArray<bool, 10>,
    pub float_vector: [f32; 3],
    pub array_of_vector: [Vec<f32>; 3],
    pub vector_of_vector: Vec<Vec<i32>>,
    pub pointer: Weak<TestSerializable>,
    pub reference: Option<Arc<TestSerializable>>,
    pub reference_const: Option<Arc<TestSerializable>>,
}

rtti!(TestSerializable, "TestSerializable": dyn Base, dyn Base2 {
    ..base, ..second,
    "mEnum": test_enum, "mIntVector": int_vector, "mBoolVector": bool_vector, "mFloatVector": float_vector,
    "mArrayOfVector": array_of_vector, "mVectorOfVector": vector_of_vector, "mPointer": pointer,
    "mReference": reference, "mReferenceConst": reference_const,
});

pub fn create_test_object() -> TestSerializable {
    let test2 = Arc::new(TestSerializable {
        base: TestSerializableBase { float: 4.5, ..Default::default() },
        ..Default::default()
    });
    TestSerializable {
        base: TestSerializableBase {
            uint8: 0xff,
            uint16: 0xffff,
            int: -1,
            uint32: 0xf1f2f3f4,
            uint64: 0xf5f6f7f8f9fafbfc,
            float: 0.12345,
            double: f64::EPSILON,
            bool: true,
            float3: Float3::new(9.0, 10.0, 11.0),
            float4: Float4::new(11.0, 9.0, 10.0, 12.0),
            double3: Double3::new(10.0, 11.0, 12.0),
            vec3: Vec3::new(6.0, 7.0, 8.0),
            dvec3: DVec3::new(7.0, 8.0, 9.0),
            vec4: Vec4::new(9.0, 10.0, 11.0, 12.0),
            uvec4: UVec4::new(12, 11, 9, 10),
            quat: Quat::rotation(Vec3::axis_x(), 0.1234),
            mat44: Mat44::rotation_translation(Quat::rotation(Vec3::axis_y(), 0.4567), Vec3::new(13.0, 14.0, 15.0)),
            dmat44: DMat44::rotation_translation(Quat::rotation(Vec3::axis_y(), 0.789), DVec3::new(20.0, 21.0, 22.0)),
            string: "\"test string\"".into(),
        },
        second: TestSerializableBase2 { base2: 0x9876 },
        test_enum: TestEnum::B,
        int_vector: vec![1, 2, 3, 4, 5],
        bool_vector: [true, false, true].into_iter().collect(),
        float_vector: [1.0, 2.0, 3.0],
        array_of_vector: [vec![1.0, 2.0, 3.0], vec![4.0, 5.0], vec![6.0, 7.0, 8.0, 9.0]],
        vector_of_vector: vec![vec![10, 11], vec![12, 13, 14], vec![15, 16, 17, 18]],
        pointer: Arc::downgrade(&test2),
        reference: Some(test2.clone()),
        reference_const: Some(test2),
    }
}
