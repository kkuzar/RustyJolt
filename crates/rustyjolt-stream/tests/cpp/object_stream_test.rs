// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::test_serializable::*;
use rustyjolt_stream::*;
use std::sync::Arc;

fn compare_objects(input: &TestSerializable, output: &TestSerializable) {
    assert_eq!(input.base, output.base);
    assert_eq!(input.test_enum, output.test_enum);
    assert_eq!(input.int_vector, output.int_vector);
    assert_eq!(input.bool_vector, output.bool_vector);
    assert_eq!(input.float_vector, output.float_vector);
    assert_eq!(input.array_of_vector, output.array_of_vector);
    assert_eq!(input.vector_of_vector, output.vector_of_vector);

    let pointer = output.pointer.upgrade();
    assert_eq!(pointer.as_ref().map(Arc::as_ptr), output.reference.as_ref().map(Arc::as_ptr));
    assert_eq!(pointer.as_ref().map(Arc::as_ptr), output.reference_const.as_ref().map(Arc::as_ptr));
    match (input.pointer.upgrade(), pointer) {
        (None, pointer) => assert!(pointer.is_none()),
        (Some(input), pointer) => {
            let pointer = pointer.expect("the input has a pointer");
            assert!(!Arc::ptr_eq(&input, &pointer));
            compare_objects(&input, &pointer);
            drop(pointer);
            assert_eq!(output.reference.as_ref().map(Arc::strong_count), Some(2));
            assert_eq!(output.reference_const.as_ref().map(Arc::strong_count), Some(2));
        }
    }
    assert_eq!(input.second, output.second);
}

fn load_save(stream_type: EStreamType) -> Arc<TestSerializable> {
    let mut factory = Factory::default();
    assert!(factory.register(TestSerializable::RTTI));
    let test = create_test_object();
    let mut stream = Vec::new();
    write_object(&test, stream_type, &mut stream).unwrap();
    let test_out = read_object(&stream, &factory).unwrap();
    compare_objects(&test, &test_out);
    test_out
}

// CPP: ObjectStreamTest::TestObjectStreamLoadSaveText
#[test]
fn object_stream_load_save_text() {
    let test_out = load_save(EStreamType::Text);

    // A base class is a trait or a member here, so there are no offsets: the cast must give the same object
    let object = || test_out.clone() as Arc<dyn SerializableObject>;
    assert!(Arc::ptr_eq(&dynamic_cast::<TestSerializable>(object()).unwrap(), &test_out));
    assert!(std::ptr::eq(dynamic_cast::<dyn Base>(object()).unwrap().base(), &test_out.base));
    assert!(std::ptr::eq(dynamic_cast::<dyn Base2>(object()).unwrap().base2(), &test_out.second));
}

// CPP: ObjectStreamTest::TestObjectStreamLoadSaveBinary
#[test]
fn object_stream_load_save_binary() {
    load_save(EStreamType::Binary);
}
