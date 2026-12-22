// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! What [`rtti!`](crate::rtti) needs to know about each member of a class: `SerializableAttribute` and the overloads of
//! `OSIsType`, `OSReadData`, `OSWriteData` and `OSWriteDataType`.

use crate::binary_state::invalid;
use crate::{EOSDataType, HasRTTI, ObjectStreamIn, ObjectStreamOut, RTTI, SerializableObject, dynamic_cast};
use rustyjolt_core::StaticArray;
use std::any::Any;
use std::io::Result;
use std::sync::{Arc, Weak};

/// The type of an attribute.
#[derive(Clone, Copy, Debug)]
pub struct AttributeType {
    /// 2 for an array of arrays.
    pub array_depth: u32,
    /// The type of the elements, or of the attribute itself.
    pub data_type: EOSDataType,
    /// The class of an `Instance` or `Pointer`.
    pub class: Option<&'static RTTI>,
    /// The data is the number of an object. A file does not tell this: it declares `Ref<T>` as `Instance`.
    pub is_reference: bool,
}

/// A type that a member of a class can have.
pub trait Attribute: Any {
    /// The type that a file declares.
    fn attribute_type() -> AttributeType
    where
        Self: Sized;

    /// Writes the value.
    fn write(&self, stream: &mut ObjectStreamOut) -> Result<()>;

    /// Replaces the value by the next one of the stream.
    fn read(&mut self, stream: &mut ObjectStreamIn) -> Result<()>;
}

/// A class that is stored by value.
impl<T: SerializableObject + HasRTTI> Attribute for T {
    fn attribute_type() -> AttributeType {
        AttributeType { array_depth: 0, data_type: EOSDataType::Instance, class: Some(T::RTTI), is_reference: false }
    }

    fn write(&self, stream: &mut ObjectStreamOut) -> Result<()> {
        stream.write_class_data(self)
    }

    fn read(&mut self, stream: &mut ObjectStreamIn) -> Result<()> {
        stream.read_instance(T::RTTI.name, self)
    }
}

/// `Ref<T>` and `RefConst<T>`. It becomes null when the object does not exist or is of another class.
impl<T: SerializableObject + HasRTTI + ?Sized> Attribute for Option<Arc<T>> {
    fn attribute_type() -> AttributeType {
        AttributeType { array_depth: 0, data_type: EOSDataType::Instance, class: Some(T::RTTI), is_reference: true }
    }

    fn write(&self, stream: &mut ObjectStreamOut) -> Result<()> {
        stream.write_reference(self.clone().map(T::as_object))
    }

    fn read(&mut self, stream: &mut ObjectStreamIn) -> Result<()> {
        *self = stream.read_reference()?.and_then(dynamic_cast);
        Ok(())
    }
}

/// `T *`, which does not own the object: something else in the file must refer to it too.
impl<T: SerializableObject + HasRTTI> Attribute for Weak<T> {
    fn attribute_type() -> AttributeType {
        AttributeType { data_type: EOSDataType::Pointer, ..Option::<Arc<T>>::attribute_type() }
    }

    fn write(&self, stream: &mut ObjectStreamOut) -> Result<()> {
        self.upgrade().write(stream)
    }

    fn read(&mut self, stream: &mut ObjectStreamIn) -> Result<()> {
        let mut object: Option<Arc<T>> = None;
        object.read(stream)?;
        *self = object.as_ref().map_or_else(Weak::new, Arc::downgrade);
        Ok(())
    }
}

macro_rules! array {
    ([$($generic:tt)*] $type:ty, $self:ident, $length:ident, $stream:ident => $read:block) => {
        impl<T: Attribute + Default, $($generic)*> Attribute for $type {
            fn attribute_type() -> AttributeType {
                let element = T::attribute_type();
                AttributeType { array_depth: element.array_depth + 1, ..element }
            }

            fn write(&self, stream: &mut ObjectStreamOut) -> Result<()> {
                stream.write_array(self)
            }

            fn read(&mut $self, $stream: &mut ObjectStreamIn) -> Result<()> {
                let $length = $stream.count()? as usize;
                $read
                Ok(())
            }
        }
    };
}

array!([] Vec<T>, self, length, stream => {
    // Without `reserve`: the length can be wrong
    self.clear();
    for _ in 0..length {
        let mut element = T::default();
        element.read(stream)?;
        self.push(element);
    }
});
array!([const N: usize] StaticArray<T, N>, self, length, stream => {
    if length > N {
        return Err(invalid("Too many elements"));
    }
    self.clear();
    self.resize(length);
    self.iter_mut().try_for_each(|element| element.read(stream))?;
});
array!([const N: usize] [T; N], self, length, stream => {
    if length != N {
        return Err(invalid("Another number of elements"));
    }
    self.iter_mut().try_for_each(|element| element.read(stream))?;
});

/// Makes an enum an [`Attribute`], stored as `uint32`. C++ calls it `JPH_ADD_ENUM_ATTRIBUTE`.
///
/// `enum_attribute!(EMotionType { Static, Kinematic, Dynamic })` is for an `enum`; another number in a file is an error.
/// `enum_attribute!(EAllowedDOFs(u8))` is for bit flags, a `struct EAllowedDOFs(u8)` with any unsigned integer of at
/// most 32 bits; only a number that does not fit is an error. Also numbers that C++ adds as an enum, such as
/// `ObjectLayer`, need this form, so they must be a struct and not a type alias.
#[macro_export]
macro_rules! enum_attribute {
    ($type:ident { $($value:ident),+ $(,)? }) => {
        $crate::enum_attribute!(@ $type, self => *self as u32, value =>
            [$($type::$value),+].into_iter().find(|v| *v as u32 == value));
    };
    ($type:ident($bits:ty)) => {
        $crate::enum_attribute!(@ $type, self => self.0.into(), value => <$bits>::try_from(value).ok().map($type));
    };
    (@ $type:ident, $self:ident => $to:expr, $value:ident => $from:expr) => {
        impl $crate::Attribute for $type {
            fn attribute_type() -> $crate::AttributeType {
                <u32 as $crate::Attribute>::attribute_type()
            }

            fn write(&$self, stream: &mut $crate::ObjectStreamOut) -> ::std::io::Result<()> {
                let value: u32 = $to;
                $crate::Attribute::write(&value, stream)
            }

            fn read(&mut self, stream: &mut $crate::ObjectStreamIn) -> ::std::io::Result<()> {
                let mut $value = 0_u32;
                $crate::Attribute::read(&mut $value, stream)?;
                *self = $from.ok_or(::std::io::ErrorKind::InvalidData)?;
                Ok(())
            }
        }
    };
}
