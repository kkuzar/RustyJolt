// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{Attribute, AttributeType};
use rustyjolt_core::{HASH_SEED, hash_bytes};
use rustyjolt_math::Color;
use std::any::Any;
use std::collections::BTreeMap;
use std::sync::Arc;

/// Describes a class that can be created from a stream.
#[derive(Clone, Copy, Debug)]
pub struct RTTI {
    /// The name of the class in C++, with its outer class: `LinearCurve::Point`. Files contain it, or its hash.
    pub name: &'static str,
    /// Creates an object with the default values, `None` for an abstract class. C++ calls it `CreateObject`.
    pub create: Option<fn() -> Arc<dyn SerializableObject>>,
    /// The names and types of the attributes, those of the base classes first.
    pub attributes: fn() -> Vec<(&'static str, AttributeType)>,
}

impl RTTI {
    /// The hash of the name.
    pub const fn get_hash(&self) -> u32 {
        hash_name(self.name)
    }
}

const fn hash_name(name: &str) -> u32 {
    let hash = hash_bytes(name.as_bytes(), HASH_SEED);
    (hash ^ (hash >> 32)) as u32
}

/// `JPH_RTTI(T)` of C++ is `T::RTTI`.
pub trait HasRTTI {
    /// The description of this type.
    const RTTI: &'static RTTI;
}

/// An object whose class is only known when the program runs. [`rtti!`](crate::rtti) implements it.
pub trait SerializableObject: Any + Send + Sync {
    /// The description of the class of this object.
    fn get_rtti(&self) -> &'static RTTI;

    /// Stores the object in `target` if that is an `Option<Arc<T>>` for the class or one of its base classes. Use
    /// [`dynamic_cast`].
    fn cast_to(self: Arc<Self>, target: &mut dyn Any);

    /// The same object, also from `dyn Trait` of a base class.
    fn as_object(self: Arc<Self>) -> Arc<dyn SerializableObject>;

    /// The attributes in the order of [`RTTI::attributes`].
    fn attributes(&self) -> Vec<&dyn Attribute>;

    /// The attributes in the order of [`RTTI::attributes`].
    fn attributes_mut(&mut self) -> Vec<&mut dyn Attribute>;
}

/// Casts to a class or to a base class `dyn Trait`. The result is `None` when the object is of another class.
pub fn dynamic_cast<T: ?Sized + 'static>(object: Arc<dyn SerializableObject>) -> Option<Arc<T>> {
    let mut target = None;
    object.cast_to(&mut target);
    target
}

/// The type of a member, for [`rtti!`](crate::rtti).
#[doc(hidden)]
pub fn type_of<S, T: Attribute>(_: fn(&S) -> &T) -> AttributeType {
    T::attribute_type()
}

/// The attributes of a base class, for [`rtti!`](crate::rtti).
#[doc(hidden)]
pub fn attributes_of<S, T: HasRTTI>(_: fn(&S) -> &T) -> Vec<(&'static str, AttributeType)> {
    (T::RTTI.attributes)()
}

/// Makes a type with a `Default` known by its C++ name. Implements [`HasRTTI`] and [`SerializableObject`].
/// ```
/// # use rustyjolt_stream::{SerializableObject, rtti};
/// # use std::sync::Arc;
/// /// An abstract class of C++ is a trait, with a struct for its attributes if it has any.
/// trait Shape: SerializableObject {}
/// #[derive(Default)]
/// struct ShapeBase {
///     user_data: u64,
/// }
/// rtti!(ShapeBase, "Shape" { "mUserData": user_data });
/// rtti!(dyn Shape, "Shape" { ..ShapeBase });
///
/// #[derive(Default)]
/// struct Scaled {
///     base: ShapeBase,
///     inner: Option<Arc<dyn Shape>>,
///     size: Size,
/// }
/// impl Shape for Scaled {}
/// // After `:` all traits that stand for direct and indirect base classes. In the braces first the base classes, then
/// // the attributes with their C++ names, which can also be members of members.
/// rtti!(Scaled, "Scaled": dyn Shape { ..base, "mInner": inner, "mScale": size.scale });
///
/// // Without attributes for ObjectStream
/// #[derive(Default)]
/// struct Size {
///     scale: f32,
/// }
/// rtti!(Size, "Size");
/// ```
#[macro_export]
macro_rules! rtti {
    (dyn $base:path, $name:literal $({ ..$attributes:ty $(,)? })?) => {
        impl $crate::HasRTTI for dyn $base {
            const RTTI: &'static $crate::RTTI = &$crate::RTTI {
                name: $name,
                create: None,
                attributes: || {
                    $(return (<$attributes as $crate::HasRTTI>::RTTI.attributes)();)?
                    #[allow(unreachable_code)]
                    Vec::new()
                },
            };
        }
    };
    ($type:ty, $name:literal $(: $($base:ty),+)? { $(..$parent:ident),+ }) => {
        $crate::rtti!($type, $name $(: $($base),+)? { $(..$parent,)+ });
    };
    ($type:ty, $name:literal $(: $($base:ty),+)? $({
        $(..$parent:ident,)* $($attribute:literal: $($field:ident).+),* $(,)?
    })?) => {
        // The hash of C++ depends on the CPU for other characters
        const _: () = assert!($name.is_ascii());

        impl $crate::HasRTTI for $type {
            const RTTI: &'static $crate::RTTI = &$crate::RTTI {
                name: $name,
                create: Some(|| ::std::sync::Arc::new(<$type>::default())),
                attributes: || {
                    #[allow(unused_mut)]
                    let mut list = Vec::new();
                    $($(list.extend($crate::attributes_of(|s: &$type| &s.$parent));)*
                    list.append(&mut vec![$(($attribute, $crate::type_of(|s: &$type| &s.$($field).+))),*]);)?
                    list
                },
            };
        }

        impl $crate::SerializableObject for $type {
            fn get_rtti(&self) -> &'static $crate::RTTI {
                <$type as $crate::HasRTTI>::RTTI
            }

            fn cast_to(self: ::std::sync::Arc<Self>, target: &mut dyn ::std::any::Any) {
                if let Some(target) = target.downcast_mut::<Option<::std::sync::Arc<Self>>>() {
                    *target = Some(self);
                }
                $($(else if let Some(target) = target.downcast_mut::<Option<::std::sync::Arc<$base>>>() {
                    *target = Some(self);
                })+)?
            }

            fn as_object(self: ::std::sync::Arc<Self>) -> ::std::sync::Arc<dyn $crate::SerializableObject> {
                self
            }

            fn attributes(&self) -> Vec<&dyn $crate::Attribute> {
                #[allow(unused_mut)]
                let mut list: Vec<&dyn $crate::Attribute> = Vec::new();
                $($(list.extend($crate::SerializableObject::attributes(&self.$parent));)*
                list.append(&mut vec![$(&self.$($field).+),*]);)?
                list
            }

            fn attributes_mut(&mut self) -> Vec<&mut dyn $crate::Attribute> {
                #[allow(unused_mut)]
                let mut list: Vec<&mut dyn $crate::Attribute> = Vec::new();
                $($(list.extend($crate::SerializableObject::attributes_mut(&mut self.$parent));)*
                list.append(&mut vec![$(&mut self.$($field).+),*]);)?
                list
            }
        }
    };
}

// The other classes of `TypeDeclarations.cpp` are registered where they are defined
rtti!(Color, "Color" { "r": r, "g": g, "b": b, "a": a });

/// The classes that can be created from a stream. In C++ there is one for the whole program.
#[derive(Clone, Debug, Default)]
pub struct Factory {
    classes: BTreeMap<u32, &'static RTTI>,
    sub_types: BTreeMap<u8, &'static RTTI>,
}

impl Factory {
    /// A factory without classes.
    pub const fn new() -> Self {
        Self { classes: BTreeMap::new(), sub_types: BTreeMap::new() }
    }

    /// Adds a class and those of its attributes; nothing changes when its name is already known. Returns false when
    /// another class has the same hash. C++ also adds the base classes: here add them if files have objects of them.
    #[must_use]
    pub fn register(&mut self, rtti: &'static RTTI) -> bool {
        if let Some(known) = self.find_hash(rtti.get_hash()) {
            // A `dyn Base` can be known before the class of the same name that can be created
            if known.name != rtti.name || known.create.is_some() || rtti.create.is_none() {
                return known.name == rtti.name;
            }
        }
        self.classes.insert(rtti.get_hash(), rtti);
        (rtti.attributes)().iter().filter_map(|(_, attribute)| attribute.class).all(|class| self.register(class))
    }

    /// Finds a class by its name.
    pub fn find(&self, name: &str) -> Option<&'static RTTI> {
        self.find_hash(hash_name(name)).filter(|rtti| rtti.name == name)
    }

    /// Finds a class by the hash of its name. C++ calls it `Find`.
    pub fn find_hash(&self, hash: u32) -> Option<&'static RTTI> {
        self.classes.get(&hash).copied()
    }

    /// Adds the class of the shapes of the application with this `EShapeSubType`. Returns false, and changes nothing,
    /// when the number has another class. C++: `ShapeFunctions::mConstruct`.
    #[must_use]
    pub fn register_sub_type(&mut self, sub_type: u8, rtti: &'static RTTI) -> bool {
        self.sub_types.entry(sub_type).or_insert(rtti).name == rtti.name
    }

    /// Finds the class of a shape of the application. C++: `ShapeFunctions::sGet`.
    pub fn find_sub_type(&self, sub_type: u8) -> Option<&'static RTTI> {
        self.sub_types.get(&sub_type).copied()
    }
}
