// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use rustyjolt_core::{HASH_SEED, hash_bytes};
use std::any::Any;
use std::collections::BTreeMap;
use std::sync::Arc;

/// Describes a class that can be created from a stream.
#[derive(Debug)]
pub struct RTTI {
    /// The name of the class in C++, with its outer class: `LinearCurve::Point`. Files contain it, or its hash.
    pub name: &'static str,
    /// Creates an object with the default values. C++ calls it `CreateObject`.
    pub create: fn() -> Arc<dyn SerializableObject>,
}

impl RTTI {
    /// The hash of the name.
    pub const fn get_hash(&self) -> u32 {
        let hash = hash_bytes(self.name.as_bytes(), HASH_SEED);
        (hash ^ (hash >> 32)) as u32
    }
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
}

/// Casts to a class or to a base class `dyn Trait`. The result is `None` when the object is of another class.
pub fn dynamic_cast<T: ?Sized + 'static>(object: Arc<dyn SerializableObject>) -> Option<Arc<T>> {
    let mut target = None;
    object.cast_to(&mut target);
    target
}

/// Makes a type with a `Default` known by its C++ name: `rtti!(Type, "Name")`, or `rtti!(Type, "Name": dyn Base)` with
/// all traits that stand for its direct and indirect base classes. Implements [`HasRTTI`] and [`SerializableObject`].
#[macro_export]
macro_rules! rtti {
    ($type:ty, $name:literal $(: $($base:ty),+)?) => {
        // The hash of C++ depends on the CPU for other characters
        const _: () = assert!($name.is_ascii());

        impl $crate::HasRTTI for $type {
            const RTTI: &'static $crate::RTTI =
                &$crate::RTTI { name: $name, create: || ::std::sync::Arc::new(<$type>::default()) };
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
        }
    };
}

/// The classes that can be created from a stream. In C++ there is one for the whole program.
#[derive(Clone, Debug, Default)]
pub struct Factory(BTreeMap<u32, &'static RTTI>);

impl Factory {
    /// A factory without classes.
    pub const fn new() -> Self {
        Self(BTreeMap::new())
    }

    /// Adds a class; nothing changes when its name is already known. Returns false when another class has the same
    /// hash.
    #[must_use]
    pub fn register(&mut self, rtti: &'static RTTI) -> bool {
        self.0.entry(rtti.get_hash()).or_insert(rtti).name == rtti.name
    }

    /// Finds a class by the hash of its name. C++ calls it `Find`.
    pub fn find_hash(&self, hash: u32) -> Option<&'static RTTI> {
        self.0.get(&hash).copied()
    }
}
