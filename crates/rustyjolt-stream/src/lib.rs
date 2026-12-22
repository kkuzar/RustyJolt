// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Saving and loading of RustyJolt, with the bytes of C++ on a little-endian machine.
//!
//! **Streams.** `StreamOut` of C++ is `std::io::Write`. [`StreamIn`] is a `std::io::Read` with a [`Factory`]. So the
//! wrappers of `StreamWrapper.h` are not needed; give a file a `BufReader` or `BufWriter`, and call `flush`.
//!
//! **Errors.** C++ goes on with wrong values after an error, and the caller has to look at `IsEOF` and `IsFailed` at
//! the end. Here each function stops and returns the `io::Error`: `UnexpectedEof` is `IsEOF`, `InvalidData` is an error
//! of a C++ `Result` or a value that does not exist, and all others are the `IsFailed` of the stream.
//!
//! **Files can be hostile.** Do not reserve memory for a length from a stream: add the elements one by one, as `Vec` and
//! `String` do here. An enum returns an error for an unknown number. Objects in objects use the stack: [`restore_object`]
//! limits them with [`StreamIn::nested`], and `Shape::sRestoreWithChildren` must do the same. That one must also limit the
//! longest chain of `Arc`s, because a shape can refer to one that was already read, and dropping a long chain uses the
//! stack too.
//!
//! **Values.** [`BinaryState`] is `SaveBinaryState` and `RestoreBinaryState`, also for numbers, vectors and arrays.
//! [`binary_state!`] implements it for the fields of a struct; a base class is a field. Where C++ writes a whole struct
//! or a `Vec3[N]`, the bytes include padding and the W of `Vec3`, so write these by hand.
//!
//! **Classes.** [`rtti!`] gives a type its C++ name, and [`SerializableObject`] is an object of an unknown class. An
//! abstract base class is a trait, `Ref<Base>` is `Arc<dyn Base>`, and [`dynamic_cast`] goes from one to the other.
//! There is no global factory: the caller makes a [`Factory`] and registers the classes. [`save_object`] writes the hash
//! of the class, so `save_binary_state` of a base class must not. [`save_object_reference`] and
//! [`restore_object_reference`] keep shared objects shared.
//!
//! **Shapes** are created by sub type and not by hash, also those of the application (`User1`). For this the PR of `Shape`
//! gives [`Factory`] a second map, from a number to an [`RTTI`], with functions to register and to find; its restore
//! function gets it from [`StreamIn::factory`]. No signature changes.
//!
//! **Vehicles.** `VehicleConstraintSettings::RestoreBinaryState` of C++ cannot restore a new object, because its wheels
//! are null: that PR must return an error or define which wheels it creates.
//!
//! **ObjectStream** (PR-021 and PR-022) adds to this, as its prototype showed with the files in `legacy/Assets`:
//! - `rtti!(T, "T": dyn Base { ..base, "mName": field, "mAlias": field.inner })` lists the attributes. It makes
//!   `RTTI::attributes` (names and types) and `SerializableObject::attributes`, `attributes_mut` (`&mut dyn Attribute`).
//! - The trait `Attribute` has the type, `read` and `write` for the 19 primitives, classes, enums, arrays,
//!   `Option<Arc<T>>` for `Ref<T>`, and `Weak<T>` for `T *`. `RTTI::create` is `None` for an abstract class.
//! - The reader first reads all objects and keeps the numbers of their references. Then it completes each object before
//!   others share it, so no `Arc` needs a lock. A cycle becomes null.
//! - `Ref<T>` is declared as `instance` but stored as a number, as in C++. So a file with an unknown `Ref` attribute
//!   cannot be read, and tests with old files need classes with the attributes of that time.

mod binary_state;
mod linear_curve;
mod rtti;
mod stream_utils;

pub use binary_state::{BinaryState, StreamIn};
pub use linear_curve::{LinearCurve, LinearCurvePoint};
pub use rtti::{Factory, HasRTTI, RTTI, SerializableObject, dynamic_cast};
pub use stream_utils::*;
