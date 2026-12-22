// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `StreamUtils.h`: objects of a class that is only known when the program runs, and references to shared objects.

use crate::binary_state::{invalid, restore_length, save_length};
use crate::{BinaryState, SerializableObject, StreamIn, dynamic_cast};
use std::collections::BTreeMap;
use std::io::{Result, Write};
use std::sync::Arc;

/// The numbers of the objects that were saved, by address. The map holds the objects, so that no other object gets the
/// address.
pub type ObjectToIDMap<T> = BTreeMap<*const (), (u32, Arc<T>)>;

/// The objects that were restored, by number.
pub type IDToObjectMap<T> = Vec<Arc<T>>;

/// The number of a null reference.
const NULL: u32 = !0;

/// Saves the hash of the class and then the object. In C++ `SaveBinaryState` of the base class writes the hash.
pub fn save_object(object: &(impl SerializableObject + BinaryState + ?Sized), stream: &mut dyn Write) -> Result<()> {
    object.get_rtti().get_hash().save_binary_state(stream)?;
    object.save_binary_state(stream)
}

/// Restores an object of [`save_object`]. C++ also calls it `sRestoreFromBinaryState`. It is an error when the class
/// is not in the factory or cannot be cast to `T`; C++ does not examine the second.
pub fn restore_object<T: BinaryState + ?Sized + 'static>(stream: &mut StreamIn) -> Result<Arc<T>> {
    let mut hash = 0;
    hash.restore_binary_state(stream)?;
    let rtti = stream.factory().find_hash(hash).ok_or_else(|| invalid("Failed to create instance of type"))?;
    let create = rtti.create.ok_or_else(|| invalid("Abstract class"))?;
    let mut object = dynamic_cast::<T>(create()).ok_or_else(|| invalid("Object is of another type"))?;
    let new = Arc::get_mut(&mut object).expect("a new object is not shared");
    stream.nested(|stream| new.restore_binary_state(stream))?;
    Ok(object)
}

/// Saves the number of an object, and the first time also the object. Without a map it saves a null reference.
pub fn save_object_reference<T: SerializableObject + BinaryState + ?Sized>(
    object: Option<&Arc<T>>,
    map: Option<&mut ObjectToIDMap<T>>,
    stream: &mut dyn Write,
) -> Result<()> {
    let (Some(object), Some(map)) = (object, map) else {
        return NULL.save_binary_state(stream);
    };
    let new_id = map.len() as u32;
    let id = map.entry(Arc::as_ptr(object).cast()).or_insert_with(|| (new_id, object.clone())).0;
    id.save_binary_state(stream)?;
    if id == new_id { save_object(&**object, stream) } else { Ok(()) }
}

/// Restores a reference of [`save_object_reference`].
pub fn restore_object_reference<T: BinaryState + ?Sized + 'static>(
    map: &mut IDToObjectMap<T>,
    stream: &mut StreamIn,
) -> Result<Option<Arc<T>>> {
    let mut id = NULL;
    id.restore_binary_state(stream)?;
    if id == NULL {
        return Ok(None);
    }
    if id as usize == map.len() {
        map.push(restore_object(stream)?);
    }
    map.get(id as usize).cloned().map(Some).ok_or_else(|| invalid("Object number out of order"))
}

/// Saves an array of references.
pub fn save_object_array<T: SerializableObject + BinaryState + ?Sized>(
    objects: &[Option<Arc<T>>],
    mut map: Option<&mut ObjectToIDMap<T>>,
    stream: &mut dyn Write,
) -> Result<()> {
    save_length(objects.len(), stream)?;
    objects.iter().try_for_each(|object| save_object_reference(object.as_ref(), map.as_deref_mut(), stream))
}

/// Restores an array of references.
pub fn restore_object_array<T: BinaryState + ?Sized + 'static>(
    map: &mut IDToObjectMap<T>,
    stream: &mut StreamIn,
) -> Result<Vec<Option<Arc<T>>>> {
    // Without `with_capacity`: the length can be wrong
    (0..restore_length(0, stream)?).map(|_| restore_object_reference(map, stream)).collect()
}
