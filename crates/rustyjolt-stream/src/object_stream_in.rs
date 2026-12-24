// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `ObjectStreamIn`, `ObjectStreamBinaryIn` and `ObjectStreamTextIn`.

use crate::binary_state::invalid;
use crate::object_stream_out::{MAX_NAME_LENGTH, STRING_ID};
use crate::{Attribute, BinaryState, EOSDataType, Factory, RTTI, SerializableObject, StreamIn, dynamic_cast};
use rustyjolt_math::{DVec3, Vec3};
use std::any::Any;
use std::borrow::Cow;
use std::collections::BTreeMap;
use std::io::{Error, ErrorKind, Result};
use std::rc::Rc;
use std::sync::Arc;

/// A class as the file declares it.
struct ClassDescription<'a> {
    name: &'a [u8],
    /// `None` when the factory does not have the class.
    rtti: Option<&'static RTTI>,
    attributes: Vec<AttributeDescription<'a>>,
}

struct AttributeDescription<'a> {
    array_depth: u32,
    data_type: EOSDataType,
    class_name: &'a [u8],
    /// The attribute of our class with this name and a type that can be read.
    index: Option<usize>,
    /// `Vec3` in the file and `DVec3` in our class, or the other way round.
    convert: bool,
    is_reference: bool,
}

enum Object<'a> {
    /// With the data from its attributes on.
    Unread(Rc<ClassDescription<'a>>, fn() -> Arc<dyn SerializableObject>, &'a [u8]),
    /// A reference to it is part of a cycle. Also for objects that do not exist.
    Busy,
    /// With the depth of the objects and instances in it.
    Read(Arc<dyn SerializableObject>, u32),
}

/// Deeper arrays of arrays are an error: each level of an array that is skipped uses the stack.
pub(crate) const MAX_ARRAY_DEPTH: u32 = 8;

/// What a file of this length can ask for without data of its own.
pub(crate) fn budget(length: usize) -> usize {
    length.saturating_add(1 << 20).saturating_mul(64)
}

/// The cost of an instance without data.
pub(crate) const EMPTY_COST: usize = 64;

/// The state of [`read_object`], for [`Attribute::read`].
pub struct ObjectStreamIn<'a> {
    is_text: bool,
    /// What was not read yet.
    data: &'a [u8],
    factory: &'a Factory,
    /// The strings of a binary file, which later ones refer to.
    strings: Vec<&'a [u8]>,
    /// False when the objects are read, because `strings` is then complete.
    scanning: bool,
    classes: BTreeMap<&'a [u8], Rc<ClassDescription<'a>>>,
    objects: BTreeMap<u32, Object<'a>>,
    /// The number of objects and instances around the current position.
    depth: u32,
    /// The same for what was read at this level.
    height: u32,
    /// Limits what the file can ask for without data of its own.
    budget: usize,
    /// Data of a class that the factory does not have is an error.
    complete: bool,
}

/// Reads a text or binary file: its first object, with all objects that it refers to. In C++
/// `ObjectStreamIn::sReadObject`.
///
/// As in C++, objects of unknown classes and unknown attributes are skipped, attributes that the file does not have keep
/// their default value, and `Vec3` becomes `DVec3` or the other way round. An unknown attribute of the type `Ref` is
/// always an error, because the file does not tell that it is one.
///
/// C++ returns what it has when it cannot go on; here a file with an error gives no object. This includes bytes after the
/// last object, which C++ ignores when they are not a type. It is also an error when:
/// - more than [`StreamIn::MAX_DEPTH`] objects and instances are in each other, or a chain of references is longer.
///   Reading and dropping them uses the stack;
/// - an array is in more than 7 other arrays;
/// - a name of a class or attribute has more than 255 bytes;
/// - the binary file repeats too much. An earlier string costs 4 bytes in the file, and an object without attributes
///   nothing. The strings with 1 per byte and these objects with 64 may be 64 times the size of the file plus 64 MiB.
///
/// [`write_object`](crate::write_object) gives an error instead of such a file.
///
/// So the time is at most proportional to the size of the file, and so is the memory, plus these 64 MiB and with a factor for the size of the
/// classes: an array element with one `uint8` in the file can be a large struct. A cycle of references, which only C++
/// can have, becomes null at the reference that closes it, also when that is a `Weak`.
pub fn read_object<T: ?Sized + 'static>(data: &[u8], factory: &Factory) -> Result<Arc<T>> {
    read(data, factory, false)
}

/// As [`read_object`], but an object or instance of a class that the factory does not have is an error with the name of
/// the class, instead of being left out. A class that the file only declares is not an error.
pub fn read_object_complete<T: ?Sized + 'static>(data: &[u8], factory: &Factory) -> Result<Arc<T>> {
    read(data, factory, true)
}

fn read<T: ?Sized + 'static>(data: &[u8], factory: &Factory, complete: bool) -> Result<Arc<T>> {
    let (is_text, start) = match data.split_at_checked(8) {
        Some((b"TOS 1.00", start)) => (true, start),
        Some((b"BOS 1.00", start)) => (false, start),
        _ => return Err(invalid("Not an object stream of version 1.00")),
    };
    let mut stream = ObjectStreamIn {
        is_text,
        data: start,
        factory,
        strings: Vec::new(),
        scanning: true,
        classes: BTreeMap::new(),
        objects: BTreeMap::new(),
        depth: 0,
        height: 0,
        budget: budget(data.len()),
        complete,
    };
    // First find all objects. Then each can be read when the first reference to it is read, so that it is complete
    // before others share it
    let mut main = None;
    loop {
        if is_text {
            stream.skip_space();
        }
        if stream.data.is_empty() {
            break;
        }
        match stream.data_type()? {
            EOSDataType::Declare => stream.read_rtti()?,
            EOSDataType::Object => main = main.or(stream.find_object()?),
            _ => return Err(invalid("Out of place token")),
        }
    }
    stream.scanning = false;
    let object = main.map_or(Ok(None), |id| stream.object(id))?;
    dynamic_cast(object.ok_or_else(|| invalid("No object"))?).ok_or_else(|| invalid("Main object of different type"))
}

impl<'a> ObjectStreamIn<'a> {
    fn read_rtti(&mut self) -> Result<()> {
        let name = self.name()?;
        let rtti = std::str::from_utf8(name).ok().and_then(|name| self.factory.find(name));
        let known = rtti.map_or_else(Vec::new, |rtti| (rtti.attributes)());
        let mut attributes = Vec::new();
        for _ in 0..self.count()? {
            let name = self.name()?;
            let (mut array_depth, mut data_type) = (0, self.data_type()?);
            while data_type == EOSDataType::Array {
                array_depth += 1;
                if array_depth > MAX_ARRAY_DEPTH {
                    return Err(invalid("Too many arrays in arrays"));
                }
                data_type = self.data_type()?;
            }
            let is_class = matches!(data_type, EOSDataType::Instance | EOSDataType::Pointer);
            let class_name = if is_class { self.name()? } else { b"" };
            let mut attribute = AttributeDescription {
                array_depth,
                data_type,
                class_name,
                index: None,
                convert: false,
                is_reference: false,
            };
            if let Some(index) = known.iter().position(|(n, _)| n.as_bytes() == name) {
                use EOSDataType::{DVec3, Vec3};
                let t = known[index].1;
                let types = (data_type, t.data_type);
                attribute.convert =
                    (array_depth, t.array_depth) == (0, 0) && (types == (Vec3, DVec3) || types == (DVec3, Vec3));
                let equal = (array_depth, data_type) == (t.array_depth, t.data_type)
                    && t.class.map_or("", |class| class.name).as_bytes() == class_name;
                if equal || attribute.convert {
                    attribute.index = Some(index);
                    attribute.is_reference = t.is_reference;
                }
            }
            attributes.push(attribute);
        }
        match self.classes.insert(name, Rc::new(ClassDescription { name, rtti, attributes })) {
            Some(_) => Err(invalid("Class declared twice")),
            None => Ok(()),
        }
    }

    fn class(&self, name: &[u8]) -> Result<Rc<ClassDescription<'a>>> {
        self.classes.get(name).cloned().ok_or_else(|| invalid("Class without a declaration"))
    }

    /// Skips an object. Returns its number when it can be created.
    fn find_object(&mut self) -> Result<Option<u32>> {
        let name = self.name()?;
        let class = self.class(name)?;
        let id = self.identifier()?;
        let data = self.data;
        self.read_class_data(&class, None)?;
        let Some(create) = class.rtti.and_then(|rtti| rtti.create).filter(|_| id != 0) else {
            return Ok(None);
        };
        self.objects.entry(id).or_insert(Object::Unread(class, create, data));
        Ok(Some(id))
    }

    pub(crate) fn read_reference(&mut self) -> Result<Option<Arc<dyn SerializableObject>>> {
        let id = self.identifier()?;
        self.object(id)
    }

    /// The object with this number, complete.
    fn object(&mut self, id: u32) -> Result<Option<Arc<dyn SerializableObject>>> {
        let (object, height) = match self.objects.insert(id, Object::Busy) {
            Some(Object::Unread(class, create, data)) => {
                let outer = (self.data, self.height);
                (self.data, self.height) = (data, 0);
                let mut object = create();
                self.read_class_data(&class, Arc::get_mut(&mut object))?;
                let height = self.height;
                (self.data, self.height) = outer;
                (object, height)
            }
            Some(Object::Read(object, height)) => (object, height),
            Some(Object::Busy) | None => return Ok(None),
        };
        if self.depth + height > StreamIn::MAX_DEPTH {
            return Err(invalid("Too many objects in objects"));
        }
        self.height = self.height.max(height);
        self.objects.insert(id, Object::Read(object.clone(), height));
        Ok(Some(object))
    }

    pub(crate) fn read_instance(&mut self, name: &str, instance: &mut dyn SerializableObject) -> Result<()> {
        let class = self.class(name.as_bytes())?;
        self.read_class_data(&class, Some(instance))
    }

    /// Reads the attributes into `instance`, or skips them.
    fn read_class_data(
        &mut self,
        class: &ClassDescription,
        instance: Option<&mut dyn SerializableObject>,
    ) -> Result<()> {
        if self.complete && class.rtti.is_none() {
            let message = format!("Class {} is not in the factory", String::from_utf8_lossy(class.name));
            return Err(Error::new(ErrorKind::InvalidData, message));
        }
        let mut attributes = instance.map_or_else(Vec::new, |instance| instance.attributes_mut());
        let length = self.data.len();
        self.nested(|stream| {
            class.attributes.iter().try_for_each(|d| match d.index.and_then(|index| attributes.get_mut(index)) {
                Some(attribute) if d.convert => stream.convert(*attribute),
                Some(attribute) => attribute.read(stream),
                None => stream.skip(d, d.array_depth),
            })
        })?;
        // Without this, 100 classes that each contain the next one twice are 2^100 instances
        if self.data.len() == length { self.charge(EMPTY_COST) } else { Ok(()) }
    }

    fn convert(&mut self, attribute: &mut dyn Any) -> Result<()> {
        if let Some(attribute) = attribute.downcast_mut::<DVec3>() {
            let mut value = Vec3::zero();
            value.read(self)?;
            *attribute = value.into();
        } else if let Some(attribute) = attribute.downcast_mut::<Vec3>() {
            let mut value = DVec3::zero();
            value.read(self)?;
            *attribute = value.into();
        }
        Ok(())
    }

    /// C++ reads all lengths of an array of arrays first, but each inner array has its own length.
    fn skip(&mut self, d: &AttributeDescription, array_depth: u32) -> Result<()> {
        if array_depth > 0 {
            return (0..self.count()?).try_for_each(|_| self.skip(d, array_depth - 1));
        }
        match d.data_type {
            EOSDataType::Pointer => self.identifier().map(drop),
            EOSDataType::Instance if d.is_reference => self.identifier().map(drop),
            EOSDataType::Instance => {
                let class = self.class(d.class_name)?;
                self.read_class_data(&class, None)
            }
            EOSDataType::String => self.string().map(drop),
            data_type => {
                let (bytes, words) = data_type.size()?;
                if self.is_text {
                    (0..words).try_for_each(|_| self.word().map(drop))
                } else {
                    self.take(bytes).map(drop)
                }
            }
        }
    }

    fn nested(&mut self, read: impl FnOnce(&mut Self) -> Result<()>) -> Result<()> {
        if self.depth == StreamIn::MAX_DEPTH {
            return Err(invalid("Too many objects in objects"));
        }
        let outer = std::mem::take(&mut self.height);
        self.depth += 1;
        read(self)?;
        self.depth -= 1;
        self.height = outer.max(self.height + 1);
        Ok(())
    }

    pub(crate) fn charge(&mut self, cost: usize) -> Result<()> {
        self.budget = self.budget.checked_sub(cost).ok_or_else(|| invalid("The file repeats too much"))?;
        Ok(())
    }

    pub(crate) fn is_text(&self) -> bool {
        self.is_text
    }

    pub(crate) fn binary(&mut self, value: &mut impl BinaryState) -> Result<()> {
        value.restore_binary_state(&mut StreamIn::without_factory(&mut self.data))
    }

    fn take(&mut self, length: usize) -> Result<&'a [u8]> {
        let (bytes, rest) = self.data.split_at_checked(length).ok_or(ErrorKind::UnexpectedEof)?;
        self.data = rest;
        Ok(bytes)
    }

    fn skip_space(&mut self) {
        let length = self.data.iter().position(|c| !is_space(c)).unwrap_or(self.data.len());
        self.data = &self.data[length..];
    }

    pub(crate) fn word(&mut self) -> Result<&'a [u8]> {
        self.skip_space();
        let length = self.data.iter().position(is_space).unwrap_or(self.data.len());
        if length == 0 { Err(ErrorKind::UnexpectedEof.into()) } else { self.take(length) }
    }

    fn data_type(&mut self) -> Result<EOSDataType> {
        let found = if self.is_text {
            let word = self.word()?;
            EOSDataType::ALL.iter().find(|(name, _)| name.as_bytes().eq_ignore_ascii_case(word))
        } else {
            let number = self.count()?;
            EOSDataType::ALL.iter().find(|(_, t)| *t as u32 == number)
        };
        found.map(|(_, t)| *t).ok_or_else(|| invalid("Unknown data type"))
    }

    fn name(&mut self) -> Result<&'a [u8]> {
        let name = if self.is_text { self.word()? } else { self.binary_string()? };
        if name.len() > MAX_NAME_LENGTH { Err(invalid("The name is too long")) } else { Ok(name) }
    }

    fn identifier(&mut self) -> Result<u32> {
        if !self.is_text {
            return self.count();
        }
        let word = std::str::from_utf8(self.word()?).ok();
        word.and_then(|w| u32::from_str_radix(w, 16).ok()).ok_or_else(|| invalid("Not the number of an object"))
    }

    pub(crate) fn count(&mut self) -> Result<u32> {
        let mut count = 0;
        Attribute::read(&mut count, self)?;
        Ok(count)
    }

    pub(crate) fn string(&mut self) -> Result<Cow<'a, [u8]>> {
        if self.is_text { self.quoted_string().map(Cow::Owned) } else { self.binary_string().map(Cow::Borrowed) }
    }

    fn binary_string(&mut self) -> Result<&'a [u8]> {
        let length = self.count()?;
        if length & STRING_ID != 0 {
            let string = self.strings.get((length & !STRING_ID) as usize);
            return string.copied().ok_or_else(|| invalid("Unknown string"));
        }
        let string = self.take(length as usize)?;
        if self.scanning && !string.is_empty() {
            self.strings.push(string);
        }
        Ok(string)
    }

    fn quoted_string(&mut self) -> Result<Vec<u8>> {
        self.skip_space();
        if self.take(1)? != b"\"" {
            return Err(invalid("Not a string"));
        }
        let (mut string, mut escaped) = (Vec::new(), false);
        loop {
            let c = self.take(1)?[0];
            match (c, escaped) {
                (b'\n' | b'\t', _) => continue,
                (b'\\', false) => {
                    escaped = true;
                    continue;
                }
                (b'"', false) => return Ok(string),
                (b'n', true) => string.push(b'\n'),
                (b't', true) => string.push(b'\t'),
                (b'\\' | b'"', true) | (_, false) => string.push(c),
                (_, true) => {} // C++ drops it too
            }
            escaped = false;
        }
    }
}

/// `isspace` of C.
fn is_space(c: &u8) -> bool {
    matches!(c, b' ' | b'\t'..=b'\r')
}
