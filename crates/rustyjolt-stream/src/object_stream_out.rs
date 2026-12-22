// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `ObjectStreamOut`, `ObjectStreamBinaryOut` and `ObjectStreamTextOut`.

use crate::binary_state::{invalid, save_length};
use crate::object_stream_in::{EMPTY_COST, MAX_ARRAY_DEPTH, budget};
use crate::{Attribute, AttributeType, BinaryState, EOSDataType, RTTI, SerializableObject, StreamIn};
use std::collections::{BTreeMap, BTreeSet, VecDeque};
use std::io::{Result, Write};
use std::sync::Arc;

/// The two forms of a file.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[allow(missing_docs)]
pub enum EStreamType {
    Text,
    Binary,
}

/// Longer names of classes and attributes are an error.
pub(crate) const MAX_NAME_LENGTH: usize = 255;

/// The state of [`write_object`], for [`Attribute::write`].
pub struct ObjectStreamOut<'a> {
    stream: Counter<'a>,
    stream_type: EStreamType,
    indentation: usize,
    strings: BTreeMap<String, u32>,
    ids: BTreeMap<*const (), u32>,
    /// All objects but the first. They stay here, so that no other object gets the address of one.
    objects: Vec<Arc<dyn SerializableObject>>,
    known_classes: BTreeSet<&'static str>,
    classes: VecDeque<&'static RTTI>,
    /// What the file asks of the reader, see `budget`.
    cost: usize,
    /// The number of instances around the current position, with the object itself.
    depth: u32,
    /// Per object, for `height`.
    links: Vec<Links>,
}

struct Counter<'a> {
    stream: &'a mut dyn Write,
    length: usize,
}

impl Write for Counter<'_> {
    fn write(&mut self, bytes: &[u8]) -> Result<usize> {
        let length = self.stream.write(bytes)?;
        self.length += length;
        Ok(length)
    }

    fn flush(&mut self) -> Result<()> {
        self.stream.flush()
    }
}

enum Links {
    /// The largest depth in the object, and the depth and number of each reference.
    New(u32, Vec<(u32, u32)>),
    Busy,
    /// The depth with all objects that it refers to.
    Height(u32),
}

/// Writes an object and all objects that it refers to, with their classes. In C++ `ObjectStreamOut::sWriteObject`.
///
/// It is an error when the file is over a limit of [`read_object`](crate::read_object). The stream then has an unusable
/// part of the file.
pub fn write_object(object: &dyn SerializableObject, stream_type: EStreamType, stream: &mut dyn Write) -> Result<()> {
    let mut out = ObjectStreamOut {
        stream: Counter { stream, length: 0 },
        stream_type,
        indentation: 0,
        strings: BTreeMap::new(),
        ids: BTreeMap::from([((&raw const *object).cast(), 1)]),
        objects: Vec::new(),
        known_classes: BTreeSet::new(),
        classes: VecDeque::new(),
        cost: 0,
        depth: 0,
        links: Vec::new(),
    };
    out.text(if stream_type == EStreamType::Text { "TOS 1.00" } else { "BOS 1.00" })?;
    out.write_object(object, 1)?;
    let mut next = 0;
    while let Some(object) = out.objects.get(next).cloned() {
        next += 1;
        out.write_object(&*object, next as u32 + 1)?;
    }
    if out.cost > budget(out.stream.length) {
        return Err(invalid("The file repeats too much"));
    }
    height(&mut out.links, 1, 0).map(drop)
}

/// Goes through the references in the order of the reader, with the same result for its limit.
fn height(links: &mut [Links], id: u32, depth: u32) -> Result<u32> {
    let too_deep = || Err(invalid("Too many objects in objects"));
    if depth > StreamIn::MAX_DEPTH {
        return too_deep(); // Before the stack is full
    }
    let index = id as usize - 1;
    let height = match std::mem::replace(&mut links[index], Links::Busy) {
        Links::New(mut own, references) => {
            for (at, id) in references {
                own = own.max(at + height(links, id, depth + at)?);
            }
            own
        }
        Links::Height(height) => height,
        Links::Busy => return Ok(0), // The reader makes it null
    };
    if depth + height > StreamIn::MAX_DEPTH {
        return too_deep();
    }
    links[index] = Links::Height(height);
    Ok(height)
}

impl ObjectStreamOut<'_> {
    fn write_object(&mut self, object: &dyn SerializableObject, id: u32) -> Result<()> {
        self.queue(object.get_rtti());
        while let Some(rtti) = self.classes.pop_front() {
            self.write_rtti(rtti)?;
        }
        self.hint_next_item()?;
        self.hint_next_item()?;
        self.data_type(EOSDataType::Object)?;
        self.name(object.get_rtti().name)?;
        self.identifier(id)?;
        self.links.push(Links::New(0, Vec::new()));
        self.write_class_data(object)
    }

    fn write_rtti(&mut self, rtti: &'static RTTI) -> Result<()> {
        self.hint_next_item()?;
        self.hint_next_item()?;
        self.data_type(EOSDataType::Declare)?;
        self.name(rtti.name)?;
        let attributes = (rtti.attributes)();
        self.count(attributes.len())?;
        self.indentation += 1;
        for (name, AttributeType { array_depth, data_type, class, .. }) in attributes {
            if array_depth > MAX_ARRAY_DEPTH {
                return Err(invalid("Too many arrays in arrays"));
            }
            self.hint_next_item()?;
            self.name(name)?;
            (0..array_depth).try_for_each(|_| self.data_type(EOSDataType::Array))?;
            self.data_type(data_type)?;
            if let Some(class) = class {
                self.queue(class);
                self.name(class.name)?;
            }
        }
        self.indentation -= 1;
        Ok(())
    }

    fn queue(&mut self, class: &'static RTTI) {
        if self.known_classes.insert(class.name) {
            self.classes.push_back(class);
        }
    }

    pub(crate) fn write_class_data(&mut self, object: &dyn SerializableObject) -> Result<()> {
        if self.depth == StreamIn::MAX_DEPTH {
            return Err(invalid("Too many objects in objects"));
        }
        self.depth += 1;
        if let Some(Links::New(depth, _)) = self.links.last_mut() {
            *depth = self.depth.max(*depth);
        }
        let start = self.stream.length;
        self.indentation += 1;
        object.attributes().into_iter().try_for_each(|attribute| attribute.write(self))?;
        self.indentation -= 1;
        self.depth -= 1;
        if self.stream.length == start {
            self.cost += 2 * EMPTY_COST; // The reader goes through the file twice
        }
        Ok(())
    }

    pub(crate) fn write_reference(&mut self, object: Option<Arc<dyn SerializableObject>>) -> Result<()> {
        let id = object.map_or(0, |object| {
            let new_id = self.ids.len() as u32 + 1;
            let id = *self.ids.entry(Arc::as_ptr(&object).cast()).or_insert(new_id);
            if id == new_id {
                self.objects.push(object);
            }
            if let Some(Links::New(_, references)) = self.links.last_mut() {
                references.push((self.depth, id));
            }
            id
        });
        self.hint_next_item()?;
        self.identifier(id)
    }

    pub(crate) fn write_array(&mut self, elements: &[impl Attribute]) -> Result<()> {
        self.hint_next_item()?;
        self.count(elements.len())?;
        self.indentation += 1;
        elements.iter().try_for_each(|element| element.write(self))?;
        self.indentation -= 1;
        Ok(())
    }

    pub(crate) fn charge(&mut self, cost: usize) {
        self.cost += cost;
    }

    pub(crate) fn is_text(&self) -> bool {
        self.stream_type == EStreamType::Text
    }

    pub(crate) fn text(&mut self, text: &str) -> Result<()> {
        self.stream.write_all(text.as_bytes())
    }

    pub(crate) fn binary(&mut self, value: &impl BinaryState) -> Result<()> {
        value.save_binary_state(&mut self.stream)
    }

    /// Starts a new line in a text file. The line end is `\r\n` on each platform, as in C++.
    pub(crate) fn hint_next_item(&mut self) -> Result<()> {
        if self.is_text() { write!(self.stream, "\r\n{:1$}", "", 2 * self.indentation) } else { Ok(()) }
    }

    fn data_type(&mut self, data_type: EOSDataType) -> Result<()> {
        if !self.is_text() {
            return self.binary(&(data_type as u32));
        }
        let (name, _) = EOSDataType::ALL.iter().find(|(_, t)| *t == data_type).expect("ALL has all types");
        self.text(name)?;
        if data_type as u32 <= EOSDataType::Array as u32 { self.text(" ") } else { Ok(()) }
    }

    fn name(&mut self, name: &str) -> Result<()> {
        if name.len() > MAX_NAME_LENGTH {
            return Err(invalid("The name is too long"));
        }
        if self.is_text() { write!(self.stream, "{name} ") } else { self.string(name) }
    }

    fn identifier(&mut self, id: u32) -> Result<()> {
        if self.is_text() { write!(self.stream, "{id:08X}") } else { self.binary(&id) }
    }

    fn count(&mut self, count: usize) -> Result<()> {
        if self.is_text() { write!(self.stream, "{count}") } else { save_length(count, &mut self.stream) }
    }

    pub(crate) fn string(&mut self, s: &str) -> Result<()> {
        if self.is_text() {
            let s = s.replace('\\', "\\\\").replace('\n', "\\n").replace('\t', "\\t").replace('"', "\\\"");
            write!(self.stream, "\"{s}\"")
        } else if let Some(&id) = self.strings.get(s) {
            self.binary(&id)
        } else {
            if s.len() >= STRING_ID as usize {
                return Err(invalid("The text is too long"));
            }
            if !s.is_empty() {
                self.strings.insert(s.into(), STRING_ID | self.strings.len() as u32);
            }
            save_length(s.len(), &mut self.stream)?;
            self.text(s)
        }
    }
}

/// The bit of a length that makes it the number of an earlier string.
pub(crate) const STRING_ID: u32 = 0x8000_0000;
