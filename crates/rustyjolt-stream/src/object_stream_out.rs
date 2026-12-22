// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `ObjectStreamOut`, `ObjectStreamBinaryOut` and `ObjectStreamTextOut`.

use crate::binary_state::{invalid, save_length};
use crate::{Attribute, AttributeType, BinaryState, EOSDataType, RTTI, SerializableObject};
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
    stream: &'a mut dyn Write,
    stream_type: EStreamType,
    indentation: usize,
    strings: BTreeMap<String, u32>,
    ids: BTreeMap<*const (), u32>,
    /// All objects but the first. They stay here, so that no other object gets the address of one.
    objects: Vec<Arc<dyn SerializableObject>>,
    known_classes: BTreeSet<&'static str>,
    classes: VecDeque<&'static RTTI>,
}

/// Writes an object and all objects that it refers to, with their classes. In C++ `ObjectStreamOut::sWriteObject`.
pub fn write_object(object: &dyn SerializableObject, stream_type: EStreamType, stream: &mut dyn Write) -> Result<()> {
    stream.write_all(if stream_type == EStreamType::Text { b"TOS 1.00" } else { b"BOS 1.00" })?;
    let mut out = ObjectStreamOut {
        stream,
        stream_type,
        indentation: 0,
        strings: BTreeMap::new(),
        ids: BTreeMap::from([((&raw const *object).cast(), 1)]),
        objects: Vec::new(),
        known_classes: BTreeSet::new(),
        classes: VecDeque::new(),
    };
    out.write_object(object, 1)?;
    let mut next = 0;
    while let Some(object) = out.objects.get(next).cloned() {
        next += 1;
        out.write_object(&*object, next as u32 + 1)?;
    }
    Ok(())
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
        self.indentation += 1;
        object.attributes().into_iter().try_for_each(|attribute| attribute.write(self))?;
        self.indentation -= 1;
        Ok(())
    }

    pub(crate) fn write_reference(&mut self, object: Option<Arc<dyn SerializableObject>>) -> Result<()> {
        let id = object.map_or(0, |object| {
            let new_id = self.ids.len() as u32 + 1;
            let id = *self.ids.entry(Arc::as_ptr(&object).cast()).or_insert(new_id);
            if id == new_id {
                self.objects.push(object);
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

    pub(crate) fn is_text(&self) -> bool {
        self.stream_type == EStreamType::Text
    }

    pub(crate) fn text(&mut self, text: &str) -> Result<()> {
        self.stream.write_all(text.as_bytes())
    }

    pub(crate) fn binary(&mut self, value: &impl BinaryState) -> Result<()> {
        value.save_binary_state(self.stream)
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
        if self.is_text() { write!(self.stream, "{count}") } else { save_length(count, self.stream) }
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
            save_length(s.len(), self.stream)?;
            self.text(s)
        }
    }
}

/// The bit of a length that makes it the number of an earlier string.
pub(crate) const STRING_ID: u32 = 0x8000_0000;
