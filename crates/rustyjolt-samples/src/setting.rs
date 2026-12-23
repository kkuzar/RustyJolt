// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

/// A value that a menu can change.
#[derive(Debug)]
pub enum Value<'a> {
    /// A slider.
    Float {
        /// The value.
        value: &'a mut f32,
        /// The left end.
        min: f32,
        /// The right end.
        max: f32,
        /// The distance between two values.
        step: f32,
    },
    /// A slider for whole numbers.
    Int {
        /// The value.
        value: &'a mut i32,
        /// The left end.
        min: i32,
        /// The right end.
        max: i32,
    },
    /// A check box.
    Bool(&'a mut bool),
    /// One of several names. A list of buttons that select a scene in C++ is this too.
    Choice {
        /// The index of the name.
        value: &'a mut usize,
        /// The names.
        names: &'a [&'a str],
    },
    /// Becomes true when the button is pressed. The sample makes it false.
    Button(&'a mut bool),
}

/// A line in the menu of a sample.
#[derive(Debug)]
pub struct Setting<'a> {
    /// The text. No other setting of the sample has the same, because a restart finds the value by its name.
    pub name: String,
    /// The value.
    pub value: Value<'a>,
    /// The sample reads it only at the start, so a change starts it again.
    pub restart: bool,
}

impl Value<'_> {
    /// The value as a number, so that a new sample can get it. `None` for a button.
    pub(crate) fn get(&self) -> Option<f64> {
        Some(match self {
            Self::Float { value, .. } => f64::from(**value),
            Self::Int { value, .. } => f64::from(**value),
            Self::Bool(value) => f64::from(**value),
            Self::Choice { value, .. } => **value as f64,
            Self::Button(_) => return None,
        })
    }

    /// Sets what `get` gave.
    pub(crate) fn set(&mut self, number: f64) {
        match self {
            Self::Float { value, .. } => **value = number as f32,
            Self::Int { value, .. } => **value = number as i32,
            Self::Bool(value) => **value = number != 0.0,
            Self::Choice { value, .. } => **value = number as usize,
            Self::Button(_) => (),
        }
    }
}
