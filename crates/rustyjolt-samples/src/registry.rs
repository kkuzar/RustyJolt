// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::Sample;
use crate::{
    broad_phase, character, constraints, convex_collision, general, hair, rig, scaled_shapes, shapes, soft_body, tools,
    vehicle, water,
};

/// Makes a sample with the default settings.
pub type Create = fn() -> Box<dyn Sample>;

/// How far the port of a sample is, and what [`check`](crate::check) compares.
#[derive(Clone, Copy, Debug)]
pub enum Port {
    /// There is no code yet.
    Missing,
    /// The state is equal to C++, but not yet what the sample draws, with the reason.
    State(Create, &'static str),
    /// The state and what the sample draws are equal to C++.
    Equal(Create),
    /// There is no golden file, with the reason.
    NoGolden(Option<Create>, &'static str),
}

/// A line of the menu.
#[derive(Clone, Copy, Debug)]
pub struct Entry {
    /// The name of the class in C++, also of the golden file.
    pub class: &'static str,
    /// The name in the menu.
    pub title: &'static str,
    /// The state of the port.
    pub port: Port,
    /// What the sample shows, or an empty text.
    pub description: &'static str,
}

impl Entry {
    pub(crate) const fn new(class: &'static str, title: &'static str, port: Port, description: &'static str) -> Self {
        Self { class, title, port, description }
    }

    /// Makes the sample, or `None` when there is no code.
    pub fn create(&self) -> Option<Create> {
        match self.port {
            Port::State(create, _) | Port::Equal(create) => Some(create),
            Port::NoGolden(create, _) => create,
            Port::Missing => None,
        }
    }
}

/// A submenu.
#[derive(Clone, Copy, Debug)]
pub struct Category {
    /// The name in the menu.
    pub name: &'static str,
    /// The samples.
    pub samples: &'static [Entry],
}

const fn category(name: &'static str, samples: &'static [Entry]) -> Category {
    Category { name, samples }
}

/// All samples in the order of C++. C++: `sAllCategories`.
pub const CATEGORIES: &[Category] = &[
    category("General", general::SAMPLES),
    category("Shapes", shapes::SAMPLES),
    category("Scaled Shapes", scaled_shapes::SAMPLES),
    category("Constraints", constraints::SAMPLES),
    category("Rig", rig::SAMPLES),
    category("Character", character::SAMPLES),
    category("Water", water::SAMPLES),
    category("Vehicle", vehicle::SAMPLES),
    category("Soft Body", soft_body::SAMPLES),
    category("Hair", hair::SAMPLES),
    category("Broad Phase", broad_phase::SAMPLES),
    category("Convex Collision", convex_collision::SAMPLES),
    category("Tools", tools::SAMPLES),
];

/// The sample with this class name.
pub fn find(class: &str) -> Option<&'static Entry> {
    CATEGORIES.iter().flat_map(|category| category.samples).find(|entry| entry.class == class)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The names, titles and order of the tables in `SamplesApp.cpp`.
    #[test]
    fn has_all_samples_of_c_plus_plus() {
        let source = include_str!("../../../third_party/JoltPhysics/Samples/SamplesApp.cpp").replace("\r\n", "\n");
        // The lines `{ "title", rest` of a table
        let table = |name: &str| -> Vec<(&str, &str)> {
            let (_, table) = source.split_once(&format!("{name}[] =\n")).unwrap();
            let lines = table.split_once("\n};").unwrap().0.lines();
            lines.filter_map(|line| line.trim().strip_prefix("{ \"")?.split_once("\",")).collect()
        };
        let categories = table("sAllCategories");
        assert_eq!(CATEGORIES.len(), categories.len());
        for (category, (name, rest)) in CATEGORIES.iter().zip(categories) {
            assert_eq!(category.name, name);
            let cpp: Vec<_> = table(rest.split_once(',').unwrap().0.trim())
                .iter()
                .map(|(title, rest)| {
                    (*title, rest.trim().strip_prefix("JPH_RTTI(").unwrap().split_once(')').unwrap().0)
                })
                .collect();
            let rust: Vec<_> = category.samples.iter().map(|entry| (entry.title, entry.class)).collect();
            assert_eq!(rust, cpp);
        }
    }
}
