// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![expect(unused_variables)] // Step 0: remove it with the last `todo!()` of this file

use crate::PhysicsMaterialRef;
use rustyjolt_math::Float3;
use std::marker::PhantomData;

/// The triangles of a shape, from [`Shape::get_triangles_start`](crate::Shape::get_triangles_start). The default has none.
#[derive(Default)]
pub struct GetTrianglesContext<'a>(PhantomData<&'a ()>); // Step 0: B makes this a private enum

impl GetTrianglesContext<'_> {
    /// Writes the next triangles, 3 vertices each, and returns their number. After the last triangle this is 0; it can be
    /// less than `max_triangles` before that.
    ///
    /// `max_triangles` is at least
    /// [`GET_TRIANGLES_MIN_TRIANGLES_REQUESTED`](crate::Shape::GET_TRIANGLES_MIN_TRIANGLES_REQUESTED), and the slices have
    /// places for all of them. Triangles can be outside of the box.
    pub fn get_triangles_next(
        &mut self,
        max_triangles: usize,
        vertices: &mut [Float3],
        materials: Option<&mut [PhysicsMaterialRef]>,
    ) -> usize {
        todo!()
    }
}
