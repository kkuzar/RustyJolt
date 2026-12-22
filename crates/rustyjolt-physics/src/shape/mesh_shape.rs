// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::unported::*;
use crate::*;

unported_shape!(MeshShape, Mesh, Mesh, MeshShapeSettings(base));
unported_triangles!(MeshTriangles);

impl MeshShape {
    pub(crate) fn register(_: &mut CollisionDispatch) {}
}
