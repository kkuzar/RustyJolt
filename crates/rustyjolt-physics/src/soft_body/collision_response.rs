// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The end of an iteration and of an update. C++: `ApplyCollisionConstraintsAndUpdateVelocities` and
//! `UpdateSoftBodyState`. S7: [`super::update`] is the only caller, so the signatures are free.
