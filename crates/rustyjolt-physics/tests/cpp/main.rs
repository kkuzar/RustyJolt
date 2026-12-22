// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The C++ unit tests of `legacy/UnitTests/Physics`.

mod broad_phase_tests;
mod cast_shape_tests;
mod collide_point_tests;
mod collide_shape_tests;
mod collision_group_tests;
mod common;
mod contact_listener_tests;
mod estimate_collision_response_test;
mod object_layer_pair_filter_mask_tests;
mod object_layer_pair_filter_table_tests;
mod physics_determinism_tests;
mod physics_step_listener_tests;
mod physics_tests;
mod shape_tests;
mod sub_shape_id_test;
mod test_layers;
