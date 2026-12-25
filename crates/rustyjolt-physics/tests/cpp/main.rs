// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The C++ unit tests of `third_party/JoltPhysics/UnitTests/Physics`.

mod active_edges_tests;
mod broad_phase_tests;
mod capsule_shape_tests;
mod cast_shape_tests;
mod character_virtual_tests;
mod collide_point_tests;
mod collide_shape_tests;
mod collision_group_tests;
mod common;
mod contact_listener_tests;
mod convex_hull_shape_tests;
mod convex_vs_triangles_test;
mod distance_constraint_tests;
mod estimate_collision_response_test;
mod gjk_shape_tests;
mod hair_tests;
mod height_field_shape_tests;
mod hinge_constraint_tests;
mod logging_character_contact_listener;
mod motion_quality_linear_cast_tests;
mod multithreaded_tests;
mod mutable_compound_shape_tests;
mod object_layer_pair_filter_mask_tests;
mod object_layer_pair_filter_table_tests;
mod offset_center_of_mass_shape_tests;
mod path_constraint_tests;
mod physics_determinism_tests;
mod physics_step_listener_tests;
mod physics_tests;
mod ragdoll_tests;
mod ray_shape_tests;
mod sensor_tests;
mod shape_filter_tests;
mod shape_tests;
mod six_dof_constraint_tests;
mod slider_constraint_tests;
mod soft_body_tests;
mod sub_shape_id_test;
mod tapered_capsule_shape_tests;
mod tapered_cylinder_shape_tests;
mod test_layers;
mod transformed_shape_tests;
mod wheeled_vehicle_tests;
