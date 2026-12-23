// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The samples of the menu "General".

mod activate_during_update;
mod active_edges;
mod allowed_dofs;
mod big_vs_small;
mod center_of_mass;
mod change_motion_quality;
mod change_motion_type;
mod change_object_layer;
mod change_shape;
mod contact_listener;
mod contact_manifold;
mod conveyor_belt;
mod damping;
mod dynamic_mesh;
mod enhanced_internal_edge_removal;
mod friction;
mod friction_per_triangle;
mod funnel;
mod gravity_factor;
mod gyroscopic_force;
mod heavy_on_light;
mod high_speed;
mod island;
mod kinematic;
mod load_save_binary;
mod load_save_scene;
mod manifold_reduction;
mod modify_mass;
mod multithreaded;
mod pyramid;
mod restitution;
mod sensor;
mod shape_filter;
mod sim_collide_body_vs_body;
mod sim_shape_filter;
mod simple;
mod stack;
mod two_d_funnel;
mod wall;

use crate::registry::{Entry, Port};

pub(crate) const SAMPLES: &[Entry] = &[
    Entry::new(
        "SimpleTest",
        "Simple",
        Port::Equal(|| Box::<simple::SimpleTest>::default()),
        "Very basic test that just drops a few objects on the floor.",
    ),
    Entry::new(
        "StackTest",
        "Stack",
        Port::Equal(|| Box::<stack::StackTest>::default()),
        "Stacks a number of boxes to see if the simulation is stable.",
    ),
    Entry::new(
        "WallTest",
        "Wall",
        Port::Equal(|| Box::<wall::WallTest>::default()),
        "Tests a large pile of boxes to check stacking and performance behavior.",
    ),
    Entry::new(
        "PyramidTest",
        "Pyramid",
        Port::Equal(|| Box::<pyramid::PyramidTest>::default()),
        "Tests a large pyramid of boxes to check stacking and performance behavior.\nThe large island splitter should ensure that contacts are solved on multiple CPUs in parallel.",
    ),
    Entry::new(
        "IslandTest",
        "Island",
        Port::Equal(|| Box::<island::IslandTest>::default()),
        "Creates a number of disjoint piles of blocks to see if the islands are properly determined and that the simulation spreads them out over multiple CPUs.",
    ),
    Entry::new(
        "FunnelTest",
        "Funnel",
        Port::Equal(|| Box::<funnel::FunnelTest>::default()),
        "Spawns a lot of objects and drops them into a funnel to check for performance / stability issues.",
    ),
    Entry::new(
        "TwoDFunnelTest",
        "2D Funnel",
        Port::Equal(|| Box::<two_d_funnel::TwoDFunnelTest>::default()),
        "Shows how to create a 2D simulation.",
    ),
    Entry::new(
        "FrictionTest",
        "Friction",
        Port::Equal(|| Box::<friction::FrictionTest>::default()),
        "Bodies with varying friction.",
    ),
    Entry::new(
        "FrictionPerTriangleTest",
        "Friction (Per Triangle)",
        Port::Equal(|| Box::<friction_per_triangle::FrictionPerTriangleTest>::default()),
        "Demonstrates how you can use a contact listener and your own material definition to get friction and restitution per triangle or per sub shape of a compound shape.\nFriction increases while going down the slope. Box should eventually stop.",
    ),
    Entry::new(
        "ConveyorBeltTest",
        "Conveyor Belt",
        Port::Equal(|| Box::<conveyor_belt::ConveyorBeltTest>::default()),
        "Demonstrates how to use a contact listener to implement a conveyor belt.",
    ),
    Entry::new(
        "GravityFactorTest",
        "Gravity Factor",
        Port::Equal(|| Box::<gravity_factor::GravityFactorTest>::default()),
        "Bodies with varying gravity factor.",
    ),
    Entry::new(
        "RestitutionTest",
        "Restitution",
        Port::Equal(|| Box::<restitution::RestitutionTest>::default()),
        "Bodies with varying restitutions.",
    ),
    Entry::new(
        "DampingTest",
        "Damping",
        Port::Equal(|| Box::<damping::DampingTest>::default()),
        "Tests various values for linear and angular damping.",
    ),
    Entry::new(
        "KinematicTest",
        "Kinematic",
        Port::Equal(|| Box::<kinematic::KinematicTest>::default()),
        "Tests kinematic objects against a pile of dynamic boxes.",
    ),
    Entry::new(
        "ContactManifoldTest",
        "Contact Manifold",
        Port::Equal(|| Box::<contact_manifold::ContactManifoldTest>::default()),
        "Spawns objects at an angle to test if the contact manifold is calculated correctly.",
    ),
    Entry::new(
        "ManifoldReductionTest",
        "Manifold Reduction",
        Port::Equal(|| Box::<manifold_reduction::ManifoldReductionTest>::default()),
        "This test shows how many coplanar triangles are reduced to a single contact manifold.\nThe static geometry in this test consists of a high density triangle grid.",
    ),
    Entry::new(
        "CenterOfMassTest",
        "Center Of Mass",
        Port::Equal(|| Box::<center_of_mass::CenterOfMassTest>::default()),
        "Spawns various shapes with the center of mass not in the center of the object.",
    ),
    Entry::new(
        "HeavyOnLightTest",
        "Heavy On Light",
        Port::Equal(|| Box::<heavy_on_light::HeavyOnLightTest>::default()),
        "This test spawns a number of heavy boxes (with increasing weight) on light boxes.\nShows that iterative solvers have issues with large mass differences.",
    ),
    Entry::new(
        "HighSpeedTest",
        "High Speed",
        Port::Equal(|| Box::<high_speed::HighSpeedTest>::default()),
        "Spawns a number of high speed objects to check that they don't tunnel through geometry.",
    ),
    Entry::new(
        "ChangeMotionQualityTest",
        "Change Motion Quality",
        Port::Equal(|| Box::<change_motion_quality::ChangeMotionQualityTest>::default()),
        "Switches a body's motion quality from linear to discrete.\nAfter the switch, the high speed body passes through the wall.",
    ),
    Entry::new(
        "ChangeMotionTypeTest",
        "Change Motion Type",
        Port::Equal(|| Box::<change_motion_type::ChangeMotionTypeTest>::default()),
        "Switches a body's motion type between static, kinematic and dynamic.",
    ),
    Entry::new(
        "ChangeShapeTest",
        "Change Shape",
        Port::Equal(|| Box::<change_shape::ChangeShapeTest>::default()),
        "Demonstrates how to dynamically update the shape of a body.",
    ),
    Entry::new(
        "ChangeObjectLayerTest",
        "Change Object Layer",
        Port::Equal(|| Box::<change_object_layer::ChangeObjectLayerTest>::default()),
        "Demonstrates how to use layers to disable collisions with other objects and how to change layers on the fly.\nThe small cubes will switch between the MOVING layer and the DEBRIS layer (debris only collides with the static floor).",
    ),
    Entry::new(
        "LoadSaveSceneTest",
        "Load/Save Scene",
        Port::Equal(|| Box::<load_save_scene::LoadSaveSceneTest>::default()),
        "Tests the object stream serialization system by creating a number of shapes, storing them, loading them and then simulating them.",
    ),
    Entry::new(
        "LoadSaveBinaryTest",
        "Load/Save Binary",
        Port::Equal(|| Box::<load_save_binary::LoadSaveBinaryTest>::default()),
        "Tests the binary serialization system by creating a number of shapes, storing them, loading them and then simulating them.",
    ),
    Entry::new(
        "BigVsSmallTest",
        "Big vs Small",
        Port::Equal(|| Box::<big_vs_small::BigVsSmallTest>::default()),
        "A small box falling on a big triangle to test for numerical precision errors.",
    ),
    Entry::new(
        "ActiveEdgesTest",
        "Active Edges",
        Port::Equal(|| Box::<active_edges::ActiveEdgesTest>::default()),
        "Boxes sliding over the ramps should not collide with internal triangle edges of the ramp (aka ghost collisions).",
    ),
    Entry::new(
        "EnhancedInternalEdgeRemovalTest",
        "Enhanced Internal Edge Removal",
        Port::Equal(|| Box::<enhanced_internal_edge_removal::EnhancedInternalEdgeRemovalTest>::default()),
        "Shows bodies using enhanced edge removal vs bodies that don't.",
    ),
    Entry::new(
        "MultithreadedTest",
        "Multithreaded",
        Port::NoGolden(
            Some(|| Box::<multithreaded::MultithreadedTest>::default()),
            "three threads of its own that sleep in real time: C++ does not give the same result twice",
        ),
        "This test spawns boxes and ragdolls and performs ray cast tests from threads / jobs to see if the simulation is thread safe.",
    ),
    Entry::new(
        "ContactListenerTest",
        "Contact Listener",
        Port::Equal(|| Box::<contact_listener::ContactListenerTest>::default()),
        "Demonstrates how to listen for contact events.\nLeftmost box ignores contacts with the 2nd box and overrides the restitution to 1 for non-persisted contacts.\nRightmost box contains an inner and an outer shape, the outer shape acts as a sensor.\nThe TTY will output estimated post collision velocities and impulses and compare them with the actual velocities and impulses.",
    ),
    Entry::new(
        "ModifyMassTest",
        "Modify Mass",
        Port::Equal(|| Box::<modify_mass::ModifyMassTest>::default()),
        "Uses a contact listener to modify the mass of bodies per contacting body pair.\nCan be used to e.g. make a dynamic body respond normally to one body and appear to have infinite mass for another.",
    ),
    Entry::new(
        "ActivateDuringUpdateTest",
        "Activate During Update",
        Port::Equal(|| Box::<activate_during_update::ActivateDuringUpdateTest>::default()),
        "Three initially colliding boxes where only 1 is awake and has a high velocity.\nThe 2nd and 3rd box should wake up at the same time and not pass through each other.",
    ),
    Entry::new(
        "SensorTest",
        "Sensor",
        Port::Equal(|| Box::<sensor::SensorTest>::default()),
        "Different types of sensors. See the description of each sensor.",
    ),
    Entry::new(
        "SimCollideBodyVsBodyTest",
        "Override Body Vs Body Collision",
        Port::Equal(|| Box::<sim_collide_body_vs_body::SimCollideBodyVsBodyTest>::default()),
        "Overrides the collide body vs body function on the simulation to reduce the number of contact points generated between sensors and other objects in the simulation.\nThis can be useful to improve performance if you don't need to know about all contact points and are only interested in an overlap/no-overlap result.\nThe static world consists of a single compound shape with many pyramid sub shapes.",
    ),
    Entry::new(
        "DynamicMeshTest",
        "Dynamic Mesh",
        Port::Equal(|| Box::<dynamic_mesh::DynamicMeshTest>::default()),
        "Drops a dynamic body with a mesh shape on a pile of boxes.\nNote that mesh vs mesh collisions are currently not supported.",
    ),
    Entry::new(
        "AllowedDOFsTest",
        "Allowed Degrees of Freedom",
        Port::Equal(|| Box::<allowed_dofs::AllowedDOFsTest>::default()),
        "Shows all permutations of allowed degrees of freedom for a body (see EAllowedDOFs).\nThe boxes are constrained to the world using a distance constraint, press C to show it.",
    ),
    Entry::new(
        "ShapeFilterTest",
        "Shape Filter (Collision Detection)",
        Port::Equal(|| Box::<shape_filter::ShapeFilterTest>::default()),
        "Demonstrates how to use a shape filter to filter out shapes during a collision query.",
    ),
    Entry::new(
        "SimShapeFilterTest",
        "Shape Filter (Simulation)",
        Port::Equal(|| Box::<sim_shape_filter::SimShapeFilterTest>::default()),
        "Shows how to use a shape filter during the simulation to disable contacts between certain sub shapes.\nThe rod and sphere of the dynamic bodies only collide with the floor.",
    ),
    Entry::new(
        "GyroscopicForceTest",
        "Gyroscopic Force",
        Port::Equal(|| Box::<gyroscopic_force::GyroscopicForceTest>::default()),
        "Shows how to enable gyroscopic forces to create the Dzhanibekov effect.",
    ),
];
