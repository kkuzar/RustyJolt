// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The samples of the menu "Constraints".

mod cone_constraint_test;
mod constraint_priority_test;
mod constraint_singularity_test;
mod constraint_vs_com_change_test;
mod distance_constraint_test;
mod fixed_constraint_test;
mod gear_constraint_test;
mod hinge_constraint_test;
mod path_constraint_test;
mod point_constraint_test;
mod powered_hinge_constraint_test;
mod powered_slider_constraint_test;
mod powered_swing_twist_constraint_test;
mod pulley_constraint_test;
mod rack_and_pinion_constraint_test;
mod six_dof_constraint_test;
mod slider_constraint_test;
mod spring_test;
mod swing_twist_constraint_friction_test;
mod swing_twist_constraint_test;

use crate::registry::{Entry, Port};

pub(crate) const SAMPLES: &[Entry] = &[
    Entry::new(
        "PointConstraintTest",
        "Point Constraint",
        Port::Equal(|| Box::<point_constraint_test::PointConstraintTest>::default()),
        "",
    ),
    Entry::new(
        "DistanceConstraintTest",
        "Distance Constraint",
        Port::Equal(|| Box::<distance_constraint_test::DistanceConstraintTest>::default()),
        "",
    ),
    Entry::new(
        "HingeConstraintTest",
        "Hinge Constraint",
        Port::Equal(|| Box::<hinge_constraint_test::HingeConstraintTest>::default()),
        "",
    ),
    Entry::new(
        "PoweredHingeConstraintTest",
        "Powered Hinge Constraint",
        Port::Equal(|| Box::<powered_hinge_constraint_test::PoweredHingeConstraintTest>::default()),
        "",
    ),
    Entry::new(
        "SliderConstraintTest",
        "Slider Constraint",
        Port::Equal(|| Box::<slider_constraint_test::SliderConstraintTest>::default()),
        "",
    ),
    Entry::new(
        "PoweredSliderConstraintTest",
        "Powered Slider Constraint",
        Port::Equal(|| Box::<powered_slider_constraint_test::PoweredSliderConstraintTest>::default()),
        "",
    ),
    Entry::new(
        "FixedConstraintTest",
        "Fixed Constraint",
        Port::Equal(|| Box::<fixed_constraint_test::FixedConstraintTest>::default()),
        "",
    ),
    Entry::new(
        "ConeConstraintTest",
        "Cone Constraint",
        Port::Equal(|| Box::<cone_constraint_test::ConeConstraintTest>::default()),
        "",
    ),
    Entry::new(
        "SwingTwistConstraintTest",
        "Swing Twist Constraint",
        Port::Equal(|| Box::<swing_twist_constraint_test::SwingTwistConstraintTest>::default()),
        "",
    ),
    Entry::new(
        "PoweredSwingTwistConstraintTest",
        "Powered Swing Twist Constraint",
        Port::Equal(|| Box::<powered_swing_twist_constraint_test::PoweredSwingTwistConstraintTest>::default()),
        "",
    ),
    Entry::new(
        "SwingTwistConstraintFrictionTest",
        "Swing Twist Constraint Friction",
        Port::Equal(|| Box::<swing_twist_constraint_friction_test::SwingTwistConstraintFrictionTest>::default()),
        "",
    ),
    Entry::new(
        "SixDOFConstraintTest",
        "Six DOF Constraint",
        Port::Equal(|| Box::<six_dof_constraint_test::SixDOFConstraintTest>::default()),
        "",
    ),
    Entry::new(
        "PathConstraintTest",
        "Path Constraint",
        Port::Equal(|| Box::<path_constraint_test::PathConstraintTest>::default()),
        "",
    ),
    Entry::new(
        "RackAndPinionConstraintTest",
        "Rack And Pinion Constraint",
        Port::Equal(|| Box::<rack_and_pinion_constraint_test::RackAndPinionConstraintTest>::default()),
        "",
    ),
    Entry::new(
        "GearConstraintTest",
        "Gear Constraint",
        Port::Equal(|| Box::<gear_constraint_test::GearConstraintTest>::default()),
        "",
    ),
    Entry::new(
        "PulleyConstraintTest",
        "Pulley Constraint",
        Port::Equal(|| Box::<pulley_constraint_test::PulleyConstraintTest>::default()),
        "",
    ),
    Entry::new("SpringTest", "Spring", Port::Equal(|| Box::<spring_test::SpringTest>::default()), ""),
    Entry::new(
        "ConstraintSingularityTest",
        "Constraint Singularity",
        Port::Equal(|| Box::<constraint_singularity_test::ConstraintSingularityTest>::default()),
        "Starts constraints in a configuration where there are multiple directions to move in to satisfy the constraint.",
    ),
    Entry::new(
        "ConstraintVsCOMChangeTest",
        "Constraint vs Center Of Mass Change",
        Port::Equal(|| Box::<constraint_vs_com_change_test::ConstraintVsCOMChangeTest>::default()),
        "This test demonstrates how to notify a constraint that the center of mass of a body changed.\nConstraints store their attachment points in center of mass space.",
    ),
    Entry::new(
        "ConstraintPriorityTest",
        "Constraint Priority",
        Port::Equal(|| Box::<constraint_priority_test::ConstraintPriorityTest>::default()),
        "Tests constraint priority system to demonstrate that the order of solving can have an effect on the simulation.\nSolving the root first will make the system stiffer.",
    ),
];
