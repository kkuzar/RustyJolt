// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The samples of the menu "Constraints".

mod cone_constraint_test;
mod distance_constraint_test;
mod hinge_constraint_test;
mod point_constraint_test;
mod powered_hinge_constraint_test;
mod powered_slider_constraint_test;
mod slider_constraint_test;
mod spring_test;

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
    Entry::new("FixedConstraintTest", "Fixed Constraint", Port::Missing, ""),
    Entry::new(
        "ConeConstraintTest",
        "Cone Constraint",
        Port::Equal(|| Box::<cone_constraint_test::ConeConstraintTest>::default()),
        "",
    ),
    Entry::new("SwingTwistConstraintTest", "Swing Twist Constraint", Port::Missing, ""),
    Entry::new("PoweredSwingTwistConstraintTest", "Powered Swing Twist Constraint", Port::Missing, ""),
    Entry::new("SwingTwistConstraintFrictionTest", "Swing Twist Constraint Friction", Port::Missing, ""),
    Entry::new("SixDOFConstraintTest", "Six DOF Constraint", Port::Missing, ""),
    Entry::new("PathConstraintTest", "Path Constraint", Port::Missing, ""),
    Entry::new("RackAndPinionConstraintTest", "Rack And Pinion Constraint", Port::Missing, ""),
    Entry::new("GearConstraintTest", "Gear Constraint", Port::Missing, ""),
    Entry::new("PulleyConstraintTest", "Pulley Constraint", Port::Missing, ""),
    Entry::new("SpringTest", "Spring", Port::Equal(|| Box::<spring_test::SpringTest>::default()), ""),
    Entry::new(
        "ConstraintSingularityTest",
        "Constraint Singularity",
        Port::Missing,
        "Starts constraints in a configuration where there are multiple directions to move in to satisfy the constraint.",
    ),
    Entry::new(
        "ConstraintVsCOMChangeTest",
        "Constraint vs Center Of Mass Change",
        Port::Missing,
        "This test demonstrates how to notify a constraint that the center of mass of a body changed.\nConstraints store their attachment points in center of mass space.",
    ),
    Entry::new(
        "ConstraintPriorityTest",
        "Constraint Priority",
        Port::Missing,
        "Tests constraint priority system to demonstrate that the order of solving can have an effect on the simulation.\nSolving the root first will make the system stiffer.",
    ),
];
