// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The samples of the menu "Constraints".

use crate::registry::{Entry, Port};

pub(crate) const SAMPLES: &[Entry] = &[
    Entry::new("PointConstraintTest", "Point Constraint", Port::Missing, ""),
    Entry::new("DistanceConstraintTest", "Distance Constraint", Port::Missing, ""),
    Entry::new("HingeConstraintTest", "Hinge Constraint", Port::Missing, ""),
    Entry::new("PoweredHingeConstraintTest", "Powered Hinge Constraint", Port::Missing, ""),
    Entry::new("SliderConstraintTest", "Slider Constraint", Port::Missing, ""),
    Entry::new("PoweredSliderConstraintTest", "Powered Slider Constraint", Port::Missing, ""),
    Entry::new("FixedConstraintTest", "Fixed Constraint", Port::Missing, ""),
    Entry::new("ConeConstraintTest", "Cone Constraint", Port::Missing, ""),
    Entry::new("SwingTwistConstraintTest", "Swing Twist Constraint", Port::Missing, ""),
    Entry::new("PoweredSwingTwistConstraintTest", "Powered Swing Twist Constraint", Port::Missing, ""),
    Entry::new("SwingTwistConstraintFrictionTest", "Swing Twist Constraint Friction", Port::Missing, ""),
    Entry::new("SixDOFConstraintTest", "Six DOF Constraint", Port::Missing, ""),
    Entry::new("PathConstraintTest", "Path Constraint", Port::Missing, ""),
    Entry::new("RackAndPinionConstraintTest", "Rack And Pinion Constraint", Port::Missing, ""),
    Entry::new("GearConstraintTest", "Gear Constraint", Port::Missing, ""),
    Entry::new("PulleyConstraintTest", "Pulley Constraint", Port::Missing, ""),
    Entry::new("SpringTest", "Spring", Port::Missing, ""),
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
