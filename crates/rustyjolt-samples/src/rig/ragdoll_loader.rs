// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The ragdolls of several samples. C++: `Samples/Utils/RagdollLoader`.

use crate::{Error, assets::read_asset, layers};
use rustyjolt_math::{JPH_PI, Quat, RVec3, Real, Vec3, degrees_to_radians};
use rustyjolt_physics::*;
use rustyjolt_stream::{Factory, HasRTTI, dynamic_cast, read_object};
use std::sync::Arc;

/// The constraints that replace those of the file. C++ has names as `TypeFixed`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[allow(missing_docs)]
pub enum EConstraintOverride {
    Fixed,
    Point,
    Hinge,
    Slider,
    Cone,
    /// Keeps the swing twist constraints.
    Ragdoll,
}

/// The classes of the files with ragdolls and animations, and of the constraints that a sample adds. An object of
/// a class that is not here is skipped without an error.
pub fn factory() -> Factory {
    let mut factory = Factory::default();
    for rtti in [
        RagdollSettings::RTTI,
        SkeletalAnimation::RTTI,
        Skeleton::RTTI,
        CapsuleShapeSettings::RTTI,
        TaperedCapsuleShapeSettings::RTTI,
        BoxShapeSettings::RTTI,
        SphereShapeSettings::RTTI,
        StaticCompoundShapeSettings::RTTI,
        RotatedTranslatedShapeSettings::RTTI,
        SwingTwistConstraintSettings::RTTI,
        DistanceConstraintSettings::RTTI,
        GroupFilterTable::RTTI,
    ] {
        assert!(factory.register(rtti), "a class is there twice");
    }
    factory
}

/// Reads a skeleton or an animation of `legacy/Assets/Human`.
pub fn read_human<T: 'static>(name: &str) -> Result<Arc<T>, Error> {
    Ok(read_object(&read_asset(&format!("Human/{name}.tof"))?, &factory())?)
}

/// The skeleton of a file does not have the indices of the parents.
pub fn calculate_parent_joint_indices(skeleton: &mut Option<Arc<Skeleton>>) {
    if let Some(skeleton) = skeleton {
        Arc::make_mut(skeleton).calculate_parent_joint_indices();
    }
}

fn override_constraint(
    original: &SwingTwistConstraintSettings,
    constraint_override: EConstraintOverride,
) -> Option<Arc<dyn TwoBodyConstraintSettings>> {
    let point = original.position1;
    Some(match constraint_override {
        EConstraintOverride::Fixed => {
            Arc::new(FixedConstraintSettings { point1: point, point2: point, ..Default::default() })
        }
        EConstraintOverride::Point => {
            Arc::new(PointConstraintSettings { point1: point, point2: point, ..Default::default() })
        }
        EConstraintOverride::Hinge => Arc::new(HingeConstraintSettings {
            point1: point,
            hinge_axis1: original.plane_axis1,
            normal_axis1: original.twist_axis1,
            point2: original.position2,
            hinge_axis2: original.plane_axis2,
            normal_axis2: original.twist_axis2,
            limits_min: -original.normal_half_cone_angle,
            limits_max: original.normal_half_cone_angle,
            max_friction_torque: original.max_friction_torque,
            motor_settings: original.swing_motor_settings,
            ..Default::default()
        }),
        EConstraintOverride::Slider => {
            let normal_axis = original.twist_axis1.get_normalized_perpendicular();
            Arc::new(SliderConstraintSettings {
                point1: point,
                point2: point,
                slider_axis1: original.twist_axis1,
                slider_axis2: original.twist_axis1,
                normal_axis1: normal_axis,
                normal_axis2: normal_axis,
                limits_min: -1.0,
                limits_max: 1.0,
                max_friction_force: original.max_friction_torque,
                motor_settings: original.swing_motor_settings,
                ..Default::default()
            })
        }
        EConstraintOverride::Cone => Arc::new(ConeConstraintSettings {
            point1: point,
            twist_axis1: original.twist_axis1,
            point2: original.position2,
            twist_axis2: original.twist_axis2,
            half_cone_angle: original.normal_half_cone_angle,
            ..Default::default()
        }),
        EConstraintOverride::Ragdoll => return None,
    })
}

/// Loads a ragdoll, for example `Human.tof`. C++ has `Ragdoll` by default.
pub fn load(
    file_name: &str,
    motion_type: EMotionType,
    constraint_override: EConstraintOverride,
) -> Result<RagdollSettings, Error> {
    // Read the ragdoll
    let mut ragdoll = Arc::unwrap_or_clone(read_object::<RagdollSettings>(&read_asset(file_name)?, &factory())?);

    for part in &mut ragdoll.parts {
        // Update motion type
        part.body.motion_type = motion_type;

        // Override layer
        part.body.object_layer = layers::MOVING;

        // Create new constraint
        let original = part.to_parent.clone().and_then(|c| dynamic_cast::<SwingTwistConstraintSettings>(c.as_object()));
        if let Some(settings) = original.and_then(|original| override_constraint(&original, constraint_override)) {
            part.to_parent = Some(settings);
        }
    }

    // Initialize the skeleton
    calculate_parent_joint_indices(&mut ragdoll.skeleton);

    // Stabilize the constraints of the ragdoll
    ragdoll.stabilize();

    // Optional: Calculate constraint priorities to give more priority to the root
    ragdoll.calculate_constraint_priorities(0);

    // Calculate body <-> constraint map
    ragdoll.calculate_body_index_to_constraint_index();
    ragdoll.calculate_constraint_index_to_body_idx_pair();

    Ok(ragdoll)
}

/// Creates a ragdoll of 12 capsules without a file.
pub fn create() -> Result<RagdollSettings, Error> {
    /// A part. The positions, the axis and the constraint are in world space. The first part has no constraint.
    struct Limb {
        name: &'static str,
        parent: i32,
        /// Half height and radius.
        capsule: [f32; 2],
        /// x and y.
        position: [f32; 2],
        /// If the capsule lies along the x axis.
        lies: bool,
        constraint: [f32; 2],
        twist_axis: Vec3,
        /// Twist, normal and plane, in degrees.
        angles: [f32; 3],
    }
    let limb = |name, parent, capsule, position, lies, constraint, twist_axis, angles| Limb {
        name,
        parent,
        capsule,
        position,
        lies,
        constraint,
        twist_axis,
        angles,
    };
    let (x, y) = (Vec3::axis_x(), Vec3::axis_y());
    // A knee is not symmetric, so its twist axis should be turned
    #[rustfmt::skip]
    let limbs = [
        limb("LowerBody", -1, [0.15, 0.10], [0.0, 1.15], true, [0.0, 0.0], Vec3::zero(), [0.0; 3]),
        limb("MidBody", 0, [0.15, 0.10], [0.0, 1.35], true, [0.0, 1.25], y, [5.0, 10.0, 10.0]),
        limb("UpperBody", 1, [0.15, 0.10], [0.0, 1.55], true, [0.0, 1.45], y, [5.0, 10.0, 10.0]),
        limb("Head", 2, [0.075, 0.10], [0.0, 1.825], false, [0.0, 1.65], y, [90.0, 45.0, 45.0]),
        limb("UpperArmL", 2, [0.15, 0.06], [-0.425, 1.55], true, [-0.225, 1.55], -x, [45.0, 90.0, 45.0]),
        limb("UpperArmR", 2, [0.15, 0.06], [0.425, 1.55], true, [0.225, 1.55], x, [45.0, 90.0, 45.0]),
        limb("LowerArmL", 4, [0.15, 0.05], [-0.8, 1.55], true, [-0.65, 1.55], -x, [45.0, 0.0, 90.0]),
        limb("LowerArmR", 5, [0.15, 0.05], [0.8, 1.55], true, [0.65, 1.55], x, [45.0, 0.0, 90.0]),
        limb("UpperLegL", 0, [0.2, 0.075], [-0.15, 0.8], false, [-0.15, 1.05], -y, [45.0, 45.0, 45.0]),
        limb("UpperLegR", 0, [0.2, 0.075], [0.15, 0.8], false, [0.15, 1.05], -y, [45.0, 45.0, 45.0]),
        limb("LowerLegL", 8, [0.2, 0.06], [-0.15, 0.3], false, [-0.15, 0.55], -y, [45.0, 0.0, 60.0]),
        limb("LowerLegR", 9, [0.2, 0.06], [0.15, 0.3], false, [0.15, 0.55], -y, [45.0, 0.0, 60.0]),
    ];
    let point = |[x, y]: [f32; 2]| RVec3::new(Real::from(x), Real::from(y), 0.0);

    // Create ragdoll settings
    let mut skeleton = Skeleton::default();
    let mut settings = RagdollSettings::default();
    for limb in limbs {
        skeleton.add_joint_with_parent(limb.name, limb.parent);
        let mut part = Part::default();
        part.body.set_shape(CapsuleShape::new(limb.capsule[0], limb.capsule[1], None)?);
        part.body.position = point(limb.position);
        if limb.lies {
            part.body.rotation = Quat::rotation(Vec3::axis_z(), 0.5 * JPH_PI);
        }
        part.body.motion_type = EMotionType::Dynamic;
        part.body.object_layer = layers::MOVING;

        // First part is the root, doesn't have a parent and doesn't have a constraint
        if limb.parent >= 0 {
            let [twist, normal, plane] = limb.angles.map(degrees_to_radians);
            let mut constraint = SwingTwistConstraintSettings {
                position1: point(limb.constraint),
                position2: point(limb.constraint),
                twist_axis1: limb.twist_axis,
                twist_axis2: limb.twist_axis,
                plane_axis1: Vec3::axis_z(),
                plane_axis2: Vec3::axis_z(),
                twist_min_angle: -twist,
                twist_max_angle: twist,
                normal_half_cone_angle: normal,
                plane_half_cone_angle: plane,
                ..Default::default()
            };
            constraint.base.base.draw_constraint_size = 0.1;
            part.to_parent = Some(Arc::new(constraint));
        }
        settings.parts.push(part);
    }
    settings.skeleton = Some(Arc::new(skeleton));

    // Optional: Stabilize the inertia of the limbs
    settings.stabilize();

    // Optional: Calculate constraint priorities to give more priority to the root
    settings.calculate_constraint_priorities(0);

    // Disable parent child collisions so that we don't get collisions between constrained bodies
    settings.disable_parent_child_collisions(None, 0.0);

    // Calculate the map needed for get_constraint_index_for_body_index
    settings.calculate_body_index_to_constraint_index();

    Ok(settings)
}
