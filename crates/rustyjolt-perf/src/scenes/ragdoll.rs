// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `RagdollScene`: piles of ragdolls with motors on a part of a Horizon Zero Dawn level.

use super::{MOVING, NON_MOVING, Start, system};
use rustyjolt_math::{JPH_PI, Quat, RVec3, Real, Vec3};
use rustyjolt_physics::*;
use rustyjolt_stream::{Factory, HasRTTI, SerializableObject, read_object_complete};
use std::sync::Arc;

/// Reads an object stream of `third_party/JoltPhysics/Assets`.
fn read<T: HasRTTI + SerializableObject>(file: &str) -> Arc<T> {
    let path = format!("{}/../../third_party/JoltPhysics/Assets/{file}", env!("CARGO_MANIFEST_DIR"));
    let mut factory = Factory::default();
    for rtti in [
        T::RTTI,
        MeshShapeSettings::RTTI,
        HeightFieldShapeSettings::RTTI,
        StaticCompoundShapeSettings::RTTI,
        RotatedTranslatedShapeSettings::RTTI,
        ScaledShapeSettings::RTTI,
        ConvexHullShapeSettings::RTTI,
        SphereShapeSettings::RTTI,
        BoxShapeSettings::RTTI,
        CapsuleShapeSettings::RTTI,
        TaperedCapsuleShapeSettings::RTTI,
        PhysicsMaterialSimple::RTTI,
        GroupFilterTable::RTTI,
        SwingTwistConstraintSettings::RTTI,
        HingeConstraintSettings::RTTI,
    ] {
        assert!(factory.register(rtti));
    }
    let data = std::fs::read(&path).unwrap_or_else(|error| panic!("{path}: {error}"));
    read_object_complete(&data, &factory).unwrap_or_else(|error| panic!("{path}: {error}"))
}

pub fn load() -> Start {
    const PILES_PER_AXIS: i32 = 4;
    const PILE_SIZE: u32 = 10;
    const VERTICAL_SEPARATION: f32 = 0.6;
    const HORIZONTAL_SEPARATION: Real = 4.0;

    let mut settings = Arc::unwrap_or_clone(read::<RagdollSettings>("Human.tof"));
    settings.parts.iter_mut().for_each(|part| part.body.object_layer = MOVING);
    let mut skeleton = Arc::unwrap_or_clone(settings.skeleton.take().expect("the ragdoll has a skeleton"));
    skeleton.calculate_parent_joint_indices();
    let skeleton = Arc::new(skeleton);
    settings.skeleton = Some(skeleton.clone());
    settings.stabilize();
    settings.calculate_body_index_to_constraint_index();
    settings.calculate_constraint_index_to_body_idx_pair();

    let mut pose = SkeletonPose::default();
    pose.set_skeleton(skeleton);
    read::<SkeletalAnimation>("Human/dead_pose1.tof").sample(0.0, &mut pose);

    let mut background = Arc::unwrap_or_clone(read::<PhysicsScene>("terrain2.bof"));
    background.bodies.iter_mut().for_each(|body| body.object_layer = NON_MOVING);
    background.fix_invalid_scales();

    Box::new(move |quality| {
        let system = system();
        let mut settings = settings.clone();
        settings.parts.iter_mut().for_each(|part| part.body.motion_quality = quality);
        let settings = Arc::new(settings);
        background.create_bodies(&system).expect("the terrain fits in the world");

        let mut group_id = 1;
        for row in 0..PILES_PER_AXIS {
            for col in 0..PILES_PER_AXIS {
                // Cast a ray down to the terrain
                let offset = |i: i32| HORIZONTAL_SEPARATION * (i as Real - (PILES_PER_AXIS - 1) as Real / 2.0);
                let mut start = RVec3::new(offset(col), 100.0, offset(row));
                let ray = RRayCast { origin: start, direction: Vec3::new(0.0, -200.0, 0.0) };
                let hit = system.get_narrow_phase_query().cast_ray(
                    &ray,
                    1.0 + f32::EPSILON,
                    &SpecifiedBroadPhaseLayerFilter(BroadPhaseLayer(0)),
                    &SpecifiedObjectLayerFilter(NON_MOVING),
                    &(),
                );
                if let Some(hit) = hit {
                    start = ray.get_point_on_ray(hit.fraction);
                }

                for i in 0..PILE_SIZE {
                    let mut ragdoll =
                        settings.create_ragdoll(group_id, 0, &system).expect("the ragdoll fits in the world");
                    group_id += 1;

                    // Override the root
                    let mut pose = pose.clone();
                    pose.root_offset = start;
                    let root = &mut pose.joints[0];
                    root.translation = Vec3::new(0.0, VERTICAL_SEPARATION * (i + 1) as f32, 0.0);
                    let angle = 2.0 * JPH_PI * i as f32 / PILE_SIZE as f32;
                    root.rotation = Quat::rotation(Vec3::axis_y(), angle) * root.rotation;
                    pose.calculate_joint_matrices();

                    // Drive to the pose
                    ragdoll.set_pose(&system, &pose);
                    ragdoll.drive_to_pose_using_motors(&system, &pose);
                    ragdoll.add_to_physics_system(&system, EActivation::Activate).expect("the broad phase has room");
                }
            }
        }
        system.into()
    })
}
