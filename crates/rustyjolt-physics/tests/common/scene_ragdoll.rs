// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The scene commands of ragdolls, as `oracle/src/SceneRagdoll.h`.

use super::{Line, MOVING, SceneGroup};
use rustyjolt_core::hash_bytes;
use rustyjolt_math::{Quat, RVec3, Vec3};
use rustyjolt_physics::*;
use rustyjolt_stream::{Factory, HasRTTI, read_object};
use std::sync::Arc;

#[derive(Default)]
pub struct Group {
    settings: Option<Arc<RagdollSettings>>,
    ragdolls: Vec<Ragdoll>,
    state: Vec<u8>,
}

fn read<T: HasRTTI + rustyjolt_stream::SerializableObject>(file: &str) -> Arc<T> {
    let path = format!("{}/../../third_party/JoltPhysics/Assets/{file}", env!("CARGO_MANIFEST_DIR"));
    let mut factory = Factory::default();
    for rtti in [
        T::RTTI,
        CapsuleShapeSettings::RTTI,
        TaperedCapsuleShapeSettings::RTTI,
        BoxShapeSettings::RTTI,
        SphereShapeSettings::RTTI,
        StaticCompoundShapeSettings::RTTI,
        RotatedTranslatedShapeSettings::RTTI,
        SwingTwistConstraintSettings::RTTI,
        HingeConstraintSettings::RTTI,
    ] {
        assert!(factory.register(rtti));
    }
    read_object(&std::fs::read(path).unwrap(), &factory).unwrap()
}

/// The ragdoll of the samples.
fn settings() -> Arc<RagdollSettings> {
    let mut settings = Arc::unwrap_or_clone(read::<RagdollSettings>("Human.tof"));
    settings.parts.iter_mut().for_each(|part| part.body.object_layer = MOVING);
    let mut skeleton = Arc::unwrap_or_clone(settings.skeleton.take().unwrap());
    skeleton.calculate_parent_joint_indices();
    settings.skeleton = Some(Arc::new(skeleton));
    assert!(settings.stabilize());
    settings.disable_parent_child_collisions(None, 0.0);
    settings.calculate_body_index_to_constraint_index();
    settings.calculate_constraint_index_to_body_idx_pair();
    settings.calculate_constraint_priorities(0);
    Arc::new(settings)
}

/// The pose of an animation of `third_party/JoltPhysics/Assets/Human` with its root at a position and turned.
fn sample(settings: &RagdollSettings, animation: &str, time: f32, root_offset: RVec3, rotation: Quat) -> SkeletonPose {
    let mut pose = SkeletonPose::default();
    pose.set_skeleton(settings.skeleton.clone().unwrap());
    read::<SkeletalAnimation>(&format!("Human/{animation}.tof")).sample(time, &mut pose);
    pose.root_offset = root_offset;
    pose.joints[0].translation = Vec3::zero();
    pose.joints[0].rotation = rotation * pose.joints[0].rotation;
    pose.calculate_joint_matrices();
    pose
}

impl Group {
    /// The ragdoll, in the pose of `dead_pose1` with motors to it.
    fn create(&mut self, system: &PhysicsSystem, position: RVec3, rotation: Quat) {
        let settings = self.settings.get_or_insert_with(settings);
        let number = self.ragdolls.len() as u32;
        let mut ragdoll = settings.create_ragdoll(number, number.into(), system).unwrap();
        let pose = sample(settings, "dead_pose1", 0.0, position, rotation);
        ragdoll.set_pose(system, &pose);
        ragdoll.drive_to_pose_using_motors(system, &pose);
        ragdoll.add_to_physics_system(system, EActivation::Activate).unwrap();
        self.ragdolls.push(ragdoll);
    }
}

impl SceneGroup for Group {
    fn execute(&mut self, command: &str, system: &PhysicsSystem, _: &mut Vec<BodyID>, line: &mut Line) -> bool {
        match command {
            "ragdoll" => {
                let (position, rotation) = (line.rvec3(), line.quat());
                self.create(system, position, rotation);
                return true;
            }
            "ragdoll_pose" | "ragdoll_motors" | "ragdoll_remove" | "ragdoll_add" => {}
            _ => return false,
        }

        let ragdoll = &mut self.ragdolls[line.get::<usize>()];
        let settings = ragdoll.get_ragdoll_settings().clone();
        let at_origin = |animation: &str, time| sample(&settings, animation, time, RVec3::zero(), Quat::identity());
        match command {
            "ragdoll_remove" => ragdoll.remove_from_physics_system(system),
            "ragdoll_add" => ragdoll.add_to_physics_system(system, EActivation::Activate).unwrap(),
            "ragdoll_pose" => {
                let (mode, animation, time) = (line.word(), line.word(), line.get());
                let pose = sample(&settings, animation, time, line.rvec3(), Quat::identity());
                match mode {
                    "set" => {
                        ragdoll.set_pose(system, &pose);
                        ragdoll.reset_warm_start(system);
                    }
                    "kinematic" => ragdoll.drive_to_pose_using_kinematics(system, &pose, 1.0 / 60.0),
                    _ => panic!("unknown mode {mode}"),
                }
            }
            _ => {
                let (mode, animation, time) = (line.word(), line.word(), line.get());
                let pose = at_origin(animation, time);
                match mode {
                    "position" => ragdoll.drive_to_pose_using_motors(system, &pose),
                    "velocity" => {
                        let previous = at_origin(animation, line.get());
                        ragdoll.drive_to_pose_using_motors_with_velocity(system, &previous, &pose, 1.0 / 60.0);
                    }
                    _ => panic!("unknown mode {mode}"),
                }
            }
        }
        true
    }

    /// The pose, activity, bounds and root of each ragdoll.
    fn after_update(&mut self, system: &PhysicsSystem) {
        self.state.clear();
        let Some(skeleton) = self.settings.as_ref().and_then(|settings| settings.skeleton.clone()) else { return };
        for ragdoll in &self.ragdolls {
            let mut pose = SkeletonPose::default();
            pose.set_skeleton(skeleton.clone());
            ragdoll.get_pose(system, &mut pose);
            let state = &mut self.state;
            (0..3).for_each(|i| state.extend(pose.root_offset[i].to_le_bytes()));
            for matrix in &pose.joint_matrices {
                (0..4).for_each(|c| (0..4).for_each(|r| state.extend(matrix.get_column4(c)[r].to_le_bytes())));
            }
            state.extend(u32::from(ragdoll.is_active(system)).to_le_bytes());
            let bounds = ragdoll.get_world_space_bounds(system);
            [bounds.min, bounds.max].iter().for_each(|v| (0..3).for_each(|i| state.extend(v[i].to_le_bytes())));
            let (position, rotation) = ragdoll.get_root_transform(system);
            (0..3).for_each(|i| state.extend(position[i].to_le_bytes()));
            [rotation.get_x(), rotation.get_y(), rotation.get_z(), rotation.get_w()]
                .iter()
                .for_each(|v| state.extend(v.to_le_bytes()));
        }
    }

    fn hash(&self, hash: u64) -> u64 {
        hash_bytes(&self.state, hash)
    }
}
