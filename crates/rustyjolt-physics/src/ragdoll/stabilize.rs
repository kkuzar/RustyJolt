// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `RagdollSettings::Stabilize`.

use crate::*;
use rustyjolt_math::*;
use std::sync::Arc;

const MIN_MASS_RATIO: f32 = 0.8;
const MAX_MASS_RATIO: f32 = 1.2;
const MAX_INERTIA_INCREASE: f32 = 2.0;

impl RagdollSettings {
    /// Makes the masses and inertias of the parts more alike, so that the constraints are stable. Each chain of bodies
    /// with a mass gets a mass ratio from parent to child of 0.8 to 1.2 with the same total mass, and a parent gets
    /// inertia for its children. All these parts then have
    /// [`EOverrideMassProperties::MassAndInertiaProvided`].
    ///
    /// Returns false, and can have changed some parts, when an inertia tensor cannot be decomposed. Also false when a
    /// part has no shape, or the skeleton does not fit the parts, where C++ reads out of range.
    pub fn stabilize(&mut self) -> bool {
        let Some(skeleton) = self.skeleton.clone() else { return false };
        let count = skeleton.get_joint_count();
        let parents: Vec<i32> = skeleton.joints.iter().map(|joint| joint.parent_joint_index).collect();
        if self.parts.len() < count || parents.iter().any(|&parent| parent < -1 || parent >= count as i32) {
            return false;
        }

        // Static bodies keep their mass, so they are not part of a chain
        let mut visited: Vec<bool> = Vec::with_capacity(count);
        for part in &mut self.parts[..count] {
            let body = &mut part.body;
            let has_mass = body.has_mass_properties();
            visited.push(!has_mass);
            if has_mass && body.override_mass_properties != EOverrideMassProperties::MassAndInertiaProvided {
                let Ok(mass_properties) = body.get_mass_properties() else { return false };
                body.mass_properties_override = mass_properties;
                body.override_mass_properties = EOverrideMassProperties::MassAndInertiaProvided;
            }
        }

        let mut mass_ratios = vec![0.0_f32; count];
        let mut principals = vec![(Mat44::zero(), Vec3::zero(), 0.0_f32); count];
        for first in 0..count {
            let parent = parents[first];
            if visited[first] || (parent != -1 && !visited[parent as usize]) {
                continue;
            }

            // The joint with its children up to the next static part, breadth first
            visited[first] = true;
            let mut indices = vec![first];
            let mut next = 0;
            while next < indices.len() {
                let parent = indices[next] as i32;
                next += 1;
                for child in 0..count {
                    if !visited[child] && parents[child] == parent {
                        visited[child] = true;
                        indices.push(child);
                    }
                }
            }
            // The mass of one body cannot be divided
            if indices.len() == 1 {
                continue;
            }

            let mass = |parts: &[Part], i: usize| parts[i].body.mass_properties_override.mass;
            let mut total_mass_ratio = 1.0;
            mass_ratios[first] = 1.0;
            for &child in &indices[1..] {
                let parent = parents[child] as usize;
                let ratio = mass(&self.parts, child) / mass(&self.parts, parent);
                mass_ratios[child] = mass_ratios[parent] * std_min(std_max(ratio, MIN_MASS_RATIO), MAX_MASS_RATIO);
                total_mass_ratio += mass_ratios[child];
            }
            let total_mass = indices.iter().fold(0.0, |total, &i| total + mass(&self.parts, i));
            let ratio_to_mass = total_mass / total_mass_ratio;

            for &i in &indices {
                let properties = &mut self.parts[i].body.mass_properties_override;
                let old_mass = properties.mass;
                let new_mass = mass_ratios[i] * ratio_to_mass;
                properties.mass = new_mass;
                properties.inertia *= new_mass / old_mass;
                properties.inertia.set_column4(3, Vec4::new(0.0, 0.0, 0.0, 1.0));
            }

            for &i in &indices {
                let properties = &self.parts[i].body.mass_properties_override;
                let Some((rotation, diagonal)) = properties.decompose_principal_moments_of_inertia() else {
                    return false;
                };
                principals[i] = (rotation, diagonal, 0.0);
            }

            // The sum of the inertias of the children, the leaves first
            for &child in indices[1..].iter().rev() {
                let sum = principals[child].1.get_x() + principals[child].2;
                principals[parents[child] as usize].2 += sum;
            }

            for &i in &indices {
                let (rotation, diagonal, child_sum) = principals[i];
                if child_sum != 0.0 {
                    // The least inertia that the part should have for its children
                    let minimum = std_min(MAX_INERTIA_INCREASE * diagonal.get_x(), child_sum);
                    let diagonal = Vec3::max(diagonal, Vec3::replicate(minimum));
                    self.parts[i].body.mass_properties_override.inertia =
                        rotation * Mat44::scale(diagonal) * rotation.inversed_3x3();
                }
            }
        }
        true
    }

    /// Gives the constraints a priority: `base_priority` for those of the leaves, and one more for each step to the root,
    /// so that they are solved later and win. An additional constraint gets the lower one of its parts.
    ///
    /// Settings that parts share are copied first. In C++ they keep the priority of the last part.
    pub fn calculate_constraint_priorities(&mut self, base_priority: u32) {
        let mut priorities = vec![base_priority; self.parts.len()];
        for i in (0..self.parts.len()).rev() {
            let mut priority = base_priority;
            let mut joint = i;
            loop {
                priorities[joint] = priorities[joint].max(priority);
                priority = priority.wrapping_add(1);
                // A parent after its child could be a cycle
                match usize::try_from(self.parent_of(joint)) {
                    Ok(parent) if parent < joint => joint = parent,
                    _ => break,
                }
            }
        }

        for (part, &priority) in self.parts.iter_mut().zip(&priorities) {
            if let Some(constraint) = &mut part.to_parent {
                set_priority(constraint, priority);
            }
        }
        for additional in &mut self.additional_constraints {
            let [a, b] = additional.body_idx.map(|idx| usize::try_from(idx).ok().and_then(|i| priorities.get(i)));
            if let (Some(constraint), Some(&a), Some(&b)) = (&mut additional.constraint, a, b) {
                set_priority(constraint, a.min(b));
            }
        }
    }

    /// Gives all parts one [`GroupFilterTable`] with their index as sub group, in which a part does not collide with its
    /// parent. With the matrices of a pose, in model space, also parts that are closer than `min_separation_distance` do
    /// not collide, when at least one of the two can move.
    ///
    /// # Panics
    /// When there are fewer matrices than parts with a joint.
    pub fn disable_parent_child_collisions(&mut self, joint_matrices: Option<&[Mat44]>, min_separation_distance: f32) {
        let joints = self.skeleton.as_ref().map_or(0, |skeleton| skeleton.get_joint_count());
        let count = joints.min(self.parts.len());
        let mut filter = GroupFilterTable::new(count as u32);
        for joint in 0..count {
            let parent = self.parent_of(joint);
            if let Some(parent) = usize::try_from(parent).ok().filter(|&p| p < count && p != joint) {
                filter.disable_collision(joint as u32, parent as u32);
            }
        }

        if let Some(matrices) = joint_matrices {
            let parts: Vec<_> = self.parts[..count]
                .iter()
                .zip(&matrices[..count])
                .map(|(part, matrix)| {
                    let shape = part.body.get_shape().ok()?;
                    let (transform, scale) = matrix.pre_translated(shape.get_center_of_mass()).decompose();
                    Some((shape, scale, transform, part.body.has_mass_properties()))
                })
                .collect();
            let settings = CollideShapeSettings {
                base: CollideSettingsBase { active_edge_mode: EActiveEdgeMode::CollideWithAll, ..Default::default() },
                back_face_mode: EBackFaceMode::CollideWithBackFaces,
                max_separation_distance: min_separation_distance,
                ..Default::default()
            };
            for j1 in 0..count {
                for j2 in j1 + 1..count {
                    let (Some(part1), Some(part2)) = (&parts[j1], &parts[j2]) else { continue };
                    if !filter.is_collision_enabled(j1 as u32, j2 as u32) || !(part1.3 || part2.3) {
                        continue;
                    }
                    // The first shape is one that can move: a mesh can be second only
                    let ((shape1, scale1, com1, _), (shape2, scale2, com2, _)) =
                        if part1.3 { (part1, part2) } else { (part2, part1) };
                    let mut collector =
                        AnyHitCollisionCollector::<CollideShapeResult, CollisionCollectorTraitsCollideShape>::default();
                    CollisionDispatch::collide_shape_vs_shape(
                        shape1,
                        shape2,
                        *scale1,
                        *scale2,
                        com1,
                        com2,
                        SubShapeIDCreator::default(),
                        SubShapeIDCreator::default(),
                        &settings,
                        &mut collector,
                        ShapeFilterArg::default(),
                    );
                    if collector.had_hit() {
                        filter.disable_collision(j1 as u32, j2 as u32);
                    }
                }
            }
        }

        let filter = Arc::new(filter);
        for (joint, part) in self.parts[..count].iter_mut().enumerate() {
            part.body.collision_group.sub_group_id = joint as u32;
            part.body.collision_group.group_filter = Some(filter.clone());
        }
    }
}

/// Changes the priority, in a copy when the settings are shared.
fn set_priority(constraint: &mut Arc<dyn TwoBodyConstraintSettings>, priority: u32) {
    if Arc::get_mut(constraint).is_none() {
        *constraint = constraint.clone_settings();
    }
    let settings = Arc::get_mut(constraint).expect("a copy is not shared");
    settings.base_mut().constraint_priority = priority;
}
