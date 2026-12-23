// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::hair::shaders::HairUpdateRoots;
use rustyjolt_compute::cpu::Threads;

pub(super) fn update_roots(s: &mut HairUpdateRoots, threads: Threads) {
    let fraction = s.iteration_context.iteration_fraction;
    let inv_fraction = 1.0 - fraction;
    for strand_idx in threads.x() {
        if strand_idx >= s.context.num_strands {
            continue;
        }

        let mut pos = s.positions.get(strand_idx);
        let target_pos = s.target_positions.get(strand_idx);
        pos.position = pos.position * inv_fraction + target_pos.position * fraction;
        pos.rotation = (pos.rotation * inv_fraction + target_pos.rotation * fraction).normalize();
        s.positions.set(strand_idx, pos);

        let mut transf = s.global_pose_transforms.get(strand_idx);
        let target_transf = s.target_global_pose_transforms.get(strand_idx);
        transf.position = transf.position * inv_fraction + target_transf.position * fraction;
        transf.rotation = (transf.rotation * inv_fraction + target_transf.rotation * fraction).normalize();
        s.global_pose_transforms.set(strand_idx, transf);
    }
}
