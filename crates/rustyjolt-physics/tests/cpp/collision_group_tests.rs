// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use rustyjolt_physics::{CollisionGroup, GroupFilter, GroupFilterTable};
use std::sync::Arc;

fn group(filter: &Arc<dyn GroupFilter>, group_id: u32, sub_group_id: u32) -> CollisionGroup {
    CollisionGroup { group_filter: Some(filter.clone()), group_id, sub_group_id }
}

// CPP: CollisionGroupTests::TestCollisionGroup1
#[test]
fn test_collision_group1() {
    // A filter without sub groups
    let group_filter: Arc<dyn GroupFilter> = Arc::new(GroupFilterTable::new(0));

    // Does not collide with itself
    let g1 = group(&group_filter, 0, 0);
    assert!(!g1.can_collide(&g1));

    // Collides with another group
    let g2 = group(&group_filter, 1, 0);
    assert!(g1.can_collide(&g2));
    assert!(g2.can_collide(&g1));
}

// CPP: CollisionGroupTests::TestCollisionGroup2
#[test]
fn test_collision_group2() {
    // Some pairs do not collide
    let pairs = [(1, 2), (9, 5), (3, 7), (6, 1), (8, 1)];
    let [group_filter1, group_filter2] = [(); 2].map(|()| {
        let mut filter = GroupFilterTable::new(10);
        pairs.iter().for_each(|&(a, b)| filter.disable_collision(a, b));
        Arc::new(filter) as Arc<dyn GroupFilter>
    });

    for i in 0..10 {
        for j in 0..10 {
            // Does not collide with itself
            let g1 = group(&group_filter1, 0, i);
            assert!(!g1.can_collide(&g1));

            // Same filter and same group: the pair decides
            let g2 = group(&group_filter1, 0, j);
            let collides = !(i == j || pairs.contains(&(i, j)) || pairs.contains(&(j, i)));
            assert_eq!(g1.can_collide(&g2), collides);
            assert_eq!(g2.can_collide(&g1), collides);

            // Another group always collides
            let g3 = group(&group_filter1, 1, j);
            assert!(g1.can_collide(&g3));
            assert!(g3.can_collide(&g1));

            // Another filter with the same group does not collide
            let g4 = group(&group_filter2, 0, j);
            assert!(!g1.can_collide(&g4));
            assert!(!g4.can_collide(&g1));

            // Another filter with another group collides
            let g5 = group(&group_filter2, 1, j);
            assert!(g1.can_collide(&g5));
            assert!(g5.can_collide(&g1));
        }
    }
}
