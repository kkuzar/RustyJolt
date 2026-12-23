// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Model check of the constraints that the batches of a large island take.
#![cfg(loom)]

use rustyjolt_core::sync::{Arc, AtomicU32, thread};
use rustyjolt_physics::{physics_lock::PhysicsLockContext, *};

/// As in a step: takes a batch with one constraint, changes it in two iterations and puts it back.
fn solve(list: &ConstraintList, index: u32) {
    let mut batch = BatchConstraints::default();
    list.take_batch(&[AtomicU32::new(index)], &mut batch);
    for _ in 0..2 {
        batch.iter_mut().for_each(|c| c.base_mut().user_data += 1);
        thread::yield_now();
    }
    list.put_batch(&mut batch);
}

/// Two threads solve a batch each while the user asks for a constraint. The user waits for the end of the step.
#[test]
fn two_batches_and_a_user() {
    let mut builder = loom::model::Builder::new();
    builder.preemption_bound = Some(3);
    builder.check(|| {
        // Not `Body::fixed_to_world`: the atomics of loom cannot be static
        let mut settings = BodyCreationSettings::default();
        settings.set_shape(SphereShape::new(1.0, None).unwrap());
        let body = Body::new(&settings, &BroadPhaseLayerInterfaceTable::new(1, 1)).unwrap();
        let hinge = || HingeConstraint::new(body.as_ref(), body.as_ref(), &Default::default());
        let constraint = || Box::new(hinge()) as Box<dyn Constraint>;
        let manager = Arc::new(ConstraintManager::new(PhysicsLockContext::unique()));
        let ids = manager.add(vec![constraint(), constraint()]);
        let user = {
            let (manager, id) = (manager.clone(), ids[1]);
            thread::spawn(move || manager.lock_all().with_constraint(id, |c| c.base().user_data).unwrap())
        };
        let mut guard = manager.lock_all();
        let list = std::sync::Arc::new(std::mem::take(&mut *guard));
        let job = {
            let list = list.clone();
            thread::spawn(move || solve(&list, 0))
        };
        solve(&list, 1);
        job.join().unwrap();
        *guard = std::sync::Arc::into_inner(list).unwrap();
        drop(guard);
        assert!([0, 2].contains(&user.join().unwrap()));
        let list = manager.lock_all();
        ids.iter().for_each(|&id| assert_eq!(list.with_constraint(id, |c| c.base().user_data), Some(2)));
    });
}
