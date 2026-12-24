// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The manager of the constraints, with a constraint of this file.

use rustyjolt_core::{
    quick_sort,
    sync::{AtomicBool, AtomicU32, Ordering::Relaxed},
};
use rustyjolt_math::{Mat44, Quat, RVec3, Vec3};
use rustyjolt_physics::{physics_lock::PhysicsLockContext, *};
use rustyjolt_stream::*;
use rustyjolt_testkit::Random;
use std::any::Any;
use std::io::{ErrorKind, Result, Write};
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::sync::{Arc, Mutex, mpsc};
use std::thread;
use std::time::Duration;

const WORLD: BodyID = BodyID::INVALID;

#[derive(Clone, Default)]
struct PullSettings {
    base: TwoBodyConstraintSettingsBase,
    factor: f32,
}

rtti!(PullSettings, "PullSettings": dyn ConstraintSettings, dyn TwoBodyConstraintSettings {
    ..base, "mFactor": factor
});

impl ConstraintSettings for PullSettings {
    fn base(&self) -> &ConstraintSettingsBase {
        &self.base.base
    }

    fn base_mut(&mut self) -> &mut ConstraintSettingsBase {
        &mut self.base.base
    }

    fn save_binary_state(&self, stream: &mut dyn Write) -> Result<()> {
        self.base().save_binary_state(self.get_rtti().get_hash(), stream)?;
        self.factor.save_binary_state(stream)
    }

    fn restore_binary_state(&mut self, stream: &mut StreamIn) -> Result<()> {
        self.base_mut().restore_binary_state(stream)?;
        self.factor.restore_binary_state(stream)
    }
}

impl TwoBodyConstraintSettings for PullSettings {
    fn create(&self, body1: BodyRef, body2: BodyRef) -> Box<dyn TwoBodyConstraint> {
        Box::new(Pull::new(self, [body1.get_id(), body2.get_id()]))
    }

    fn clone_settings(&self) -> Arc<dyn TwoBodyConstraintSettings> {
        Arc::new(self.clone())
    }
}

/// Makes the velocities of two bodies more equal. The result depends on the order of the constraints.
struct Pull {
    base: ConstraintBase,
    bodies: [BodyID; 2],
    factor: f32,
    impulse: Vec3,
    /// The calls of the solver: the user data of each constraint.
    log: Option<Arc<Mutex<Vec<u64>>>>,
}

impl Pull {
    fn new(settings: &PullSettings, bodies: [BodyID; 2]) -> Self {
        let base = ConstraintBase::new(settings.base());
        Self { base, bodies, factor: settings.factor, impulse: Vec3::zero(), log: None }
    }

    /// A constraint with a number and a priority.
    fn boxed(number: u64, priority: u32, bodies: [BodyID; 2]) -> Box<dyn Constraint> {
        let mut pull = Self::new(&PullSettings { factor: 0.3, ..Default::default() }, bodies);
        pull.base.user_data = number;
        pull.base.constraint_priority = priority;
        Box::new(pull)
    }

    fn apply(&self, bodies: Bodies, impulse: Vec3) {
        for (id, sign) in self.bodies.into_iter().zip([-1.0, 1.0]) {
            let body = bodies.get_or_fixed_to_world(id);
            if body.is_dynamic() {
                body.set_linear_velocity(body.get_linear_velocity() + impulse * sign);
            }
        }
    }

    fn called(&self) -> bool {
        self.log.iter().for_each(|log| log.lock().unwrap().push(self.base.user_data));
        self.base.user_data == 2
    }
}

impl Constraint for Pull {
    fn base(&self) -> &ConstraintBase {
        &self.base
    }

    fn base_mut(&mut self) -> &mut ConstraintBase {
        &mut self.base
    }

    fn get_type(&self) -> EConstraintType {
        EConstraintType::TwoBodyConstraint
    }

    fn get_sub_type(&self) -> EConstraintSubType {
        EConstraintSubType::User1
    }

    fn as_two_body_constraint(&self) -> Option<&dyn TwoBodyConstraint> {
        Some(self)
    }

    fn notify_shape_changed(&mut self, _: BodyID, _: Vec3) {}

    fn reset_warm_start(&mut self) {
        self.impulse = Vec3::zero();
    }

    fn is_active(&self, bodies: Bodies) -> bool {
        (self as &dyn TwoBodyConstraint).two_bodies_active(bodies)
    }

    fn setup_velocity_constraint(&mut self, _: Bodies, _: f32) {
        self.called();
    }

    fn warm_start_velocity_constraint(&mut self, bodies: Bodies, warm_start_impulse_ratio: f32) {
        self.called();
        self.impulse *= warm_start_impulse_ratio;
        self.apply(bodies, self.impulse);
    }

    fn solve_velocity_constraint(&mut self, bodies: Bodies, _: f32) -> bool {
        let [v1, v2] = self.bodies.map(|id| bodies.get_or_fixed_to_world(id).get_linear_velocity());
        let impulse = (v1 - v2) * self.factor;
        self.impulse += impulse;
        self.apply(bodies, impulse);
        self.called()
    }

    fn solve_position_constraint(&mut self, _: Bodies, _: f32, _: f32) -> bool {
        self.called()
    }

    fn build_islands(&self, builder: &IslandBuilder, bodies: Bodies, active_bodies: &ActiveBodies) -> u32 {
        (self as &dyn TwoBodyConstraint).build_islands_two_bodies(builder, bodies, active_bodies)
    }

    fn build_island_splits(&self, bodies: Bodies, masks: &SplitMasks) -> u32 {
        (self as &dyn TwoBodyConstraint).build_island_splits_two_bodies(bodies, masks)
    }

    fn save_state(&self, stream: &mut StateRecorder) -> Result<()> {
        self.base.save_state(stream)?;
        self.impulse.save_binary_state(stream)
    }

    fn restore_state(&mut self, stream: &mut StateRecorder) -> Result<()> {
        self.base.restore_state(stream)?;
        self.impulse.restore_binary_state(&mut StreamIn::without_factory(stream))
    }

    fn get_constraint_settings(&self) -> Option<Arc<dyn ConstraintSettings>> {
        let base = TwoBodyConstraintSettingsBase { base: self.base.to_constraint_settings() };
        Some(Arc::new(PullSettings { base, factor: self.factor }))
    }
}

impl TwoBodyConstraint for Pull {
    fn get_body1(&self) -> BodyID {
        self.bodies[0]
    }

    fn get_body2(&self) -> BodyID {
        self.bodies[1]
    }

    fn get_constraint_to_body1_matrix(&self) -> Mat44 {
        Mat44::identity()
    }

    fn get_constraint_to_body2_matrix(&self) -> Mat44 {
        Mat44::identity()
    }
}

fn layers() -> Arc<BroadPhaseLayerInterfaceTable> {
    Arc::new(BroadPhaseLayerInterfaceTable::new(1, 1))
}

fn body(motion_type: EMotionType, steps: [u32; 2]) -> Body {
    let shape = SphereShape::new(1.0, None).unwrap();
    let mut settings =
        BodyCreationSettings::new(shape, RVec3::zero(), Quat::identity(), motion_type, ObjectLayer::default());
    [settings.num_velocity_steps_override, settings.num_position_steps_override] = steps;
    Body::new(&settings, &*layers()).unwrap()
}

/// Bodies that are in the broad phase and sleep.
fn world(motion_types: impl ExactSizeIterator<Item = EMotionType>) -> (BodyManager, Vec<BodyID>) {
    let manager = BodyManager::new(motion_types.len() as u32, 0, layers());
    let add = |motion_type| {
        let id = manager.add_body(body(motion_type, [0; 2])).ok().unwrap();
        manager.arrays().set_flag(id.get_index(), body_flags::IS_IN_BROAD_PHASE, true);
        id
    };
    let ids = motion_types.map(add).collect();
    (manager, ids)
}

fn constraints() -> ConstraintManager {
    ConstraintManager::new(PhysicsLockContext::unique())
}

/// The numbers of the constraints in the order of the list.
fn numbers(manager: &ConstraintManager) -> Vec<u64> {
    let list = manager.lock_all();
    (0..list.len()).map(|i| list.lock(i).base().user_data).collect()
}

fn atomics(values: impl IntoIterator<Item = u32>) -> Vec<AtomicU32> {
    values.into_iter().map(AtomicU32::new).collect()
}

fn load(values: &[AtomicU32]) -> Vec<u32> {
    values.iter().map(|v| v.load(Relaxed)).collect()
}

#[test]
fn solver_steps() {
    let settings = PhysicsSettings { num_velocity_steps: 10, num_position_steps: 2, ..Default::default() };
    let steps = |settings: &PhysicsSettings, bodies: &[[u32; 2]], constraints: &[[u8; 2]]| {
        let mut steps = CalculateSolverSteps::new(settings);
        bodies.iter().for_each(|&n| steps.add_body(body(EMotionType::Dynamic, n).as_ref()));
        for &[num_velocity_steps_override, num_position_steps_override] in constraints {
            let base = ConstraintBase::new(&ConstraintSettingsBase::default());
            steps.add_constraint(&ConstraintBase { num_velocity_steps_override, num_position_steps_override, ..base });
        }
        steps.finalize();
        [steps.get_num_velocity_steps(), steps.get_num_position_steps()]
    };
    // Without an object that uses the default, the default does not count
    assert_eq!(steps(&settings, &[], &[]), [0, 0]);
    assert_eq!(steps(&settings, &[[0, 0]], &[]), [10, 2]);
    assert_eq!(steps(&settings, &[], &[[0, 0]]), [10, 2]);
    assert_eq!(steps(&settings, &[[3, 1]], &[]), [3, 1]);
    assert_eq!(steps(&settings, &[[3, 1]], &[[4, 0]]), [4, 2]);
    assert_eq!(steps(&settings, &[[3, 0]], &[[0, 7]]), [10, 7]);
    assert_eq!(steps(&settings, &[[0, 0], [255, 1]], &[[20, 255]]), [255, 255]);
    let no_steps = PhysicsSettings { num_velocity_steps: 0, num_position_steps: 0, ..settings };
    assert_eq!(steps(&no_steps, &[[0, 0]], &[[0, 0]]), [0, 0]);
    assert_eq!(steps(&no_steps, &[[0, 0]], &[[0, 1]]), [0, 1]);

    let mut steps = CalculateSolverSteps::new(&settings);
    (0..3).for_each(|_| steps.mark_on_contact_solved_callback());
    assert_eq!(steps.get_num_on_contact_solved_callbacks(), 3);
}

/// The last constraint takes the place of one that is removed, one after the other.
#[test]
fn add_and_remove() {
    let manager = constraints();
    assert!(manager.add(Vec::new()).is_empty());
    let ids = manager.add((0..8).map(|i| Pull::boxed(i, 0, [WORLD; 2])).collect());
    assert_eq!(manager.get_constraints(), ids);

    let removed = manager.remove(&[ids[1], ids[7], ids[0], ids[1], ids[5]]);
    let removed: Vec<_> = removed.iter().map(|c| c.as_ref().map(|c| c.base().user_data)).collect();
    // [0 7 2 3 4 5 6], [0 6 2 3 4 5], [5 6 2 3 4], [4 6 2 3]
    assert_eq!(removed, [Some(1), Some(7), Some(0), None, Some(5)]);
    assert_eq!(numbers(&manager), [4, 6, 2, 3]);
    assert_eq!(manager.get_constraints(), [ids[4], ids[6], ids[2], ids[3]]);
    assert_eq!(manager.get_num_constraints(), 4);

    // An ID is not used again
    let new = manager.add(vec![Pull::boxed(8, 0, [WORLD; 2])]);
    assert!(!ids.contains(&new[0]));
    let number = |id| manager.lock_all().with_constraint(id, |c| c.base().user_data);
    assert_eq!([ids[1], ids[4], ids[3], new[0]].map(number), [None, Some(4), Some(3), Some(8)]);

    assert_eq!(manager.remove(&manager.get_constraints()).iter().flatten().count(), 5);
    assert_eq!((manager.get_num_constraints(), manager.lock_all().is_empty()), (0, true));
}

/// Random operations, compared with a list that searches.
#[test]
fn add_and_remove_many() {
    let mut random = Random::default();
    let manager = constraints();
    let mut expected: Vec<(ConstraintId, u64)> = Vec::new();
    let mut next = 0;
    for _ in 0..200 {
        let numbers_to_add: Vec<u64> = (next..).take(random.bits() as usize % 20).collect();
        next += numbers_to_add.len() as u64;
        let ids = manager.add(numbers_to_add.iter().map(|&n| Pull::boxed(n, 0, [WORLD; 2])).collect());
        expected.extend(ids.into_iter().zip(numbers_to_add));
        let mut to_remove = Vec::new();
        for _ in 0..random.bits() as usize % 20 {
            if !expected.is_empty() {
                to_remove.push(expected.swap_remove(random.bits() as usize % expected.len()).0);
            }
        }
        assert!(manager.remove(&to_remove).iter().all(|c| c.is_some()));
        assert_eq!(numbers(&manager), expected.iter().map(|e| e.1).collect::<Vec<_>>());
        assert_eq!(manager.get_constraints(), expected.iter().map(|e| e.0).collect::<Vec<_>>());
    }
}

#[test]
fn active_constraints_and_islands() {
    use EMotionType::{Dynamic, Kinematic, Static};
    let (manager, ids) = world([Static, Kinematic, Dynamic, Dynamic, Dynamic, Dynamic, Dynamic].into_iter());
    let [fixed, kinematic, a, b, c, d, sleeping] = ids[..] else { unreachable!() };
    let lock = manager.lock_all_bodies();
    let (bodies, active_bodies) = (lock.bodies(), manager.active_bodies());
    active_bodies.activate(bodies, &[c, a, kinematic]);

    let constraints = constraints();
    let pairs = [
        [fixed, sleeping],  // no body is active
        [a, b],             // activates b
        [kinematic, fixed], // no body is dynamic
        [c, WORLD],         //
        [kinematic, d],     // activates d, but there is no link
        [WORLD, WORLD],     //
        [a, c],             // disabled
        [kinematic, a],     //
        [b, a],             // both are active now
    ];
    constraints.add((0..).zip(pairs).map(|(i, pair)| Pull::boxed(i, 0, pair)).collect());
    let list = constraints.lock_all();
    list.lock(6).base_mut().enabled = false;

    // In two parts, as two jobs do it
    let mut active = list.get_active_constraints(0..4, bodies);
    assert!(list.get_active_constraints(4..4, bodies).is_empty());
    active.extend(list.get_active_constraints(4..list.len(), bodies));
    assert_eq!(active, [1, 3, 4, 7, 8]);

    let builder = IslandBuilder::new(bodies.arrays().len(), 0);
    let links = list.build_islands(&active, &builder, bodies, active_bodies);
    let place = |id: BodyID| bodies.get(id.get_index()).get_index_in_active_bodies_internal();
    assert_eq!([c, a, kinematic, b, d].map(place), [0, 1, 2, 3, 4]);
    assert_eq!([fixed, sleeping].map(place), [Body::INACTIVE_INDEX; 2]);
    // The first dynamic body
    assert_eq!(links, [a, c, d, a, b].map(place));

    let active_ids = active_bodies.get_active_bodies(EBodyType::RigidBody);
    let islands = builder.finalize(active_ids.iter().map(|id| id.get_index()), &links, 0);
    let island = |i| (islands.bodies(i).to_vec(), load(islands.constraints(i)));
    let index = |id: BodyID| id.get_index();
    assert_eq!(islands.len(), 4);
    assert_eq!(island(0), (vec![index(a), index(b)], vec![0, 3, 4]));
    let others = [(vec![index(c)], vec![1]), (vec![index(d)], vec![2]), (vec![index(kinematic)], vec![])];
    assert!(others.iter().all(|other| (1..4).any(|i| island(i) == *other)));

    // The first split without the dynamic bodies
    let large = IslandBuilder::new(5, 128);
    (0..128).for_each(|contact| large.link_contact(contact, 0));
    let splitter = LargeIslandSplitter::new(&large.finalize(0..5, &[], 128), 5, 32);
    let splits: Vec<u32> = active.iter().map(|&i| list.build_island_split(i, bodies, splitter.masks())).collect();
    assert_eq!(splits, [0, 0, 0, 1, 2]);
}

/// A disabled constraint can have a body that does not exist. An enabled one never uses another body with the same index.
#[test]
#[cfg_attr(panic = "abort", ignore = "catches a panic")]
fn destroyed_bodies() {
    let (manager, ids) = world([EMotionType::Dynamic; 2].into_iter());
    let constraints = constraints();
    constraints.add(vec![Pull::boxed(0, 0, [ids[0], ids[1]])]);
    let list = constraints.lock_all();
    list.lock(0).base_mut().enabled = false;
    manager.arrays().set_flag(1, body_flags::IS_IN_BROAD_PHASE, false);
    manager.destroy_bodies(&ids[1..]);
    let active = |list: &ConstraintList| list.get_active_constraints(0..1, manager.lock_all_bodies().bodies());
    assert!(active(&list).is_empty());
    list.lock(0).base_mut().enabled = true;
    assert!(panics(|| active(&list)));
    assert_eq!(manager.add_body(body(EMotionType::Dynamic, [0; 2])).ok().unwrap().get_index(), 1);
    assert!(panics(|| active(&list)));
}

#[test]
#[cfg_attr(panic = "abort", ignore = "catches a panic")]
fn islands_do_not_wake_a_kinematic_body() {
    let (manager, ids) = world([EMotionType::Kinematic, EMotionType::Dynamic].into_iter());
    let lock = manager.lock_all_bodies();
    let (bodies, active_bodies) = (lock.bodies(), manager.active_bodies());
    active_bodies.activate(bodies, &ids[1..]);
    let constraint = Pull::boxed(0, 0, [ids[0], ids[1]]);
    let build = || constraint.build_islands(&IslandBuilder::new(2, 0), bodies, active_bodies);
    assert_eq!(build(), 0);
    assert_eq!(active_bodies.get_active_bodies(EBodyType::RigidBody), ids[1..]);
    // A body that sleeps must not have a velocity
    manager.arrays().set_linear_velocity(0, Vec3::one());
    assert_eq!(panics(build), cfg!(debug_assertions));
}

#[test]
fn sorted_by_priority_and_place() {
    let manager = constraints();
    let mut random = Random::default();
    let priorities: Vec<u32> = (0..500).map(|_| [0, 1, 2, u32::MAX][random.bits() as usize % 4]).collect();
    manager.add((0..).zip(&priorities).map(|(i, &p)| Pull::boxed(i, p, [WORLD; 2])).collect());
    let list = manager.lock_all();
    // Not all are active, and an island has them in any order
    let active: Vec<u32> = (0..500).filter(|i| i % 3 != 0).collect();
    for len in [0, 1, 2, 31, 32, 33, active.len()] {
        let mut indices: Vec<u32> = (0..active.len() as u32).collect();
        (1..indices.len()).rev().for_each(|i| indices.swap(i, random.bits() as usize % (i + 1)));
        let indices = atomics(indices.into_iter().take(len));
        let mut expected: Vec<(u32, u32)> =
            load(&indices).iter().map(|&i| active[i as usize]).map(|i| (priorities[i as usize], i)).collect();
        quick_sort(&mut expected, |a, b| a < b);
        list.sort_constraints(&active, &indices);
        assert_eq!(load(&indices), expected.iter().map(|e| e.1).collect::<Vec<_>>());
    }
}

/// The sort uses the priority of the last setup, or of the last change by the user.
#[test]
fn priority_that_changes() {
    let (bodies, ids) = world([EMotionType::Dynamic; 2].into_iter());
    let lock = bodies.lock_all_bodies();
    let manager = constraints();
    let constraint_ids = manager.add((0..3).map(|i| Pull::boxed(i, 1, [ids[0], ids[1]])).collect());
    let list = manager.lock_all();
    let sorted = || {
        let indices = atomics(0..3);
        list.sort_constraints(&[0, 1, 2], &indices);
        load(&indices)
    };
    assert_eq!(sorted(), [0, 1, 2]);
    list.with_constraint(constraint_ids[0], |c| c.base_mut().constraint_priority = 2).unwrap();
    assert_eq!(sorted(), [1, 2, 0]);
    list.lock(2).base_mut().constraint_priority = 0;
    list.setup_velocity_constraints(&[2], lock.bodies(), 0.1);
    assert_eq!(sorted(), [2, 1, 0]);
}

/// The warm start scales the impulses of all three motors.
#[test]
fn warm_start_ratio_of_swing_twist_motors() {
    let (manager, ids) = world([EMotionType::Dynamic; 2].into_iter());
    let lock = manager.lock_all_bodies();
    let bodies = lock.bodies();
    let [body1, body2] = [0, 1].map(|i| bodies.get(ids[i].get_index()));
    let mut constraint = SwingTwistConstraint::new(body1, body2, &SwingTwistConstraintSettings::default());
    constraint.set_swing_motor_state(EMotorState::Velocity);
    constraint.set_twist_motor_state(EMotorState::Velocity);
    constraint.set_target_angular_velocity_cs(Vec3::new(1.0, 2.0, 3.0));
    constraint.setup_velocity_constraint(bodies, 0.1);
    constraint.solve_velocity_constraint(bodies, 0.1);
    let impulse = constraint.get_total_lambda_motor();
    assert!((0..3).all(|i| impulse[i] != 0.0), "{impulse:?}");
    constraint.warm_start_velocity_constraint(bodies, 0.25);
    assert_eq!(constraint.get_total_lambda_motor(), impulse * 0.25);
}

#[test]
fn solver_calls_all_in_order() {
    let (manager, ids) = world([EMotionType::Dynamic; 2].into_iter());
    let lock = manager.lock_all_bodies();
    let bodies = lock.bodies();
    let log = Arc::new(Mutex::new(Vec::new()));
    let constraints = constraints();
    let add = |number| {
        let mut constraint = Pull::boxed(number, 0, [ids[0], ids[1]]);
        (&mut *constraint as &mut dyn Any).downcast_mut::<Pull>().unwrap().log = Some(log.clone());
        constraint.base_mut().num_velocity_steps_override = 10 + number as u8;
        constraint
    };
    constraints.add((0..5).map(add).collect());
    let list = constraints.lock_all();
    let calls = || std::mem::take(&mut *log.lock().unwrap());

    list.setup_velocity_constraints(&[1, 2, 4], bodies, 0.1);
    assert_eq!(calls(), [1, 2, 4]);
    let mut batch = BatchConstraints::default();
    for order in [[3, 2, 0], [0, 3, 4]] {
        list.take_batch(&atomics(order), &mut batch);
        batch.iter_mut().for_each(|c| _ = c.solve_position_constraint(bodies, 0.1, 0.2));
        list.put_batch(&mut batch);
        assert_eq!(calls(), order.map(u64::from));
    }
    assert_eq!(batch.iter_mut().count(), 0);
}

/// A step takes the list out of the manager.
#[test]
fn reset_warm_start_of_all() {
    let manager = constraints();
    let settings = PullSettings::default();
    let new = || Box::new(Pull { impulse: Vec3::one(), ..Pull::new(&settings, [WORLD; 2]) }) as Box<dyn Constraint>;
    manager.add(vec![new(), new()]);
    let mut guard = manager.lock_all();
    let list = std::mem::take(&mut *guard);
    list.reset_warm_start();
    *guard = list;
    drop(guard);
    let mut state = StateRecorder::default();
    manager.save_state(&mut state, None).unwrap();
    assert!(state.get_data()[4..].chunks(17).all(|c| c[5..] == [0; 12]));
}

struct OnlyOdd;

impl StateRecorderFilter for OnlyOdd {
    fn should_save_constraint(&self, constraint: &dyn Constraint) -> bool {
        constraint.base().user_data % 2 == 1
    }
}

#[test]
fn save_and_restore_state() {
    let new = |impulse: f32| {
        let manager = constraints();
        let constraint = |i| {
            let settings = PullSettings::default();
            let mut pull = Pull { impulse: Vec3::replicate(impulse + i as f32), ..Pull::new(&settings, [WORLD; 2]) };
            pull.base.user_data = i;
            pull.base.enabled = i != 1;
            Box::new(pull) as Box<dyn Constraint>
        };
        manager.add((0..4).map(constraint).collect());
        manager
    };
    let save = |manager: &ConstraintManager, filter: Option<&dyn StateRecorderFilter>| {
        let mut state = StateRecorder::default();
        manager.save_state(&mut state, filter).unwrap();
        state
    };
    let bytes = |places: &[u32], impulse: f32| {
        let mut bytes = (places.len() as u32).to_le_bytes().to_vec();
        for &i in places {
            bytes.extend(i.to_le_bytes());
            bytes.push(u8::from(i != 1));
            (0..3).for_each(|_| bytes.extend((impulse + i as f32).to_le_bytes()));
        }
        bytes
    };
    let (first, second) = (new(1.0), new(20.0));
    let mut all = save(&first, None);
    assert_eq!(all.get_data(), bytes(&[0, 1, 2, 3], 1.0));
    assert!(all.is_equal(&save(&first, Some(&()))));
    let mut odd = save(&first, Some(&OnlyOdd));
    assert_eq!(odd.get_data(), bytes(&[1, 3], 1.0));
    assert_eq!(save(&constraints(), None).get_data(), [0; 4]);

    // A part, then all
    second.restore_state(&mut odd).unwrap();
    let mut expected = bytes(&[0, 1, 2, 3], 20.0);
    [1, 3].into_iter().for_each(|i| expected[4 + 17 * i..][..17].copy_from_slice(&all.get_data()[4 + 17 * i..][..17]));
    assert_eq!(save(&second, None).get_data(), expected);
    all.is_validating = true;
    assert_eq!(second.restore_state(&mut all).unwrap_err().kind(), ErrorKind::InvalidData);
    (all.is_validating, _) = (false, all.rewind());
    second.restore_state(&mut all).unwrap();
    assert!(save(&second, None).is_equal(&all));
    (all.is_validating, _) = (true, all.rewind());
    second.restore_state(&mut all).unwrap();

    // Validation finds another number of constraints
    second.remove(&second.get_constraints()[3..]);
    all.rewind();
    assert_eq!(second.restore_state(&mut all).unwrap_err().kind(), ErrorKind::InvalidData);

    // Damaged data
    let restore = |bytes: &[u8]| {
        let mut state = StateRecorder::default();
        state.write_all(bytes).unwrap();
        first.restore_state(&mut state).map_err(|e| e.kind())
    };
    let good = bytes(&[0, 1, 2, 3], 1.0);
    assert_eq!(restore(&good), Ok(()));
    (0..good.len()).for_each(|len| assert_eq!(restore(&good[..len]), Err(ErrorKind::UnexpectedEof), "{len}"));
    let damaged = |at: usize, byte: u8| {
        let mut bytes = good.clone();
        bytes[at] = byte;
        restore(&bytes)
    };
    assert_eq!(damaged(3, 255), Err(ErrorKind::UnexpectedEof)); // the number of constraints
    assert_eq!(damaged(4, 4), Err(ErrorKind::InvalidData)); // a place that does not exist
    assert_eq!(damaged(7, 255), Err(ErrorKind::InvalidData));
    assert_eq!(damaged(8, 2), Err(ErrorKind::InvalidData)); // not a bool
}

#[test]
fn settings() {
    let base = ConstraintSettingsBase {
        enabled: false,
        constraint_priority: 0x0102_0304,
        num_velocity_steps_override: 5,
        num_position_steps_override: 255,
        draw_constraint_size: 2.0,
        user_data: 77,
    };
    let settings = PullSettings { base: TwoBodyConstraintSettingsBase { base }, factor: 0.5 };
    let constraint = settings.create(Body::fixed_to_world(), Body::fixed_to_world());
    assert_eq!(constraint.get_type(), EConstraintType::TwoBodyConstraint);
    assert_eq!([constraint.get_body1(), constraint.get_body2()], [WORLD; 2]);
    let again = constraint.get_constraint_settings().unwrap();
    assert_eq!(format!("{:?}", again.base()), format!("{:?}", settings.base()));

    let mut bytes = Vec::new();
    again.save_binary_state(&mut bytes).unwrap();
    let mut expected = PullSettings::RTTI.get_hash().to_le_bytes().to_vec();
    expected.extend([0, 0, 0, 0, 64, 4, 3, 2, 1, 5, 0, 0, 0, 255, 0, 0, 0, 0, 0, 0, 63]);
    assert_eq!(bytes, expected);

    let mut factory = Factory::default();
    assert!(factory.register(PullSettings::RTTI) && factory.register(PhysicsMaterialSimple::RTTI));
    let restore = |bytes: &[u8]| {
        let mut bytes = bytes;
        restore_constraint_settings(&mut StreamIn::new(&mut bytes, &factory)).map_err(|e| e.kind())
    };
    let restored = restore(&bytes).ok().unwrap();
    assert_eq!((restored.base().user_data, restored.base().constraint_priority), (0, 0x0102_0304));
    let restored = dynamic_cast::<dyn TwoBodyConstraintSettings>(restored.as_object()).unwrap();
    assert_eq!(dynamic_cast::<PullSettings>(restored.as_object()).unwrap().factor, 0.5);
    (0..bytes.len()).for_each(|len| assert_eq!(restore(&bytes[..len]).err(), Some(ErrorKind::UnexpectedEof)));
    // A class that is not registered, and one of another kind
    assert_eq!(restore(&[1; 40]).err(), Some(ErrorKind::InvalidData));
    bytes[..4].copy_from_slice(&PhysicsMaterialSimple::RTTI.get_hash().to_le_bytes());
    assert_eq!(restore(&bytes).err(), Some(ErrorKind::InvalidData));
}

fn panics<R>(f: impl FnOnce() -> R) -> bool {
    catch_unwind(AssertUnwindSafe(f)).is_err()
}

#[test]
#[cfg_attr(panic = "abort", ignore = "catches a panic")]
fn a_constraint_twice_in_one_thread_panics() {
    let context = PhysicsLockContext::unique();
    let manager = ConstraintManager::new(context);
    let ids = manager.add((0..2).map(|i| Pull::boxed(i, 0, [WORLD; 2])).collect());
    let number = |list: &ConstraintList, id| list.with_constraint(id, |c| c.base().user_data);

    // As two step listeners that have the list
    let mut guard = manager.lock_all();
    let list = std::mem::take(&mut *guard);
    {
        let _step = context.enter_step();
        list.with_constraint(ids[0], |_| {
            assert!(panics(|| number(&list, ids[0])));
            assert_eq!(number(&list, ids[1]), Some(1));
        });
        assert!(panics(|| list.with_constraint(ids[0], |_| panic!())));
        assert_eq!(number(&list, ids[0]), Some(0));
        assert!(panics(|| manager.get_num_constraints()));
    }
    *guard = list;
    drop(guard);

    // Outside of a step the whole list is locked
    manager.lock_all().with_constraint(ids[0], |_| {
        assert!(panics(|| manager.lock_all().with_constraint(ids[1], |_| ())));
        assert!(panics(|| manager.remove(&ids)));
        // Another system is not locked
        assert_eq!(constraints().get_num_constraints(), 0);
    });
    assert_eq!(manager.get_num_constraints(), 2);
}

#[test]
#[cfg_attr(target_family = "wasm", ignore = "needs threads")]
fn another_thread_waits_for_the_constraint() {
    let manager = constraints();
    let id = manager.add(vec![Pull::boxed(0, 0, [WORLD; 2])])[0];
    let list = manager.lock_all();
    let list = &*list;
    let done = AtomicBool::new(false);
    let (started, start) = mpsc::channel();
    thread::scope(|s| {
        list.with_constraint(id, |constraint| {
            s.spawn(|| {
                started.send(()).unwrap();
                list.with_constraint(id, |c| assert_eq!(c.base().user_data, 5));
                done.store(true, Relaxed);
            });
            start.recv().unwrap();
            thread::sleep(Duration::from_millis(30));
            assert!(!done.load(Relaxed));
            constraint.base_mut().user_data = 5;
        });
    });
    assert!(done.into_inner());
}

/// Solves one large island and returns the velocities of all bodies and the state of the constraints.
fn solve(batch_size: u32, num_threads: u32) -> (Vec<[f32; 3]>, StateRecorder) {
    const BODIES: u32 = 400;
    let (manager, ids) = world((0..BODIES).map(|i| [EMotionType::Dynamic, EMotionType::Static][usize::from(i == 0)]));
    let lock = manager.lock_all_bodies();
    let bodies = lock.bodies();
    let mut random = Random::default();
    manager.active_bodies().activate(bodies, &ids);
    for id in &ids[1..] {
        let velocity = Vec3::new(random.range(-1.0, 1.0), random.range(-1.0, 1.0), random.range(-1.0, 1.0));
        bodies.get_step(id.get_index()).set_linear_velocity(velocity);
    }
    let constraints = constraints();
    let pair = |i: u32| [i % BODIES, random.bits() % BODIES].map(|i| ids[i as usize]);
    let pairs = (1..5 * BODIES).map(pair).filter(|[a, b]| a != b);
    constraints.add((0..).zip(pairs).map(|(i, pair)| Pull::boxed(i, i as u32 % 3, pair)).collect());

    let list = constraints.lock_all();
    let active = list.get_active_constraints(0..list.len(), bodies);
    let builder = IslandBuilder::new(BODIES, 0);
    let links = list.build_islands(&active, &builder, bodies, manager.active_bodies());
    let islands = builder.finalize(1..BODIES, &links, 0);
    let indices = islands.constraints(0);
    assert_eq!(indices.len() as u32, list.len());
    list.sort_constraints(&active, indices);
    let splitter = LargeIslandSplitter::new(&islands, BODIES - 1, batch_size);
    let splits: Vec<(u32, u32)> =
        load(indices).iter().map(|&i| (i, list.build_island_split(i, bodies, splitter.masks()))).collect();
    splitter.split_island(0, &[], &splits, 8, 0, 0);
    let max_batch = AtomicU32::new(0);
    let batches: Vec<_> = (0..splitter.max_batches()).map(|_| Mutex::<BatchConstraints>::default()).collect();
    thread::scope(|s| {
        for _ in 0..num_threads {
            s.spawn(|| {
                loop {
                    match splitter.fetch_next_batch() {
                        Fetch::Batch(batch) => {
                            let mut constraints = batches[batch.batch as usize].lock().unwrap();
                            if batch.iteration == 0 {
                                list.take_batch(batch.constraints, &mut constraints);
                                constraints.iter_mut().for_each(|c| c.warm_start_velocity_constraint(bodies, 1.0));
                            } else {
                                constraints.iter_mut().for_each(|c| _ = c.solve_velocity_constraint(bodies, 0.1));
                            }
                            if batch.is_last_iteration {
                                list.put_batch(&mut constraints);
                            }
                            drop(constraints);
                            max_batch.fetch_max(batch.constraints.len() as u32, Relaxed);
                            let _ = splitter.mark_batch_processed(batch);
                        }
                        Fetch::Waiting => thread::yield_now(),
                        Fetch::Done => break,
                    }
                }
            });
        }
    });
    assert!(max_batch.into_inner() >= batch_size, "no batch is full");
    drop(list);
    let mut state = StateRecorder::default();
    constraints.save_state(&mut state, None).unwrap();
    let velocity = |id: &BodyID| {
        let v = bodies.get(id.get_index()).get_linear_velocity();
        [v[0], v[1], v[2]]
    };
    (ids.iter().map(velocity).collect(), state)
}

#[test]
#[cfg_attr(target_family = "wasm", ignore = "needs threads")]
fn batch_size_and_threads_do_not_change_the_result() {
    let (velocities, state) = solve(16, 1);
    for (batch_size, num_threads) in [(16, 8), (32, 1), (32, 2), (32, 8), (32, 8), (1, 4), (100, 3)] {
        let (other_velocities, other_state) = solve(batch_size, num_threads);
        assert!(velocities == other_velocities && state.is_equal(&other_state), "{batch_size} {num_threads}");
    }
}
