// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Compares the code with the results of the Lean models in `proofs/`. The format is described in `Vectors.lean`.

use rustyjolt_core::sync::{AtomicU32, Ordering::Relaxed};
use rustyjolt_geometry::AABox;
use rustyjolt_math::{LARGE_FLOAT, Mat44, Quat, RVec3, Vec3, atan2};
use rustyjolt_physics::*;
use std::sync::Arc;

fn numbers(text: &str) -> Vec<u32> {
    text.split_whitespace().map(|n| n.parse().unwrap()).collect()
}

#[test]
fn large_island_splitter_is_equal_to_the_model() {
    let text = include_str!("../../../proofs/vectors/large_island_splitter.txt");
    let mut num_cases = 0;
    for case in text.split("case ").skip(1) {
        let mut lines = case.lines();
        let [batch_size, num_contacts, before] = numbers(lines.next().unwrap())[..] else { panic!("wrong line") };
        let items: Vec<([Option<u32>; 2], bool)> = lines.next().unwrap()["items ".len()..]
            .split(' ')
            .map(|item| {
                let (body1, body2) = item.trim_end_matches('!').split_once(',').unwrap();
                ([body1, body2].map(|body| body.parse().ok()), item.ends_with('!'))
            })
            .collect();
        let splits = numbers(&lines.next().unwrap()["splits ".len()..]);

        // All bodies are in one island. A larger island of one more body and `before` contacts can come first
        let num_bodies = items.iter().flat_map(|(bodies, _)| bodies).flatten().max().unwrap() + 1;
        let builder = IslandBuilder::new(num_bodies + 1, num_contacts + before);
        (1..num_bodies).for_each(|body| builder.link_bodies(0, body));
        (0..num_contacts).for_each(|contact| builder.link_contact(contact, 0));
        (0..before).for_each(|contact| builder.link_contact(num_contacts + contact, num_bodies));
        let links = vec![0; items.len() - num_contacts as usize];
        let islands = builder.finalize(0..num_bodies + 1, &links, num_contacts + before);
        let splitter = LargeIslandSplitter::new(&islands, num_bodies + 1, batch_size);
        let island = u32::from(before > 0);
        assert!(splitter.is_large_island(island));

        let masks = splitter.masks();
        let assigned: Vec<(u32, u32)> = (0..)
            .zip(&items)
            .map(|(i, &([body1, body2], non_parallel))| {
                let split = if non_parallel {
                    masks.assign_to_non_parallel_split(body1.or(body2))
                } else {
                    masks.assign_split(body1, body2)
                };
                (i, split)
            })
            .collect();
        assert_eq!(assigned.iter().map(|&(_, split)| split).collect::<Vec<_>>(), splits);

        let (contacts, constraints) = assigned.split_at(num_contacts as usize);
        splitter.split_island(island, contacts, constraints, 1, 0, 0);
        // The batch of the first island is never ready, so all others are of the second
        let first_island = (before > 0).then(|| {
            splitter.split_island(0, &(0..before).map(|contact| (contact, 31)).collect::<Vec<_>>(), &[], 1, 0, 0);
            splitter.fetch_next_batch()
        });
        // The warm start and one iteration
        for iteration in 0..2 {
            for line in lines.clone() {
                let Fetch::Batch(batch) = splitter.fetch_next_batch() else { panic!("no batch for {line}") };
                let mut parts = line["batch ".len()..].split('|').map(numbers);
                let load = |indices: &[AtomicU32]| indices.iter().map(|i| i.load(Relaxed)).collect::<Vec<_>>();
                assert_eq!(batch.iteration, iteration);
                assert_eq!(vec![batch.batch], parts.next().unwrap());
                assert!(batch.batch < splitter.max_batches());
                assert_eq!(load(batch.constraints), parts.next().unwrap());
                assert_eq!(load(batch.contacts), parts.next().unwrap());
                let _ = splitter.mark_batch_processed(batch);
            }
        }
        assert_eq!(matches!(splitter.fetch_next_batch(), Fetch::Done), first_island.is_none());
        num_cases += 1;
    }
    assert_eq!(num_cases, 17);
}

#[test]
fn islands_are_equal_to_the_model() {
    let mut lines = include_str!("../../../proofs/vectors/islands.txt").lines();
    let mut num_cases = 0;
    while let Some(case) = lines.next() {
        let num_bodies = numbers(&case["case ".len()..])[0];
        let builder = IslandBuilder::new(num_bodies, 0);
        for link in lines.next().unwrap().split(' ').skip(1) {
            let (body1, body2) = link.split_once(',').unwrap();
            builder.link_bodies(body1.parse().unwrap(), body2.parse().unwrap());
        }
        let islands = builder.finalize(0..num_bodies, &[], 0);
        let bodies: Vec<_> = (0..islands.len()).map(|island| islands.bodies(island).to_vec()).collect();
        let expected = &lines.next().unwrap()["islands ".len()..];
        assert_eq!(bodies, expected.split('|').map(numbers).collect::<Vec<_>>());
        num_cases += 1;
    }
    assert_eq!(num_cases, 7);
}

fn aabox(text: &str) -> AABox {
    let v: Vec<f32> = text.split(',').map(|v| v.parse().unwrap()).collect();
    AABox::new(Vec3::new(v[0], v[1], v[2]), Vec3::new(v[3], v[4], v[5]))
}

/// The same text as `treeText` in `Vectors.lean`.
fn tree_text(nodes: &[[u32; 31]], id: u32) -> String {
    if id & BodyID::BROAD_PHASE_BIT == 0 {
        return BodyID::new(id).get_index().to_string();
    }
    let node = nodes.iter().find(|node| node[0] | BodyID::BROAD_PHASE_BIT == id).unwrap();
    let children = (0..4).map(|i| {
        let bounds = [0, 1, 2, 3, 4, 5].map(|corner| f32::from_bits(node[7 + 4 * corner + i]));
        let empty = bounds == [LARGE_FLOAT, LARGE_FLOAT, LARGE_FLOAT, -LARGE_FLOAT, -LARGE_FLOAT, -LARGE_FLOAT];
        let child = if node[3 + i] == !0 { "-".to_string() } else { tree_text(nodes, node[3 + i]) };
        let bounds = bounds.map(|v| (v as i64).to_string()).join(",");
        if empty && child == "-" { child } else { format!("{bounds}:{child}") }
    });
    format!("({}{})", if node[2] != 0 { "*" } else { "" }, children.collect::<Vec<_>>().join(" "))
}

#[test]
fn quad_trees_are_equal_to_the_model() {
    let (mut num_cases, mut num_trees) = (0, 0);
    for case in include_str!("../../../proofs/vectors/quad_tree.txt").split("case ").skip(1) {
        let mut lines = case.lines();
        let num_bodies: u32 = lines.next().unwrap().parse().unwrap();
        let arrays = BodyArrays::new(num_bodies);
        let tracking: Vec<_> = (0..num_bodies).map(|_| Tracking::default()).collect();
        for (body, tracking) in (0..).zip(&tracking) {
            arrays.set_layers(body, ObjectLayer(0), BroadPhaseLayer(0));
            tracking.set_layers(BroadPhaseLayer(0), ObjectLayer(0));
        }
        let tree = QuadTree::new(Arc::new(QuadTree::new_allocator(4 * num_bodies)));
        let id = |body: &str| BodyID::with_sequence_number(body.parse().unwrap(), 0);
        for line in lines {
            let (action, rest) = line.split_once(' ').unwrap();
            let set_bounds = |body: &str| {
                let (body, bounds) = body.split_once(':').unwrap();
                arrays.set_bounds(body.parse().unwrap(), &aabox(bounds));
                id(body)
            };
            match action {
                "+" => {
                    let mut ids: Vec<_> = rest.split(' ').map(set_bounds).collect();
                    let state = tree.add_bodies_prepare(&arrays, &tracking, &mut ids).unwrap();
                    tree.add_bodies_finalize(&tracking, ids.len() as u32, state).unwrap();
                }
                ">" => tree.notify_bodies_aabb_changed(&arrays, &tracking, &[set_bounds(rest)]),
                "-" => tree.remove_bodies(&tracking, &[id(rest)]),
                "u" => {
                    tree.discard_old_tree();
                    let state = tree.update_prepare(&arrays, &tracking, rest == "0").unwrap();
                    tree.update_finalize(&arrays, &tracking, state);
                }
                "?" => {
                    let mut found = rest.split(' ');
                    let mut hits = AllHitCollisionCollector::<BodyID, CollisionCollectorTraitsCollideShape>::default();
                    tree.collide_aabox(&aabox(found.next().unwrap()), &mut hits, &(), &tracking);
                    assert_eq!(hits.hits, found.map(id).collect::<Vec<_>>());
                }
                _ => {
                    let nodes = tree.dump();
                    let root = nodes[0][0] | BodyID::BROAD_PHASE_BIT;
                    assert_eq!((action, tree_text(&nodes, root).as_str()), ("=", rest));
                    num_trees += 1;
                }
            }
        }
        num_cases += 1;
    }
    assert_eq!((num_cases, num_trees), (6, 37));
}

struct Layers;

impl BroadPhaseLayerInterface for Layers {
    fn get_num_broad_phase_layers(&self) -> u32 {
        1
    }

    fn get_broad_phase_layer(&self, _: ObjectLayer) -> BroadPhaseLayer {
        BroadPhaseLayer(0)
    }
}

fn body(motion_type: EMotionType, rotation: Quat) -> Body {
    let shape = SphereShape::new(1.0, None).unwrap();
    let settings = BodyCreationSettings::new(shape, RVec3::zero(), rotation, motion_type, ObjectLayer::default());
    Body::new(&settings, &Layers).unwrap()
}

/// The objects are a body, a constraint, a body and so on.
fn solver_steps(defaults: &[u32], overrides: &[u32]) -> [u32; 2] {
    let settings =
        PhysicsSettings { num_velocity_steps: defaults[0], num_position_steps: defaults[1], ..Default::default() };
    let mut steps = CalculateSolverSteps::new(&settings);
    for (i, n) in overrides.chunks(2).enumerate() {
        if i % 2 == 0 {
            let mut body = body(EMotionType::Dynamic, Quat::identity());
            body.as_mut().set_num_velocity_steps_override(n[0]);
            body.as_mut().set_num_position_steps_override(n[1]);
            steps.add_body(body.as_ref());
        } else {
            let mut base = ConstraintBase::new(&ConstraintSettingsBase::default());
            (base.num_velocity_steps_override, base.num_position_steps_override) = (n[0] as u8, n[1] as u8);
            steps.add_constraint(&base);
        }
    }
    steps.finalize();
    [steps.get_num_velocity_steps(), steps.get_num_position_steps()]
}

/// The model has no rounding, so the numbers are not equal.
#[test]
fn constraint_parts_are_near_the_model() {
    enum Part {
        Axis(AxisConstraintPart, Vec3),
        Point(PointConstraintPart),
    }
    let vector = |v: &[f64]| Vec3::new(v[0] as f32, v[1] as f32, v[2] as f32);
    let billionths =
        |text: &str| text.split_whitespace().map(|n| n.parse::<f64>().unwrap() / 1.0e9).collect::<Vec<_>>();
    let (mut num_steps, mut num_parts, mut max_error) = (0, 0, 0.0);
    let mut lines = include_str!("../../../proofs/vectors/constraints.txt").lines().peekable();
    while let Some(line) = lines.next() {
        let (name, input) = line.split_once(' ').unwrap();
        if name == "steps" {
            let (input, expected) = input.split_once(" = ").unwrap();
            let (defaults, overrides) = input.split_once(" |").unwrap();
            assert_eq!(solver_steps(&numbers(defaults), &numbers(overrides)).to_vec(), numbers(expected), "{line}");
            num_steps += 1;
            continue;
        }
        let input = billionths(input);
        let rotations = [Quat::new(0.6, 0.0, 0.0, 0.8), Quat::new(0.0, 0.0, 5.0 / 13.0, 12.0 / 13.0)];
        let mut bodies = [0, 1].map(|i| {
            let moves = input[8 + 6 * i..14 + 6 * i].iter().any(|&v| v != 0.0);
            let motion_type = match (input[i] != 0.0, moves) {
                (true, _) => EMotionType::Dynamic,
                (false, true) => EMotionType::Kinematic,
                (false, false) => EMotionType::Static,
            };
            let mut body = body(motion_type, rotations[i]);
            if input[i] != 0.0 {
                let mut body = body.as_mut();
                body.set_inverse_mass(input[i] as f32);
                body.set_inverse_inertia(vector(&input[2 + 3 * i..]), Quat::identity());
            }
            body
        });
        let [body1, body2] = &mut bodies;
        let (body1, body2) = (body1.as_mut(), body2.as_mut());
        let bodies = [body1.as_step(), body2.as_step()];
        for (i, body) in bodies.iter().enumerate().filter(|(_, body)| !body.is_static()) {
            body.set_linear_velocity(vector(&input[8 + 6 * i..]));
            body.set_angular_velocity(vector(&input[11 + 6 * i..]));
        }
        let (r1, r2) = (vector(&input[20..]), vector(&input[23..]));
        let mut part = if name == "axis" {
            let (mut part, axis) = (AxisConstraintPart::default(), vector(&input[26..]));
            let [dt, bias, c, stiffness, damping] = [29, 30, 31, 32, 33].map(|i| input[i] as f32);
            part.calculate_constraint_properties_with_stiffness_and_damping(
                dt, &bodies, r1, r2, axis, bias, c, stiffness, damping,
            );
            Part::Axis(part, axis)
        } else {
            let mut part = PointConstraintPart::default();
            let [rotation1, rotation2] = rotations.map(Mat44::rotation);
            part.calculate_constraint_properties(&bodies, rotation1, r1, rotation2, r2);
            Part::Point(part)
        };
        let mut velocities = VelocityPair::load(&bodies);
        while let Some(line) = lines.next_if(|line| line.starts_with("warm") || line.starts_with("solve")) {
            let (action, expected) = line.split_once(" =").unwrap();
            let (action, input) = action.split_once(' ').unwrap_or((action, ""));
            let input = billionths(input);
            match (&mut part, action) {
                (Part::Axis(part, axis), "warm") => part.warm_start(&mut velocities, *axis, input[0] as f32),
                (Part::Axis(part, axis), _) => {
                    part.solve_velocity_constraint(&mut velocities, *axis, input[0] as f32, input[1] as f32);
                }
                (Part::Point(part), "warm") => part.warm_start(&mut velocities, input[0] as f32),
                (Part::Point(part), _) => {
                    part.solve_velocity_constraint(&mut velocities);
                }
            }
            velocities.store(&bodies);
            let mut result = match &part {
                Part::Axis(part, _) => vec![part.get_total_lambda()],
                Part::Point(part) => (0..3).map(|i| part.get_total_lambda()[i]).collect(),
            };
            for body in &bodies {
                for v in [body.get_linear_velocity(), body.get_angular_velocity()] {
                    result.extend((0..3).map(|i| v[i]));
                }
            }
            let expected = billionths(expected);
            assert_eq!(result.len(), expected.len());
            for (result, expected) in result.into_iter().zip(expected) {
                let error = (f64::from(result) - expected).abs();
                assert!(error < 1.0e-5, "{name} {num_parts}: {result} is not {expected}, {line}");
                max_error = if error > max_error { error } else { max_error };
            }
        }
        num_parts += 1;
    }
    println!("largest error: {max_error:e}");
    assert_eq!((num_steps, num_parts), (12, 48));
}

/// A number of a vector, whose type depends on the precision.
fn number(v: impl Into<f64>) -> f64 {
    v.into()
}

/// The move and the turn of each body in one position step. `v` is the input that `limits` in `Vectors.lean` describes.
fn position_step(name: &str, v: &[f64]) -> Vec<f64> {
    let vector = |i: usize| Vec3::new(v[i] as f32, v[i + 1] as f32, v[i + 2] as f32);
    let rotations = [Quat::new(0.6, 0.0, 0.0, 0.8), Quat::new(0.0, 0.0, 5.0 / 13.0, 12.0 / 13.0)];
    let mut bodies = [0, 1].map(|i| {
        let is_dynamic = v[i] != 0.0;
        let mut body = body(if is_dynamic { EMotionType::Dynamic } else { EMotionType::Static }, rotations[i]);
        if is_dynamic {
            body.as_mut().set_inverse_mass(v[i] as f32);
            body.as_mut().set_inverse_inertia(vector(2 + 3 * i), Quat::identity());
        }
        body
    });
    let [body1, body2] = &mut bodies;
    let (body1, body2) = (body1.as_mut(), body2.as_mut());
    let bodies = &[body1.as_step(), body2.as_step()];
    let [r1, r2, n1, n2] = [8, 11, 14, 17].map(vector);
    let [ratio, c, baumgarte] = [20, 21, 22].map(|i| v[i] as f32);
    let [rotation1, rotation2] = rotations.map(Mat44::rotation);
    match name {
        "axis" => {
            let mut part = AxisConstraintPart::default();
            part.calculate_constraint_properties(bodies, r1, r2, n1, 0.0);
            part.solve_position_constraint(bodies, n1, c, baumgarte);
        }
        "angle" => {
            let mut part = AngleConstraintPart::default();
            part.calculate_constraint_properties(bodies, n1, 0.0);
            part.solve_position_constraint(bodies, c, baumgarte);
        }
        "point" => {
            let mut part = PointConstraintPart::default();
            let [local1, local2] = [rotations[0].conjugated() * r1, rotations[1].conjugated() * r2];
            part.calculate_constraint_properties(bodies, rotation1, local1, rotation2, local2);
            part.solve_position_constraint(bodies, baumgarte);
        }
        "rotation" => {
            let mut part = RotationEulerConstraintPart::default();
            part.calculate_constraint_properties(bodies, rotation1, rotation2);
            let half = 0.5 * r1;
            let error = Quat::new(half[0], half[1], half[2], (1.0 - half.length_sq()).sqrt());
            part.solve_position_constraint(bodies, rotations[1].conjugated() * error * rotations[0], baumgarte);
        }
        "independent" => {
            let mut part = IndependentAxisConstraintPart::default();
            part.calculate_constraint_properties(bodies, r1, n1, r2, n2, ratio);
            part.solve_position_constraint(bodies, n1, n2, ratio, c, baumgarte);
        }
        "gear" => {
            let mut part = GearConstraintPart::default();
            part.calculate_constraint_properties(bodies, n1, n2, ratio);
            part.solve_position_constraint(bodies, c, baumgarte);
        }
        _ => {
            let mut part = RackAndPinionConstraintPart::default();
            part.calculate_constraint_properties(bodies, n1, n2, ratio);
            part.solve_position_constraint(bodies, c, baumgarte);
        }
    }
    let mut result = Vec::new();
    for (body, rotation) in bodies.iter().zip(rotations) {
        let position = body.get_center_of_mass_position();
        result.extend((0..3).map(|i| number(position[i])));
        let turn = (body.get_rotation() * rotation.conjugated()).ensure_w_positive();
        let sin = number(turn.get_xyz().length());
        let scale = if sin == 0.0 { 0.0 } else { 2.0 * number(atan2(turn.get_xyz().length(), turn.get_w())) / sin };
        result.extend((0..3).map(|i| number(turn.get_xyz()[i]) * scale));
    }
    result
}

/// The bits and the clamped twist and swing.
fn clamp_swing_twist(v: &[f64]) -> Vec<f64> {
    let angle = |i: usize| 2.0 * atan2(v[2 * i] as f32, v[2 * i + 1] as f32);
    let mut part = SwingTwistConstraintPart::default();
    part.set_limits(angle(0), angle(1), angle(2), angle(3), angle(4), angle(5));
    let [x, twist_w, y, z, swing_w] = [12, 13, 14, 15, 16].map(|i| v[i] as f32);
    let (mut twist, mut swing) = (Quat::new(x, 0.0, 0.0, twist_w), Quat::new(0.0, y, z, swing_w));
    let bits = part.clamp_swing_twist(&mut swing, &mut twist);
    vec![
        bits.into(),
        twist.get_x().into(),
        twist.get_w().into(),
        swing.get_y().into(),
        swing.get_z().into(),
        swing.get_w().into(),
    ]
}

/// The model has no rounding, so the numbers are not equal.
#[test]
fn position_steps_and_swing_twist_limits_are_near_the_model() {
    let (mut num_clamps, mut num_steps, mut max_error) = (0, 0, 0.0);
    for line in include_str!("../../../proofs/vectors/limits.txt").lines() {
        let (name, rest) = line.split_once(' ').unwrap();
        let (input, expected) = rest.split_once(" = ").unwrap();
        let numbers = |text: &str| text.split(' ').map(|n| n.parse::<f64>().unwrap() / 1.0e9).collect::<Vec<_>>();
        let (input, mut expected) = (numbers(input), numbers(expected));
        let result = if name == "clamp" {
            num_clamps += 1;
            expected[0] = (expected[0] * 1.0e9).round();
            clamp_swing_twist(&input)
        } else {
            num_steps += 1;
            position_step(name, &input)
        };
        assert_eq!(result.len(), expected.len());
        for (result, expected) in result.iter().zip(&expected) {
            let error = (result - expected).abs();
            assert!(error < 1.0e-5, "{result} is not {expected}, {line}");
            max_error = if error > max_error { error } else { max_error };
        }
    }
    println!("largest error: {max_error:e}");
    assert_eq!((num_clamps, num_steps), (70, 42));
}
