// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Settings of soft bodies that are wrong, or that someone made to do harm. The solver has no errors, so
//! `SoftBodySharedSettings::validate` must refuse them.

use rustyjolt_math::*;
use rustyjolt_physics::soft_body::{
    DihedralBend, Edge, Face, InvBind, LRA, RodBendTwist, RodStretchShear, SkinWeight, Skinned,
    SoftBodyCreationSettings, SoftBodySharedSettings, SoftBodySharedSettingsVertex, Volume,
};
use rustyjolt_physics::*;
use rustyjolt_stream::*;
use rustyjolt_testkit::Random;
use std::io::Result;
use std::sync::Arc;

/// The end indices of a group: edges, LRA, rods, bend twist, dihedral, volume, skinned.
type Group = [u32; 7];

fn save(value: &impl BinaryState) -> Vec<u8> {
    let mut data = Vec::new();
    value.save_binary_state(&mut data).unwrap();
    data
}

/// Public code can set the groups and the normals only through a stream: they are restored into the settings.
fn with_groups(settings: &SoftBodySharedSettings, groups: &[Group], normals: &[u32]) -> SoftBodySharedSettings {
    let mut result = settings.clone();
    let data = save(settings);
    let size = |list: usize, element: usize| 4 + list * element;
    let mut at = size(settings.vertices.len(), 28) + size(settings.faces.len(), 16);
    at += size(settings.edge_constraints.len(), 16) + size(settings.dihedral_bend_constraints.len(), 24);
    at += size(settings.volume_constraints.len(), 24) + size(settings.skinned_constraints.len(), 52);
    let lra = size(settings.lra_constraints.len(), 12);
    let mut new = data[..at].to_vec();
    new.extend(save(&normals.to_vec()));
    new.extend(&data[at + 4..at + 4 + lra]);
    new.extend((groups.len() as u32).to_le_bytes());
    groups.iter().for_each(|group| new.extend(save(group)));
    new.extend(&data[at + 8 + lra..]);
    let mut reader = new.as_slice();
    result.restore_binary_state(&mut StreamIn::without_factory(&mut reader)).unwrap();
    assert!(reader.is_empty());
    result
}

/// Settings with two groups that run in parallel, of `a` and `b` vertices, and a last group that connects them. Each
/// group has all kinds of constraints.
struct Good {
    settings: SoftBodySharedSettings,
    groups: Vec<Group>,
    normals: Vec<u32>,
}

impl Good {
    fn new(a: u32, b: u32) -> Self {
        let mut s = SoftBodySharedSettings::default();
        s.materials = vec![Some(Arc::new(PhysicsMaterialSimple::default())), None];
        for v in 0..a + b {
            let position = Float3::new((v % 20) as f32, (v / 20) as f32, 0.0);
            let inv_mass = if v == 0 { 0.0 } else { 1.0 };
            s.vertices.push(SoftBodySharedSettingsVertex::new(position, Float3::default(), inv_mass));
        }
        s.faces = vec![Face::new(0, 1, 2, 0), Face::new(a, a + 1, a + 2, 1)];
        s.inv_bind_matrices = vec![InvBind::default(), InvBind::new(1, Mat44::identity())];
        let mut groups = Vec::new();
        for (start, size) in [(0, a), (a, b)] {
            s.edge_constraints.extend((start..start + size - 1).map(|v| Edge::new(v, v + 1, 0.0)));
            s.lra_constraints.push(LRA::new(start, start + 2, 2.0));
            let rod = s.rod_stretch_shear_constraints.len() as u32;
            for v in [start, start + 1] {
                let mut r = RodStretchShear::new(v, v + 1, 0.0);
                r.bishop = Quat::identity();
                s.rod_stretch_shear_constraints.push(r);
            }
            s.rod_bend_twist_constraints.push(RodBendTwist::new(rod, rod + 1, 0.0));
            s.dihedral_bend_constraints.push(DihedralBend::new(start, start + 1, start + 2, start + 3, 0.0));
            s.volume_constraints.push(Volume::new(start, start + 1, start + 2, start + 3, 0.0));
            s.skinned_constraints.push(skinned(start + 4));
            groups.push(ends(&s));
        }
        // The last group: constraints between the two others
        let last = a + b - 1;
        s.edge_constraints.push(Edge::new(0, last, 0.0));
        s.lra_constraints.push(LRA::new(0, last, 2.0));
        let mut r = RodStretchShear::new(a - 1, a, 0.0);
        r.bishop = Quat::identity();
        s.rod_stretch_shear_constraints.push(r);
        s.rod_bend_twist_constraints.push(RodBendTwist::new(0, 2, 0.0));
        s.dihedral_bend_constraints.push(DihedralBend::new(0, 1, a, a + 1, 0.0));
        s.volume_constraints.push(Volume::new(0, 1, a, a + 1, 0.0));
        s.skinned_constraints.push(skinned(last));
        groups.push(ends(&s));
        Self { settings: s, groups, normals: vec![0, 1] }
    }

    fn get(&self) -> SoftBodySharedSettings {
        with_groups(&self.settings, &self.groups, &self.normals)
    }

    fn check(&self) -> std::result::Result<(), String> {
        self.get().validate().map_err(|error| error.to_string())
    }
}

fn skinned(vertex: u32) -> Skinned {
    let mut s = Skinned::new(vertex, 1.0, 0.5, 1.0);
    s.weights[0] = SkinWeight::new(0, 0.5);
    s.weights[1] = SkinWeight::new(1, 0.5);
    s.normal_info = 2 << 24;
    s
}

fn ends(s: &SoftBodySharedSettings) -> Group {
    [
        s.edge_constraints.len(),
        s.lra_constraints.len(),
        s.rod_stretch_shear_constraints.len(),
        s.rod_bend_twist_constraints.len(),
        s.dihedral_bend_constraints.len(),
        s.volume_constraints.len(),
        s.skinned_constraints.len(),
    ]
    .map(|length| length as u32)
}

type Change = dyn Fn(&mut Good);

/// The first (in a parallel group) and the last (in the last group) element of a list.
fn both<T>(list: &mut [T], last: bool) -> &mut T {
    if last { list.last_mut().unwrap() } else { &mut list[0] }
}

/// Each index of each list, with one value too high.
#[test]
fn an_index_out_of_range_is_an_error() {
    assert_eq!(Good::new(200, 200).check(), Ok(()));
    let vertices = 400;
    let mut changes: Vec<(&str, Box<Change>)> = Vec::new();
    for last in [false, true] {
        for k in 0..3 {
            changes.push(("Face", Box::new(move |g| both(&mut g.settings.faces, last).vertex[k] = vertices)));
        }
        changes.push(("Face", Box::new(move |g| both(&mut g.settings.faces, last).material_index = 2)));
        for k in 0..2 {
            changes
                .push(("Edge", Box::new(move |g| both(&mut g.settings.edge_constraints, last).vertex[k] = vertices)));
            changes.push((
                "LRA constraint",
                Box::new(move |g| both(&mut g.settings.lra_constraints, last).vertex[k] = vertices),
            ));
            changes.push((
                "Rod stretch shear constraint",
                Box::new(move |g| both(&mut g.settings.rod_stretch_shear_constraints, last).vertex[k] = vertices),
            ));
            changes.push((
                "Rod bend twist constraint",
                Box::new(move |g| both(&mut g.settings.rod_bend_twist_constraints, last).rod[k] = 5),
            ));
            changes.push((
                "Skinned constraint ",
                Box::new(move |g| both(&mut g.settings.skinned_constraints, last).weights[k].inv_bind_index = 2),
            ));
        }
        for k in 0..4 {
            changes.push((
                "Dihedral bend constraint",
                Box::new(move |g| both(&mut g.settings.dihedral_bend_constraints, last).vertex[k] = vertices),
            ));
            changes.push((
                "Volume constraint",
                Box::new(move |g| both(&mut g.settings.volume_constraints, last).vertex[k] = vertices),
            ));
        }
        changes.push((
            "Skinned constraint ",
            Box::new(move |g| both(&mut g.settings.skinned_constraints, last).vertex = vertices),
        ));
        // 1 + 2 and 3 + 0 normals of 2
        for info in [1 | 2 << 24, 3] {
            changes.push((
                "Skinned constraint ",
                Box::new(move |g| both(&mut g.settings.skinned_constraints, last).normal_info = info),
            ));
        }
        changes.push(("Skinned constraint normal", Box::new(move |g| *both(&mut g.normals, last) = 2)));
    }
    changes.push(("No vertices", Box::new(|g| g.settings.vertices.clear())));
    for (index, (message, change)) in changes.iter().enumerate() {
        let mut good = Good::new(200, 200);
        change(&mut good);
        let error = good.check().unwrap_err();
        assert!(error.starts_with(message), "{index}: {error}");
    }
}

#[test]
fn an_index_that_is_not_used_can_be_wrong() {
    let mut good = Good::new(200, 200);
    let s = &mut good.settings.skinned_constraints[0];
    // The first weight of 0 ends the list
    s.weights[1] = SkinWeight::new(9, 0.0);
    s.weights[2] = SkinWeight::new(9, f32::NAN);
    // No normals
    s.normal_info = 2;
    assert_eq!(good.check(), Ok(()));
}

#[test]
fn the_last_index_is_good() {
    let mut good = Good::new(200, 200);
    let s = &mut good.settings;
    s.faces[1].vertex = [397, 398, 399];
    s.edge_constraints.last_mut().unwrap().vertex = [399, 399];
    s.rod_bend_twist_constraints.last_mut().unwrap().rod = [4, 4];
    s.skinned_constraints[2].weights[0].inv_bind_index = 1;
    s.skinned_constraints[2].normal_info = 1 | 1 << 24;
    assert_eq!(good.check(), Ok(()));
}

#[test]
fn a_number_that_the_solver_cannot_use_is_an_error() {
    const NAN: f32 = f32::NAN;
    const INF: f32 = f32::INFINITY;
    fn vertex(g: &mut Good) -> &mut SoftBodySharedSettingsVertex {
        &mut g.settings.vertices[399]
    }
    fn rod(g: &mut Good) -> &mut RodStretchShear {
        &mut g.settings.rod_stretch_shear_constraints[0]
    }
    let mut bad: Vec<(&str, Box<Change>)> = Vec::new();
    for v in [NAN, INF, -INF, 2.0e15, -2.0e15] {
        bad.push(("Vertex", Box::new(move |g| vertex(g).position.x = v)));
        bad.push(("Vertex", Box::new(move |g| vertex(g).position.y = v)));
        bad.push(("Vertex", Box::new(move |g| vertex(g).position.z = v)));
        bad.push(("Vertex", Box::new(move |g| vertex(g).velocity.x = v)));
        bad.push(("Vertex", Box::new(move |g| vertex(g).velocity.y = v)));
        bad.push(("Vertex", Box::new(move |g| vertex(g).velocity.z = v)));
    }
    // The last has an infinite mass
    for v in [NAN, INF, -1.0, -1.0e-30, 1.0e-40] {
        bad.push(("Vertex", Box::new(move |g| vertex(g).inv_mass = v)));
    }
    for v in [NAN, -1.0, -INF] {
        bad.push(("Edge", Box::new(move |g| g.settings.edge_constraints[0].compliance = v)));
        bad.push(("Dihedral", Box::new(move |g| g.settings.dihedral_bend_constraints[0].compliance = v)));
        bad.push(("Volume", Box::new(move |g| g.settings.volume_constraints[0].compliance = v)));
        bad.push(("Rod stretch", Box::new(move |g| rod(g).compliance = v)));
        bad.push(("Rod bend", Box::new(move |g| g.settings.rod_bend_twist_constraints[0].compliance = v)));
    }
    for v in [NAN, INF, -INF] {
        bad.push(("Edge", Box::new(move |g| g.settings.edge_constraints[0].rest_length = v)));
        bad.push(("Dihedral", Box::new(move |g| g.settings.dihedral_bend_constraints[0].initial_angle = v)));
        bad.push(("Volume", Box::new(move |g| g.settings.volume_constraints[0].six_rest_volume = v)));
        bad.push(("Skinned", Box::new(move |g| g.settings.skinned_constraints[0].weights[0].weight = v)));
        bad.push(("Skinned", Box::new(move |g| g.settings.skinned_constraints[0].back_stop_radius = v)));
        bad.push(("Rod stretch", Box::new(move |g| rod(g).length = v)));
        bad.push(("Rod stretch", Box::new(move |g| rod(g).inv_mass = v)));
    }
    bad.push(("Rod stretch", Box::new(|g| rod(g).inv_mass = -1.0)));
    bad.push(("Skinned", Box::new(|g| g.settings.skinned_constraints[0].max_distance = NAN)));
    bad.push(("Skinned", Box::new(|g| g.settings.skinned_constraints[0].back_stop_distance = NAN)));
    bad.push(("Skinned", Box::new(|g| g.settings.skinned_constraints[0].back_stop_distance = -INF)));
    bad.push(("LRA", Box::new(|g| g.settings.lra_constraints[0].max_distance = NAN)));
    // Not set by `calculate_rod_properties`, of a rod without a length, and not normalized
    for q in [Quat::zero(), Quat::new(NAN, NAN, NAN, NAN), Quat::new(0.0, 0.0, 0.0, 1.001)] {
        bad.push(("Rod stretch", Box::new(move |g| rod(g).bishop = q)));
    }
    for k in 0..4 {
        for v in [NAN, 1.001, -1.001] {
            bad.push((
                "Rod bend",
                Box::new(move |g| {
                    let mut q = [0.0; 4];
                    q[k] = v;
                    g.settings.rod_bend_twist_constraints[0].omega0 = Quat::new(q[0], q[1], q[2], q[3]);
                }),
            ));
        }
    }
    for column in 0..4 {
        for row in 0..4 {
            for v in [NAN, INF] {
                bad.push((
                    "Inverse bind",
                    Box::new(move |g| g.settings.inv_bind_matrices[1].inv_bind[(row, column)] = v),
                ));
            }
        }
    }
    for (index, (message, change)) in bad.iter().enumerate() {
        let mut good = Good::new(200, 200);
        change(&mut good);
        let error = good.check().unwrap_err();
        assert!(error.starts_with(message), "{index}: {error}");
    }
}

/// Values that C++ can make, and that the solver can use.
#[test]
fn unusual_numbers_are_good() {
    let mut good = Good::new(200, 200);
    let s = &mut good.settings;
    s.vertices[0].inv_mass = -0.0;
    s.vertices[1].position = Float3::new(1.0e15, -1.0e15, -0.0);
    s.vertices[1].velocity = Float3::new(-1.0e15, 1.0e15, 0.0);
    s.vertices[1].inv_mass = f32::MAX;
    s.faces[0] = Face::new(1, 1, 1, 1);
    s.edge_constraints[0] = Edge { vertex: [1, 1], rest_length: 0.0, compliance: f32::INFINITY };
    s.edge_constraints[1].compliance = f32::MAX;
    s.lra_constraints[0].max_distance = 0.0;
    s.lra_constraints[1].max_distance = f32::MAX;
    s.rod_stretch_shear_constraints[0].inv_mass = 0.0;
    s.rod_bend_twist_constraints[0].omega0 = Quat::zero();
    s.rod_bend_twist_constraints[1].omega0 = Quat::new(-1.0, 0.0, 0.0, 0.0);
    s.skinned_constraints[0] = Skinned::new(4, f32::MAX, f32::MAX, 40.0);
    s.skinned_constraints[1].max_distance = 0.0;
    assert_eq!(good.check(), Ok(()));
}

#[test]
fn groups_that_go_down_or_end_wrong_are_errors() {
    const DOWN: &str = "The end indices of the groups go down or past the end of a list";
    for list in 0..7 {
        let good = Good::new(200, 200);
        let length = good.groups[2][list];
        let error = |group: usize, end: u32| {
            let mut good = Good::new(200, 200);
            good.groups[group][list] = end;
            good.check().unwrap_err()
        };
        assert_eq!(error(1, good.groups[0][list] - 1), DOWN);
        assert_eq!(error(2, length + 1), DOWN);
        assert_eq!(error(2, u32::MAX), DOWN);
        assert_eq!(error(0, u32::MAX), DOWN);
        assert_eq!(error(2, length - 1), "The groups end before the end of a list");
    }
    let mut good = Good::new(200, 200);
    good.groups.pop();
    assert_eq!(good.check().unwrap_err(), "The groups end before the end of a list");
    good.groups.clear();
    assert_eq!(good.check().unwrap_err(), "`optimize` has not run");
    // New settings, and settings with only the last group
    let mut new = SoftBodySharedSettings::default();
    new.vertices.push(SoftBodySharedSettingsVertex::default());
    assert_eq!(new.validate().unwrap_err().to_string(), "`optimize` has not run");
    let mut good = Good::new(200, 200);
    good.groups.drain(..2);
    assert_eq!(good.check(), Ok(()));
}

#[test]
fn groups_that_overlap_are_errors() {
    // The second element of each list of the second group, so that it uses a vertex of the first
    let changes: [&Change; 6] = [
        &|g| g.settings.edge_constraints[199].vertex[1] = 199,
        &|g| g.settings.lra_constraints[1].vertex[0] = 0,
        &|g| g.settings.rod_stretch_shear_constraints[2].vertex[0] = 0,
        &|g| g.settings.dihedral_bend_constraints[1].vertex[3] = 0,
        &|g| g.settings.volume_constraints[1].vertex[3] = 0,
        &|g| g.settings.skinned_constraints[1].vertex = 0,
    ];
    for change in changes {
        let mut good = Good::new(200, 200);
        change(&mut good);
        assert_eq!(good.check().unwrap_err(), "Two parallel groups share a vertex");
    }
    // A rod of the other parallel group, or of the last group
    for (constraint, end, rod) in [(0, 0, 2), (0, 1, 2), (1, 0, 1), (1, 1, 4)] {
        let mut good = Good::new(200, 200);
        good.settings.rod_bend_twist_constraints[constraint].rod[end] = rod;
        assert_eq!(good.check().unwrap_err(), "A parallel group bends a rod of another group");
    }
}

#[test]
fn a_parallel_group_has_at_most_256_vertices() {
    assert_eq!(Good::new(256, 256).check(), Ok(()));
    for (a, b) in [(257, 200), (200, 257)] {
        assert_eq!(Good::new(a, b).check().unwrap_err(), "A parallel group has more than 256 vertices");
    }
    // The last group has no limit
    let mut good = Good::new(200, 200);
    good.settings.edge_constraints.extend((0..399).map(|v| Edge::new(v, v + 1, 0.0)));
    good.groups[2][0] += 399;
    assert_eq!(good.check(), Ok(()));
}

#[test]
fn the_number_of_groups_has_a_limit() {
    // 400 vertices: at most 3 parallel groups of more than 128
    let mut good = Good::new(200, 200);
    good.groups.insert(1, good.groups[0]);
    assert_eq!(good.check(), Ok(()));
    good.groups.insert(1, good.groups[0]);
    assert_eq!(good.check().unwrap_err(), "Too many groups");
    // 387 = 3 * 129
    let mut good = Good::new(200, 187);
    good.groups.insert(1, good.groups[0]);
    assert_eq!(good.check(), Ok(()));
    let mut good = Good::new(200, 186);
    good.groups.insert(1, good.groups[0]);
    assert_eq!(good.check().unwrap_err(), "Too many groups");
}

fn factory() -> Factory {
    let mut factory = Factory::default();
    assert!(factory.register(PhysicsMaterialSimple::RTTI));
    assert!(factory.register(GroupFilterTable::RTTI));
    factory
}

fn restore_creation(mut data: &[u8]) -> Result<SoftBodyCreationSettings> {
    let factory = factory();
    let mut stream = StreamIn::new(&mut data, &factory);
    let (mut shared, mut materials, mut filters) = Default::default();
    SoftBodyCreationSettings::restore_with_children(&mut stream, &mut shared, &mut materials, &mut filters)
}

fn file() -> Vec<u8> {
    let mut settings =
        SoftBodyCreationSettings { settings: Some(Arc::new(Good::new(130, 130).get())), ..Default::default() };
    settings.collision_group.group_filter = Some(Arc::new(GroupFilterTable::new(8)));
    let mut data = Vec::new();
    let (mut shared, mut materials, mut filters) = Default::default();
    settings.save_with_children(&mut data, Some(&mut shared), Some(&mut materials), Some(&mut filters)).unwrap();
    data
}

/// A damaged file is an error, or gives settings that pass the checks. The memory does not grow with a wrong length.
fn try_restore(data: &[u8]) -> bool {
    let Ok(restored) = restore_creation(data) else { return false };
    if let Some(s) = restored.settings {
        assert_eq!(s.validate(), Ok(()));
        assert!(s.vertices.capacity() + s.edge_constraints.capacity() + s.materials.capacity() <= data.len());
    }
    true
}

#[test]
fn damaged_files_do_not_panic() {
    let data = file();
    assert!(try_restore(&data));
    let (mut good, mut tries) = (0, 0);
    let mut check = |data: &[u8]| {
        tries += 1;
        good += u32::from(try_restore(data));
    };
    for length in 0..data.len() {
        assert_eq!(restore_creation(&data[..length]).err().unwrap().kind(), std::io::ErrorKind::UnexpectedEof);
    }
    // Each word, which can be a length or an index
    let words = [0, 1, 2, 255, 256, 257, 260, 1 << 24, 0x7fc0_0000, 0x7f80_0000, 0x7fff_ffff, 0xffff_ffff];
    for at in 0..data.len() - 3 {
        for word in words {
            let mut data = data.clone();
            data[at..at + 4].copy_from_slice(&u32::to_le_bytes(word));
            check(&data);
        }
    }
    let mut random = Random::new(1);
    for _ in 0..30_000 {
        let mut data = data.clone();
        for _ in 0..1 + random.bits() % 8 {
            let at = random.bits() as usize % data.len();
            data[at] = random.bits() as u8;
        }
        if random.bits().is_multiple_of(8) {
            data.truncate(random.bits() as usize % data.len());
        }
        check(&data);
    }
    assert!(tries > 50_000 && good > 1000 && good < tries, "{good} of {tries}");
}

/// Settings without the materials do not check the values when they are restored.
#[test]
fn damaged_settings_do_not_panic_in_the_checks() {
    let data = save(&Good::new(130, 130).get());
    let mut random = Random::new(2);
    for _ in 0..20_000 {
        let mut data = data.clone();
        for _ in 0..1 + random.bits() % 4 {
            let at = random.bits() as usize % (data.len() - 3);
            let word = if random.bits().is_multiple_of(2) { random.bits() % 600 } else { random.bits() };
            data[at..at + 4].copy_from_slice(&word.to_le_bytes());
        }
        let mut settings = SoftBodySharedSettings::default();
        if settings.restore_binary_state(&mut StreamIn::without_factory(&mut data.as_slice())).is_ok() {
            let _ = settings.validate();
        }
    }
}

#[test]
fn shared_settings_numbers_must_be_in_order() {
    let restore = |id: u32| {
        let data = id.to_le_bytes();
        let factory = factory();
        let mut reader = data.as_slice();
        let mut stream = StreamIn::new(&mut reader, &factory);
        SoftBodySharedSettings::restore_with_materials(&mut stream, &mut Vec::new(), &mut Vec::new())
    };
    assert!(restore(!0).unwrap().is_none());
    assert_eq!(restore(1).err().unwrap().to_string(), "Shared settings number out of order");
    assert_eq!(restore(0).err().unwrap().kind(), std::io::ErrorKind::UnexpectedEof);
}

/// `restore_with_materials` refuses what `validate` refuses.
#[test]
fn settings_that_are_not_valid_are_not_restored() {
    let mut good = Good::new(200, 200);
    good.groups.clear();
    let settings = Arc::new(good.get());
    let mut data = Vec::new();
    settings.save_with_materials(&mut data, &mut Default::default(), &mut Default::default()).unwrap();
    let factory = factory();
    let mut reader = data.as_slice();
    let mut stream = StreamIn::new(&mut reader, &factory);
    let error = SoftBodySharedSettings::restore_with_materials(&mut stream, &mut Vec::new(), &mut Vec::new());
    assert_eq!(error.err().unwrap().to_string(), "`optimize` has not run");
}

/// Without settings or without maps there is a null reference. C++ cannot save the first.
#[test]
fn creation_settings_without_shared_settings() {
    let settings = SoftBodyCreationSettings::default();
    let mut data = Vec::new();
    let (mut shared, mut materials) = Default::default();
    settings.save_with_children(&mut data, Some(&mut shared), Some(&mut materials), None).unwrap();
    let restored = restore_creation(&data).unwrap();
    assert!(restored.settings.is_none() && restored.collision_group.group_filter.is_none());
}
