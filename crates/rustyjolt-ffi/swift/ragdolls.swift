// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT
// The scene `ragdolls` of examples/scene_hashes.rs, and wrong input for ragdolls.

private let (x, y) = (Vec3(x: 1), Vec3(y: 1))

private func makeRagdoll(_ i: Int) throws -> RagdollSettings {
    func at(_ x: Double, _ y: Double) -> RVec3 { RVec3(x: x + [0, 1.1875, 4, 5.1875][i], y: y + 1) }
    func part(_ size: Vec3, _ center: RVec3, _ joint: RagdollJoint? = nil) throws -> RagdollPart {
        RagdollPart(body: BodySettings(
            shape: try Shape.box(halfExtent: size, convexRadius: 0.03125), motionType: .dynamic, objectLayer: 1,
            position: center), joint: joint)
    }
    func ball(_ parent: UInt32, _ point: RVec3, _ axis: Vec3) -> RagdollJoint {
        RagdollJoint(parent: parent, kind: .swingTwist(SwingTwistSettings(
            frame1: ConstraintFrame(point: point, axis: axis, normal: axis.x == 0 ? x : y),
            normalHalfAngle: 0.5, planeHalfAngle: 0.75, twist: Limits(min: -0.25, max: 0.25))))
    }
    func knee(_ parent: UInt32, _ point: RVec3) -> RagdollJoint {
        RagdollJoint(parent: parent, kind: .hinge(AxisSettings(
            frame1: ConstraintFrame(point: point, axis: x, normal: y), limits: Limits(min: 0, max: 2))))
    }
    let (arm, leg) = (Vec3(x: 0.1875, y: 0.0625, z: 0.0625), Vec3(x: 0.0625, y: 0.1875, z: 0.0625))
    var parts = [
        try part(Vec3(x: 0.1875, y: 0.125, z: 0.125), at(0, 1)),
        try part(Vec3(x: 0.1875, y: 0.25, z: 0.125), at(0, 1.375), ball(0, at(0, 1.125), y)),
        try part(Vec3(x: 0.125, y: 0.125, z: 0.125), at(0, 1.75), ball(1, at(0, 1.625), y)),
        try part(arm, at(0.4375, 1.5), ball(1, at(0.25, 1.5), x)),
        try part(arm, at(-0.4375, 1.5), ball(1, at(-0.25, 1.5), Vec3(x: -1))),
        try part(leg, at(0.125, 0.6875), ball(0, at(0.125, 0.875), Vec3(y: -1))),
        try part(leg, at(0.125, 0.3125), knee(5, at(0.125, 0.5))),
        try part(leg, at(-0.125, 0.6875), ball(0, at(-0.125, 0.875), Vec3(y: -1))),
        try part(leg, at(-0.125, 0.3125), knee(7, at(-0.125, 0.5))),
    ]
    if i == 0 {
        let pairs = [(2, 1), (3, 1), (4, 1), (5, 0), (6, 5), (7, 0), (8, 7)].map {
            SubGroupPair(subGroup1: $0, subGroup2: $1)
        }
        let filter = try GroupFilter(numSubGroups: 9, ignoredPairs: pairs)
        for i in 0..<9 {
            parts[i].body.collisionGroup = CollisionGroup(filter: filter, group: 7, subGroup: UInt32(i))
        }
    }
    if i == 2 {
        parts[0].body.motionType = .kinematic
    }
    return RagdollSettings(parts: parts, group: [0, 1, 2, 2][i], isStabilized: i != 1)
}

func ragdolls(numThreads: UInt32) throws -> World {
    let world = try makeWorld(numThreads: numThreads, floorSize: 100)
    for i in 0..<4 {
        let ids = try world.createRagdoll(settings: makeRagdoll(i))
        if i % 2 == 1 {
            try world.driveToPose(targets: ids.enumerated().compactMap { i, part in
                part.joint.map {
                    JointTarget(joint: $0, rotation: i == 6 || i == 8 ? Quat(x: 0.6, w: 0.8) : Quat())
                }
            })
        }
    }
    return world
}

func testRagdolls() throws {
    let world = try makeWorld(numThreads: 1, floorSize: 10)
    var settings = try makeRagdoll(0)
    let ids = try world.createRagdoll(settings: settings)
    check(ids.count == 9 && ids[0].joint == nil && ids[8].joint != nil, "\(ids)")
    isInvalid("a part with a joint") { try world.destroyBody(id: ids[0].body) }
    isInvalid("a wrong rotation") {
        try world.driveToPose(targets: [JointTarget(joint: ids[1].joint!, rotation: Quat(w: 2))])
    }
    settings.parts.reverse()
    isInvalid("children before their parents") { _ = try world.createRagdoll(settings: settings) }
}
