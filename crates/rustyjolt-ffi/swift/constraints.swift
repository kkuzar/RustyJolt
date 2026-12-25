// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT
// The scene `constraints` of examples/scene_hashes.rs, and wrong input for constraints.

private let (x, y, z) = (Vec3(x: 1), Vec3(y: 1), Vec3(z: 1))

/// The world, a constraint of each kind and the bodies.
func makeConstraints(numThreads: UInt32) throws -> (World, [UInt64], [[UInt64]]) {
    let world = try makeWorld(numThreads: numThreads, floorSize: 100)
    let box = try Shape.box(halfExtent: Vec3(x: 0.5, y: 0.25, z: 0.375))
    let rows = try (0..<12).map { i in
        let bodies = try [0.0, 2.0].map { try add(world, box, RVec3(x: $0, y: 6, z: 4 * Double(i))) }
        try world.setVelocity(id: bodies[0], linear: Vec3(x: 1, y: 2, z: 3), angular: Vec3())
        return bodies
    }
    func both(_ kind: ConstraintKind, _ row: Int) throws -> UInt64 {
        try world.addConstraint(settings: ConstraintSettings(kind: kind, body1: rows[row][0], body2: rows[row][1]))
    }
    func one(_ kind: ConstraintKind, _ row: Int, _ i: Int = 0) throws -> UInt64 {
        try world.addConstraint(settings: ConstraintSettings(kind: kind, body1: nil, body2: rows[row][i]))
    }
    func frame(_ x: Double, _ y: Double, _ row: Int, _ axis: Vec3, _ normal: Vec3) -> ConstraintFrame {
        ConstraintFrame(point: RVec3(x: x, y: y, z: 4 * Double(row)), axis: axis, normal: normal)
    }
    func symmetric(_ max: Float) -> Limits { Limits(min: -max, max: max) }

    let spring = Spring(mode: .frequency, stiffness: 2, damping: 0.5)
    let pathPoints = [Vec3(), Vec3(x: 3, y: 1), Vec3(x: 6)].map { position in
        PathPoint(position: position, tangent: Vec3(x: 3), normal: Vec3(y: 1))
    }
    var ids: [UInt64] = []
    ids.append(try both(.fixed(FixedSettings()), 0))
    ids.append(try both(.point(PointSettings(point1: RVec3(x: 1, y: 6, z: 4))), 1))
    ids.append(try both(.distance(DistanceSettings(
        point1: RVec3(y: 6, z: 8), point2: RVec3(x: 2, y: 6, z: 8),
        limits: Limits(min: 1, max: 1.5), limitsSpring: spring)), 2))
    ids.append(try one(.cone(ConeSettings(frame1: frame(0, 7, 3, y, x), halfAngle: 0.5)), 3))
    ids.append(try one(.hinge(AxisSettings(
        frame1: frame(0, 6.5, 4, z, y), motor: MotorSettings(force: symmetric(10000)))), 4))
    ids.append(try one(.slider(AxisSettings(frame1: frame(0, 6, 5, x, y), limits: Limits(min: -1, max: 2))), 5))
    ids.append(try one(.swingTwist(SwingTwistSettings(
        frame1: frame(0, 7, 6, y, x), normalHalfAngle: 0.5, planeHalfAngle: 0.25, twist: symmetric(0.5),
        maxFriction: 1)), 6))
    ids.append(try one(.sixDof(SixDofSettings(
        frame1: frame(0, 6, 7, x, y),
        limits: [nil, symmetric(0), symmetric(1), symmetric(0.5), symmetric(0), symmetric(0.5)])), 7))
    ids.append(try one(.path(PathSettings(
        points: pathPoints, position: Vec3(y: 6, z: 32), rotationType: .followsPath)), 8))
    ids.append(try both(.pulley(PulleySettings(
        point1: RVec3(y: 6, z: 36), fixedPoint1: RVec3(y: 9, z: 36),
        point2: RVec3(x: 2, y: 6, z: 36), fixedPoint2: RVec3(x: 2, y: 9, z: 36), ratio: 2)), 9))
    try world.setMotor(id: ids[4], state: .velocity, velocity: 2)
    try world.setMotor(id: ids[5], state: .position, position: 1.5)
    try world.setMotors(id: ids[6], targets: MotorTargets(states: [.off, .position]))
    try world.setMotors(id: ids[7], targets: MotorTargets(
        states: [.velocity, .off, .off, .off, .off, .off], velocity: Vec3(x: 1)))
    try world.setMotor(id: ids[8], state: .velocity, velocity: 1)

    let hinges = try [0, 1].map { try one(.hinge(AxisSettings(frame1: frame(2 * Double($0), 6, 10, z, y))), 10, $0) }
    try world.setMotor(id: hinges[0], state: .velocity, velocity: 2)
    ids.append(try both(.gear(GearSettings(
        axis1: z, axis2: z, ratio: 2, constraint1: hinges[0], constraint2: hinges[1])), 10))
    let wheel = try one(.hinge(AxisSettings(frame1: frame(0, 6, 11, z, y))), 11)
    try world.setMotor(id: wheel, state: .velocity, velocity: 1)
    let rail = try one(.slider(AxisSettings(frame1: frame(2, 6, 11, x, y))), 11, 1)
    ids.append(try both(.rackAndPinion(GearSettings(
        axis1: z, axis2: x, ratio: 2, constraint1: wheel, constraint2: rail)), 11))
    return (world, ids, rows)
}

func testConstraints() throws {
    let (world, ids, rows) = try makeConstraints(numThreads: 2)
    for _ in 0..<60 {
        try world.step(deltaTime: 1.0 / 60.0)
    }
    let position = try world.constraintState(id: ids[5]).value
    check(abs(position - 1.5) < 0.05, "the motor of the slider: \(position)")

    isInvalid("a body with a constraint") { try world.removeBody(id: rows[4][0]) }
    isInvalid("a motor of a fixed constraint") { try world.setMotor(id: ids[0], state: .off) }
    isInvalid("limits without 0") { try world.setLimits(id: ids[4], limits: Limits(min: 1, max: 2)) }
    isInvalid("a wrong axis") {
        let frame = ConstraintFrame(point: RVec3(), axis: Vec3(x: 2))
        _ = try world.addConstraint(settings: ConstraintSettings(
            kind: .hinge(AxisSettings(frame1: frame)), body1: rows[0][0], body2: nil))
    }
    try world.removeConstraint(id: ids[4])
    for id in [ids[4], rows[0][0]] {
        do {
            try world.removeConstraint(id: id)
            check(false, "a wrong ID of a constraint gives no error")
        } catch JoltError.NoSuchConstraint {}
    }
    try world.removeBody(id: rows[4][0])
}
