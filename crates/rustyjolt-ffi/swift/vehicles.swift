// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT
// The scene `vehicles` of examples/scene_hashes.rs, and wrong input for vehicles.

private func wheel(_ x: Float, _ z: Float, steer: Float = 0) -> WheelSettings {
    WheelSettings(
        position: Vec3(x: x, y: -0.125, z: z), suspensionDirection: steer > 0 ? Vec3(y: -0.96, z: 0.28) : nil,
        suspensionMinLength: 0.25, suspensionMaxLength: 0.55,
        suspensionSpring: Spring(mode: .frequency, stiffness: 2, damping: 0.7), radius: 0.35, width: 0.15,
        maxSteerAngle: steer, inertia: 1.1, angularDamping: 0.3, maxBrakeTorque: 1000,
        maxHandBrakeTorque: steer > 0 ? 0 : 5000,
        longitudinalFriction: [CurvePoint(x: 0, y: 0), CurvePoint(x: 0.1, y: 1.4), CurvePoint(x: 0.3, y: 1.1)],
        lateralFriction: [CurvePoint(x: 0, y: 0), CurvePoint(x: 4, y: 1.3), CurvePoint(x: 25, y: 1)])
}

private func differential(_ left: UInt32?, _ right: UInt32?, _ torque: Float) -> Differential {
    Differential(
        leftWheel: left, rightWheel: right, ratio: 3.2, leftRightSplit: 0.4, limitedSlipRatio: 1.05,
        engineTorqueRatio: torque)
}

private func engine(_ maxTorque: Float, _ maxRpm: Float) -> EngineSettings {
    EngineSettings(
        maxTorque: maxTorque, minRpm: 900, maxRpm: maxRpm,
        torqueCurve: [CurvePoint(x: 0, y: 0.7), CurvePoint(x: 0.6, y: 1), CurvePoint(x: 1, y: 0.9)], inertia: 0.6,
        angularDamping: 0.3)
}

private func transmission(_ shiftUpRpm: Float) -> TransmissionSettings {
    TransmissionSettings(
        gearRatios: [2.5, 1.6, 1.1, 0.8], reverseGearRatios: [-2.8, -1.5], switchTime: 0.4, clutchReleaseTime: 0.25,
        switchLatency: 0.6, shiftUpRpm: shiftUpRpm, shiftDownRpm: 1800, clutchStrength: 12)
}

private func drive(_ differentials: [Differential], lean: LeanSettings? = nil) -> VehicleDrive {
    .wheels(WheelDrive(
        differentials: differentials, limitedSlipRatio: 1.02, engine: engine(450, 5500),
        transmission: transmission(3000), lean: lean))
}

private func track(_ first: UInt32) -> TrackSettings {
    TrackSettings(
        drivenWheel: first, wheels: Array(first..<first + 4), inertia: 12, angularDamping: 0.6, maxBrakeTorque: 12000,
        ratio: 5.5, longitudinalFriction: 3.5, lateralFriction: 1.8)
}

/// The world, the bodies, and a car, a motorcycle and a tank.
private func makeVehicles(numThreads: UInt32) throws -> (World, [UInt64], [UInt64]) {
    let world = try makeWorld(numThreads: numThreads, floorSize: 200)
    let large = Vec3(x: 0.75, y: 0.25, z: 2)
    let bodies = try [(large, Float(1500), 0.0), (Vec3(x: 0.25, y: 0.3, z: 0.5), 240, 20), (large, 4000, -20)].map { size, mass, x in
        let id = try world.createBody(settings: BodySettings(
            shape: Shape.offsetCenterOfMass(shape: Shape.box(halfExtent: size), offset: Vec3(y: -0.125)),
            motionType: .dynamic, objectLayer: 1, position: RVec3(x: x, y: 1), mass: mass))
        try world.addBody(id: id)
        return id
    }
    let car = VehicleSettings(
        body: bodies[0],
        wheels: [wheel(1, 1.5, steer: 0.5), wheel(-1, 1.5, steer: 0.5), wheel(1, -1.5), wheel(-1, -1.5)],
        drive: drive([differential(0, 1, 0.375), differential(2, 3, 0.625)]),
        wheelTest: .cylinder, antiRollBars: [AntiRollBar(leftWheel: 0, rightWheel: 1, stiffness: 1500)],
        maxTilt: 0.00390625)
    let motorcycle = VehicleSettings(
        body: bodies[1], wheels: [wheel(0, 0.75, steer: 0.5), wheel(0, -0.75)],
        drive: drive(
            [differential(nil, 1, 1)],
            lean: LeanSettings(maxAngle: 0.125, stiffness: 4500, damping: 220, smoothing: 0.7)),
        wheelTest: .sphere(radius: 0.05))
    let tank = VehicleSettings(
        body: bodies[2], wheels: [Float(1), -1].flatMap { x in [1.5, 0.5, -0.5, -1.5].map { wheel(x, $0) } },
        drive: .tracks(TrackDrive(
            left: track(0), right: track(4), engine: engine(550, 4500), transmission: transmission(2500))),
        wheelTest: .ray)
    return (world, bodies, try [car, motorcycle, tank].map { try world.addVehicle(settings: $0) })
}

func vehicles(numThreads: UInt32) throws -> World {
    let (world, _, vehicles) = try makeVehicles(numThreads: numThreads)
    try world.setDriverInput(id: vehicles[0], input: DriverInput(
        forward: 1, right: 0.5, brake: 0.0625, handBrake: 0.03125))
    try world.setDriverInput(id: vehicles[1], input: DriverInput(forward: 0.5, right: -0.25))
    try world.setDriverInput(id: vehicles[2], input: DriverInput(forward: -1, rightTrack: 0.5))
    return world
}

func testVehicles() throws {
    let (world, bodies, vehicles) = try makeVehicles(numThreads: 2)
    try world.setDriverInput(id: vehicles[0], input: DriverInput(forward: 1))
    for _ in 0..<120 {
        try world.step(deltaTime: 1.0 / 60.0)
    }
    let state = try world.vehicleState(id: vehicles[0])
    check(state.gear > 0 && state.wheels.allSatisfy { $0.angularVelocity > 1 && $0.contactBody != nil }, "\(state)")

    isInvalid("too much gas") { try world.setDriverInput(id: vehicles[0], input: DriverInput(forward: 2)) }
    isInvalid("gears of an automatic car") { try world.setGear(id: vehicles[0], gear: 1) }
    isInvalid("a body with a vehicle") { try world.removeBody(id: bodies[0]) }
    isInvalid("no wheels") {
        _ = try world.addVehicle(settings: VehicleSettings(
            body: bodies[0], wheels: [], drive: .wheels(WheelDrive()), wheelTest: .ray))
    }
    try world.removeConstraint(id: vehicles[0])
    try world.removeBody(id: bodies[0])
}
