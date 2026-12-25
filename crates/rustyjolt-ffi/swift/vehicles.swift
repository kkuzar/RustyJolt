// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT
// The scene `vehicles` of examples/scene_hashes.rs, and wrong input for vehicles.

private func wheel(_ x: Float, _ z: Float, steer: Float = 0) -> WheelSettings {
    WheelSettings(
        position: Vec3(x: x, y: -0.125, z: z), maxSteerAngle: steer, maxHandBrakeTorque: steer > 0 ? 0 : 4000)
}

/// The world, the bodies, and a car, a motorcycle and a tank.
private func makeVehicles(numThreads: UInt32) throws -> (World, [UInt64], [UInt64]) {
    let world = try makeWorld(numThreads: numThreads, floorSize: 200)
    let large = Vec3(x: 0.75, y: 0.25, z: 2)
    let bodies = try [(large, 0.0), (Vec3(x: 0.25, y: 0.3, z: 0.5), 20), (large, -20)].map { size, x in
        try add(world, Shape.box(halfExtent: size), RVec3(x: x, y: 1))
    }
    let car = VehicleSettings(
        body: bodies[0],
        wheels: [wheel(1, 1.5, steer: 0.5), wheel(-1, 1.5, steer: 0.5), wheel(1, -1.5), wheel(-1, -1.5)],
        drive: .wheels(WheelDrive(differentials: [
            Differential(leftWheel: 0, rightWheel: 1, engineTorqueRatio: 0.5),
            Differential(leftWheel: 2, rightWheel: 3, engineTorqueRatio: 0.5),
        ])),
        wheelTest: .cylinder, antiRollBars: [AntiRollBar(leftWheel: 0, rightWheel: 1)], maxTilt: 1)
    let motorcycle = VehicleSettings(
        body: bodies[1], wheels: [wheel(0, 0.75, steer: 0.5), wheel(0, -0.75)],
        drive: .wheels(WheelDrive(
            differentials: [Differential(leftWheel: nil, rightWheel: 1)], lean: LeanSettings(damping: 200))),
        wheelTest: .sphere(radius: 0.05))
    let tank = VehicleSettings(
        body: bodies[2], wheels: [Float(1), -1].flatMap { x in [1.5, 0.5, -0.5, -1.5].map { wheel(x, $0) } },
        drive: .tracks(TrackDrive(
            left: TrackSettings(drivenWheel: 0, wheels: [0, 1, 2, 3]),
            right: TrackSettings(drivenWheel: 4, wheels: [4, 5, 6, 7]))),
        wheelTest: .ray)
    return (world, bodies, try [car, motorcycle, tank].map { try world.addVehicle(settings: $0) })
}

func vehicles(numThreads: UInt32) throws -> World {
    let (world, _, vehicles) = try makeVehicles(numThreads: numThreads)
    try world.setDriverInput(id: vehicles[0], input: DriverInput(forward: 1, right: 0.5))
    try world.setDriverInput(id: vehicles[1], input: DriverInput(forward: 0.5, right: -0.25))
    try world.setDriverInput(id: vehicles[2], input: DriverInput(forward: 1, rightTrack: 0.5))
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
