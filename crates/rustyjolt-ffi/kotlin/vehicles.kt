// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT
// The scene `vehicles` of examples/scene_hashes.rs, and wrong input for vehicles.

import rustyjolt.*

private fun wheel(x: Number, z: Number, steer: Float = 0f) = WheelSettings(
    position = vec(x, -0.125, z), suspensionDirection = if (steer > 0) vec(y = -0.96, z = 0.28) else null,
    suspensionMinLength = 0.25f, suspensionMaxLength = 0.55f,
    suspensionSpring = Spring(SpringMode.FREQUENCY, stiffness = 2f, damping = 0.7f), radius = 0.35f, width = 0.15f,
    maxSteerAngle = steer, inertia = 1.1f, angularDamping = 0.3f, maxBrakeTorque = 1000f,
    maxHandBrakeTorque = if (steer > 0) 0f else 5000f,
    longitudinalFriction = listOf(CurvePoint(0f, 0f), CurvePoint(0.1f, 1.4f), CurvePoint(0.3f, 1.1f)),
    lateralFriction = listOf(CurvePoint(0f, 0f), CurvePoint(4f, 1.3f), CurvePoint(25f, 1f)))

private fun differential(left: UInt?, right: UInt?, torque: Float) = Differential(
    left, right, ratio = 3.2f, leftRightSplit = 0.4f, limitedSlipRatio = 1.05f, engineTorqueRatio = torque)

private fun engine(maxTorque: Float, maxRpm: Float) = EngineSettings(
    maxTorque, minRpm = 900f, maxRpm = maxRpm,
    torqueCurve = listOf(CurvePoint(0f, 0.7f), CurvePoint(0.6f, 1f), CurvePoint(1f, 0.9f)), inertia = 0.6f,
    angularDamping = 0.3f)

private fun transmission(shiftUpRpm: Float) = TransmissionSettings(
    gearRatios = listOf(2.5f, 1.6f, 1.1f, 0.8f), reverseGearRatios = listOf(-2.8f, -1.5f), switchTime = 0.4f,
    clutchReleaseTime = 0.25f, switchLatency = 0.6f, shiftUpRpm = shiftUpRpm, shiftDownRpm = 1800f, clutchStrength = 12f)

private fun drive(differentials: List<Differential>, lean: LeanSettings? = null) = VehicleDrive.Wheels(WheelDrive(
    differentials, limitedSlipRatio = 1.02f, engine = engine(450f, 5500f), transmission = transmission(3000f),
    lean = lean))

private fun track(first: UInt) = TrackSettings(
    drivenWheel = first, wheels = List(4) { first + it.toUInt() }, inertia = 12f, angularDamping = 0.6f,
    maxBrakeTorque = 12000f, ratio = 5.5f, longitudinalFriction = 3.5f, lateralFriction = 1.8f)

/** The world, the bodies, and a car, a motorcycle and a tank. */
private fun makeVehicles(numThreads: UInt): Triple<World, List<ULong>, List<ULong>> {
    val world = makeWorld(numThreads, floorSize = 200f)
    val large = vec(0.75, 0.25, 2)
    val bodies = listOf(Triple(large, 1500f, 0), Triple(vec(0.25, 0.3, 0.5), 240f, 20), Triple(large, 4000f, -20))
        .map { (size, mass, x) ->
            val shape = Shape.offsetCenterOfMass(Shape.box(size).kept(), vec(y = -0.125)).kept()
            val settings = BodySettings(shape, MotionType.DYNAMIC, objectLayer = 1u, position = place(x, 1), mass = mass)
            world.createBody(settings).also { world.addBody(it) }
        }
    val car = VehicleSettings(
        bodies[0], wheels = listOf(wheel(1, 1.5, 0.5f), wheel(-1, 1.5, 0.5f), wheel(1, -1.5), wheel(-1, -1.5)),
        drive = drive(listOf(differential(0u, 1u, 0.375f), differential(2u, 3u, 0.625f))),
        wheelTest = WheelTest.Cylinder, antiRollBars = listOf(AntiRollBar(0u, 1u, stiffness = 1500f)),
        maxTilt = 0.00390625f)
    val motorcycle = VehicleSettings(
        bodies[1], wheels = listOf(wheel(0, 0.75, 0.5f), wheel(0, -0.75)),
        drive = drive(
            listOf(differential(null, 1u, 1f)),
            lean = LeanSettings(maxAngle = 0.125f, stiffness = 4500f, damping = 220f, smoothing = 0.7f)),
        wheelTest = WheelTest.Sphere(0.05f))
    val tank = VehicleSettings(
        bodies[2], wheels = listOf(1, -1).flatMap { x -> listOf(1.5, 0.5, -0.5, -1.5).map { wheel(x, it) } },
        drive = VehicleDrive.Tracks(TrackDrive(
            left = track(0u), right = track(4u), engine = engine(550f, 4500f), transmission = transmission(2500f))),
        wheelTest = WheelTest.Ray)
    return Triple(world, bodies, listOf(car, motorcycle, tank).map { world.addVehicle(it) })
}

fun vehicles(numThreads: UInt): World {
    val (world, _, vehicles) = makeVehicles(numThreads)
    world.setDriverInput(vehicles[0], DriverInput(forward = 1f, right = 0.5f, brake = 0.0625f, handBrake = 0.03125f))
    world.setDriverInput(vehicles[1], DriverInput(forward = 0.5f, right = -0.25f))
    world.setDriverInput(vehicles[2], DriverInput(forward = -1f, rightTrack = 0.5f))
    return world
}

fun testVehicles() {
    val (world, bodies, vehicles) = makeVehicles(numThreads = 2u)
    world.setDriverInput(vehicles[0], DriverInput(forward = 1f))
    world.steps(120)
    val state = world.vehicleState(vehicles[0])
    check(state.gear > 0 && state.wheels.all { it.angularVelocity > 1 && it.contactBody != null }) { "$state" }

    isInvalid("too much gas") { world.setDriverInput(vehicles[0], DriverInput(forward = 2f)) }
    isInvalid("gears of an automatic car") { world.setGear(vehicles[0], 1) }
    isInvalid("a body with a vehicle") { world.removeBody(bodies[0]) }
    isInvalid("no wheels") {
        world.addVehicle(VehicleSettings(bodies[0], listOf(), VehicleDrive.Wheels(WheelDrive()), WheelTest.Ray))
    }
    world.removeConstraint(vehicles[0])
    world.removeBody(bodies[0])
    world.close()
}
