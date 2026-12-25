// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT
// The scene `constraints` of examples/scene_hashes.rs, and wrong input for constraints.

import kotlin.math.abs
import rustyjolt.*

private val x = vec(x = 1)
private val y = vec(y = 1)
private val z = vec(z = 1)

/** The world, a constraint of each kind and the bodies. */
data class ConstraintScene(val world: World, val ids: List<ULong>, val rows: List<List<ULong>>)

fun makeConstraints(numThreads: UInt): ConstraintScene {
    val world = makeWorld(numThreads, floorSize = 100f)
    val box = Shape.box(vec(0.5, 0.25, 0.375)).kept()
    val rows = List(12) { i ->
        val bodies = listOf(0, 2).map { add(world, box, place(it, 6, 4 * i)) }
        world.setVelocity(bodies[0], linear = vec(1, 2, 3), angular = vec())
        bodies
    }
    fun both(kind: ConstraintKind, row: Int) =
        world.addConstraint(ConstraintSettings(kind, body1 = rows[row][0], body2 = rows[row][1]))
    fun one(kind: ConstraintKind, row: Int, i: Int = 0) =
        world.addConstraint(ConstraintSettings(kind, body1 = null, body2 = rows[row][i]))
    fun frame(x: Number, y: Number, row: Int, axis: Vec3, normal: Vec3) =
        ConstraintFrame(place(x, y, 4 * row), axis, normal)
    fun symmetric(max: Float) = Limits(-max, max)

    val ids = mutableListOf(
        both(ConstraintKind.Fixed(FixedSettings()), 0),
        both(ConstraintKind.Point(PointSettings(place(1, 6, 4))), 1),
        both(ConstraintKind.Distance(DistanceSettings(
            place(0, 6, 8), place(2, 6, 8), limits = Limits(1f, 1.5f),
            limitsSpring = Spring(SpringMode.FREQUENCY, stiffness = 2f, damping = 0.5f))), 2),
        one(ConstraintKind.Cone(ConeSettings(frame(0, 7, 3, y, x), halfAngle = 0.5f)), 3),
        one(ConstraintKind.Hinge(AxisSettings(
            frame(0, 6.5, 4, z, y), motor = MotorSettings(force = symmetric(10000f)))), 4),
        one(ConstraintKind.Slider(AxisSettings(frame(0, 6, 5, x, y), limits = Limits(-1f, 2f))), 5),
        one(ConstraintKind.SwingTwist(SwingTwistSettings(
            frame(0, 7, 6, y, x), normalHalfAngle = 0.5f, planeHalfAngle = 0.25f, twist = symmetric(0.5f),
            maxFriction = 1f)), 6),
        one(ConstraintKind.SixDof(SixDofSettings(
            frame(0, 6, 7, x, y),
            limits = listOf(null) + listOf(0f, 1f, 0.5f, 0f, 0.5f).map { symmetric(it) })), 7),
        one(ConstraintKind.Path(PathSettings(
            points = listOf(vec(), vec(3, 1), vec(6)).map { PathPoint(it, tangent = vec(3), normal = y) },
            position = vec(y = 6, z = 32), rotationType = PathRotation.FOLLOWS_PATH)), 8),
        both(ConstraintKind.Pulley(PulleySettings(
            point1 = place(0, 6, 36), fixedPoint1 = place(0, 9, 36), point2 = place(2, 6, 36),
            fixedPoint2 = place(2, 9, 36), ratio = 2f)), 9),
    )
    world.setMotor(ids[4], MotorState.VELOCITY, velocity = 2f)
    world.setMotor(ids[5], MotorState.POSITION, position = 1.5f)
    world.setMotors(ids[6], MotorTargets(listOf(MotorState.OFF, MotorState.POSITION)))
    world.setMotors(ids[7], MotorTargets(listOf(MotorState.VELOCITY) + List(5) { MotorState.OFF }, velocity = x))
    world.setMotor(ids[8], MotorState.VELOCITY, velocity = 1f)

    val hinges = List(2) { one(ConstraintKind.Hinge(AxisSettings(frame(2 * it, 6, 10, z, y))), 10, it) }
    world.setMotor(hinges[0], MotorState.VELOCITY, velocity = 2f)
    ids += both(ConstraintKind.Gear(GearSettings(
        z, z, ratio = 2f, constraint1 = hinges[0], constraint2 = hinges[1])), 10)
    val wheel = one(ConstraintKind.Hinge(AxisSettings(frame(0, 6, 11, z, y))), 11)
    world.setMotor(wheel, MotorState.VELOCITY, velocity = 1f)
    val rail = one(ConstraintKind.Slider(AxisSettings(frame(2, 6, 11, x, y))), 11, 1)
    ids += both(ConstraintKind.RackAndPinion(GearSettings(
        z, x, ratio = 2f, constraint1 = wheel, constraint2 = rail)), 11)
    return ConstraintScene(world, ids, rows)
}

fun testConstraints() {
    val (world, ids, rows) = makeConstraints(numThreads = 2u)
    world.steps(60)
    val position = world.constraintState(ids[5]).value
    check(abs(position - 1.5f) < 0.05f) { "the motor of the slider: $position" }

    isInvalid("a body with a constraint") { world.removeBody(rows[4][0]) }
    isInvalid("a motor of a fixed constraint") { world.setMotor(ids[0], MotorState.OFF) }
    isInvalid("limits without 0") { world.setLimits(ids[4], Limits(1f, 2f)) }
    isInvalid("a wrong axis") {
        val hinge = ConstraintKind.Hinge(AxisSettings(ConstraintFrame(place(), axis = vec(x = 2))))
        world.addConstraint(ConstraintSettings(hinge, body1 = rows[0][0], body2 = null))
    }
    world.removeConstraint(ids[4])
    for (id in listOf(ids[4], rows[0][0])) {
        try {
            world.removeConstraint(id)
            error("a wrong ID of a constraint gives no error")
        } catch (_: JoltException.NoSuchConstraint) {}
    }
    world.removeBody(rows[4][0])
    world.close()
}
