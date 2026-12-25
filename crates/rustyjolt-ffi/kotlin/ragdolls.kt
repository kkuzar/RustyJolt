// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT
// The scene `ragdolls` of examples/scene_hashes.rs, and wrong input for ragdolls.

import rustyjolt.*

private val x = vec(x = 1)
private val y = vec(y = 1)

private fun makeRagdoll(i: Int): RagdollSettings {
    fun at(x: Double, y: Double) = place(x + listOf(0.0, 1.1875, 4.0, 5.1875)[i], y + 1)
    fun part(size: Vec3, center: RVec3, joint: RagdollJoint? = null) = RagdollPart(
        BodySettings(Shape.box(size, convexRadius = 0.03125f).kept(), MotionType.DYNAMIC, 1u, position = center),
        joint)
    fun ball(parent: UInt, point: RVec3, axis: Vec3) = RagdollJoint(
        parent, ConstraintKind.SwingTwist(SwingTwistSettings(
            ConstraintFrame(point, axis, normal = if (axis.x == 0f) x else y), normalHalfAngle = 0.5f,
            planeHalfAngle = 0.75f, twist = Limits(-0.25f, 0.25f))))
    fun knee(parent: UInt, point: RVec3) = RagdollJoint(
        parent, ConstraintKind.Hinge(AxisSettings(ConstraintFrame(point, axis = x, normal = y), limits = Limits(0f, 2f))))
    val arm = vec(0.1875, 0.0625, 0.0625)
    val leg = vec(0.0625, 0.1875, 0.0625)
    val parts = listOf(
        part(vec(0.1875, 0.125, 0.125), at(0.0, 1.0)),
        part(vec(0.1875, 0.25, 0.125), at(0.0, 1.375), ball(0u, at(0.0, 1.125), y)),
        part(vec(0.125, 0.125, 0.125), at(0.0, 1.75), ball(1u, at(0.0, 1.625), y)),
        part(arm, at(0.4375, 1.5), ball(1u, at(0.25, 1.5), x)),
        part(arm, at(-0.4375, 1.5), ball(1u, at(-0.25, 1.5), vec(x = -1))),
        part(leg, at(0.125, 0.6875), ball(0u, at(0.125, 0.875), vec(y = -1))),
        part(leg, at(0.125, 0.3125), knee(5u, at(0.125, 0.5))),
        part(leg, at(-0.125, 0.6875), ball(0u, at(-0.125, 0.875), vec(y = -1))),
        part(leg, at(-0.125, 0.3125), knee(7u, at(-0.125, 0.5))),
    )
    if (i == 0) {
        val pairs = listOf(2 to 1, 3 to 1, 4 to 1, 5 to 0, 6 to 5, 7 to 0, 8 to 7)
        val filter = GroupFilter(9u, pairs.map { (a, b) -> SubGroupPair(a.toUInt(), b.toUInt()) }).kept()
        parts.forEachIndexed { part, settings ->
            settings.body.collisionGroup = CollisionGroup(filter, group = 7u, subGroup = part.toUInt())
        }
    }
    if (i == 2) parts[0].body.motionType = MotionType.KINEMATIC
    return RagdollSettings(parts, group = listOf(0u, 1u, 2u, 2u)[i], isStabilized = i != 1)
}

fun ragdolls(numThreads: UInt): World {
    val world = makeWorld(numThreads, floorSize = 100f)
    for (i in 0..<4) {
        val ids = world.createRagdoll(makeRagdoll(i))
        if (i % 2 == 1) {
            world.driveToPose(ids.mapIndexedNotNull { part, id ->
                id.joint?.let { JointTarget(it, if (part == 6 || part == 8) rotated else Quat()) }
            })
        }
    }
    return world
}

fun testRagdolls() {
    val world = makeWorld(1u, floorSize = 10f)
    val settings = makeRagdoll(0)
    val ids = world.createRagdoll(settings)
    check(ids.size == 9 && ids[0].joint == null && ids[8].joint != null) { "$ids" }
    isInvalid("a part with a joint") { world.destroyBody(ids[0].body) }
    isInvalid("a wrong rotation") { world.driveToPose(listOf(JointTarget(ids[1].joint!!, Quat(w = 2f)))) }
    isInvalid("children before their parents") { world.createRagdoll(settings.copy(parts = settings.parts.reversed())) }
    world.close()
}
