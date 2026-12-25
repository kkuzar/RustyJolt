// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT
// The scene of examples/soft_body_hashes.rs.

import rustyjolt.*

/** A square of `n * n` vertices in the plane of X and Z. The masses are for the first vertex and for the others. */
fun grid(n: Int, spacing: Float, firstMass: Float, mass: Float, constraints: FaceConstraints): SoftBodySharedSettings {
    fun at(i: Int) = spacing * (i - 0.5f * (n - 1))
    val vertices = List(n * n) { MassPoint(Vec3(at(it % n), 0f, at(it / n)), if (it == 0) firstMass else mass) }
    val faces = (0..<n * n).filter { it % n < n - 1 && it / n < n - 1 }.flatMap { i ->
        val below = i + n
        listOf(i, below, below + 1, i, below + 1, i + 1)
    }
    return SoftBodySharedSettings.of(vertices, faces.toIntArray(), constraints = constraints).kept()
}

fun addSoftBodies(world: World): List<ULong> {
    val cloth = grid(25, spacing = 0.125f, firstMass = 0.125f, mass = 0.125f, FaceConstraints(
        compliance = 1e-5f, shearCompliance = 1e-4f, bendType = BendType.DISTANCE, bendCompliance = 1e-3f,
        longRangeAttachment = LongRangeAttachment.NONE))
    val flag = grid(10, spacing = 0.25f, firstMass = 0f, mass = 0.25f, FaceConstraints(
        compliance = 2e-4f, shearCompliance = 1e-4f, bendType = BendType.DIHEDRAL, bendCompliance = 1e-3f,
        longRangeAttachment = LongRangeAttachment.ALONG_EDGES, longRangeFactor = 1.0625f))

    val corners = List(8) { MassPoint(vec((it and 1) - 0.5, (it shr 1 and 1) - 0.5, (it shr 2) - 0.5), 1f) }
    val squares = listOf(
        listOf(0, 4, 6, 2), listOf(1, 3, 7, 5), listOf(0, 1, 5, 4), listOf(2, 6, 7, 3), listOf(0, 2, 3, 1),
        listOf(4, 5, 7, 6))
    val ball = SoftBodySharedSettings.of(
        corners, squares.flatMap { (a, b, c, d) -> listOf(a, b, c, a, c, d) }.toIntArray(),
        constraints = FaceConstraints(
            compliance = 1e-4f, shearCompliance = 1e-4f, bendType = BendType.NONE,
            longRangeAttachment = LongRangeAttachment.NONE)).kept()

    val rope = SoftBodySharedSettings.of(
        List(12) { MassPoint(vec(x = 0.25 * it), if (it == 0) 0f else 0.5f) },
        edges = List(11) { SoftBodyEdge(it, it + 1, 1e-5f) }).kept()
    val tetrahedron = SoftBodySharedSettings.of(
        listOf(vec(), vec(x = 1), vec(y = 1), vec(z = 1)).map { MassPoint(it, 1f) },
        edges = List(3) { SoftBodyEdge(0, it + 1, 1e-3f) }, volumes = listOf(SoftBodyVolume(0, 1, 2, 3, 1e-4f))).kept()

    return listOf(
        SoftBodySettings(
            cloth, objectLayer = 1u, position = place(y = 2.5), linearDamping = 0.25f, friction = 0.5f,
            vertexRadius = 0.03f),
        SoftBodySettings(
            flag, objectLayer = 1u, position = place(6, 4), rotation = rotated, allowSleeping = false, userData = 7u),
        SoftBodySettings(
            ball, objectLayer = 1u, position = place(-5, 2), numIterations = 8u, restitution = 0.5f, pressure = 250f),
        SoftBodySettings(
            SoftBodySharedSettings.cube(gridSize = 4u, gridSpacing = 0.25f).kept(), objectLayer = 1u,
            position = place(-5, 4, 0.25), gravityFactor = 1.25f, facesDoubleSided = true),
        SoftBodySettings(rope, objectLayer = 1u, position = place(0, 4, 5)),
        SoftBodySettings(tetrahedron, objectLayer = 1u, position = place(-10, 2)),
    ).map { settings -> world.createSoftBody(settings).also { world.addBody(it) } }
}

fun testSoftBodies() {
    for (numThreads in listOf(1u, 4u)) {
        val world = makeWorld(numThreads, floorSize = 50f)
        val sphere = world.createBody(BodySettings(
            Shape.sphere(1f).kept(), MotionType.STATIC, objectLayer = 0u, position = place(y = 1)))
        world.addBody(sphere, activate = false)
        val ids = addSoftBodies(world)
        world.optimizeBroadPhase()

        val hash = Hash()
        for (step in 0..<300) {
            when (step) {
                100 -> world.setSoftBodyMasses(ids[1], FloatArray(100) { 0.25f })
                150 -> world.setSoftBodyVertices(ids[0], world.softBodyVertexEntries(ids[0]).map { (position, v) ->
                    SoftBodyVertex(position, v.copy(y = v.y + 4))
                })
                200 -> world.setSoftBodyPressure(ids[2], 100f)
            }
            world.step(DELTA_TIME)
            if (step % 10 == 9) for (id in ids) for (byte in world.softBodyVertices(id)) hash.add(byte)
        }
        for (result in listOf("softBodies=${world.stateHash()}", "vertices=${hash.value}")) compare(numThreads, result)
        check(ids[1] in world.activeSoftBodies()) { "activeSoftBodies" }
        isInvalid("a rigid body") { world.softBodyVertices(sphere) }
        isInvalid("a wrong number of masses") { world.setSoftBodyMasses(ids[1], floatArrayOf(1f)) }
        world.close()
    }
    isInvalid("an edge without a length") {
        SoftBodySharedSettings.of(List(2) { MassPoint(vec(), 1f) }, edges = listOf(SoftBodyEdge(0, 1, 0f))).kept()
    }
}
