// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT
// The scene of examples/character_hashes.rs.

import rustyjolt.*

/** A capsule with its bottom at 0. */
fun standing(halfHeight: Float) =
    Shape.moved(Shape.capsule(halfHeight, 0.3f).kept(), position = Vec3(y = halfHeight + 0.3f)).kept()

fun addStairsAndBodies(world: World) {
    fun add(settings: BodySettings) = world.addBody(world.createBody(settings), settings.motionType == MotionType.DYNAMIC)
    for (i in 0..<12) {
        val height = 0.125 * if (i < 6) i + 1 else 12 - i
        add(BodySettings(
            Shape.box(vec(0.25, height, 2)).kept(), MotionType.STATIC, objectLayer = 0u,
            position = place(2.25 + 0.5 * i, height)))
    }
    val vertices = listOf(-10 to -5, -10 to 10, 18 to -5, 18 to 10).map { (x, z) -> vec(x, 0.015625, z) }
    add(BodySettings(Shape.mesh(vertices, intArrayOf(0, 1, 2, 2, 1, 3)).kept(), MotionType.STATIC, objectLayer = 0u))
    val heavy = BodySettings(
        Shape.box(vec(0.5, 0.5, 0.5)).kept(), MotionType.DYNAMIC, objectLayer = 1u,
        position = place(3, 0.5, 4.25), mass = 20f, linearDamping = 0.5f, angularDamping = 1f,
        freedom = Freedom(turnX = false, turnZ = false))
    add(heavy)
    add(heavy.copy(position = place(10, 0.5, 0.25), freedom = Freedom()))
    add(world, Shape.sphere(0.125f).kept(), place(1, 0.15625, 0.125))
    add(world, Shape.box(vec(0.125, 0.0625, 0.5)).kept(), place(9, 0.09375, 0.125))
    add(BodySettings(
        Shape.sphere(0.1f).kept(), MotionType.DYNAMIC, objectLayer = 1u, position = place(0, 1, 20),
        linearVelocity = vec(x = 10, z = -100), restitution = 0.5f, linearCast = true,
        enhancedInternalEdgeRemoval = true))
}

fun testCharacters() {
    for (numThreads in listOf(1u, 4u)) {
        val world = makeWorld(numThreads, floorSize = 50f)
        addStairsAndBodies(world)
        val first = CharacterVirtual(world, CharacterVirtualSettings(
            CharacterBaseSettings(standing(0.5f), objectLayer = 1u, supportHeight = 0.1f), maxStrength = 500f,
            innerBodyLayer = 1u))
        val second = CharacterVirtual(world, CharacterVirtualSettings(
            CharacterBaseSettings(
                standing(0.5f), objectLayer = 1u, position = place(9, 0.15625, 0.125),
                enhancedInternalEdgeRemoval = true),
            mass = 90f, padding = 0.03f, predictiveContactDistance = 0.15f, penetrationRecoverySpeed = 0.75f))
        val pusher = Character(world, CharacterSettings(
            CharacterBaseSettings(
                standing(0.5f), objectLayer = 1u, position = place(z = 4), enhancedInternalEdgeRemoval = true),
            mass = 60f, friction = 0.5f, gravityFactor = 1.25f))
        world.optimizeBroadPhase()

        val update = ExtendedUpdateSettings(maxAngleToStep = 1.25f, stepDownExtra = 0.125f)
        val hash = Hash()
        var highest = 0.0
        var isPusherOnGround = false
        for (step in 0..<400) {
            for ((walker, speed) in listOf(first to 3f, second to -2.5f)) {
                val state = walker.state()
                val y = if (state.ground.state == GroundState.ON_GROUND) 0f else state.linearVelocity.y
                walker.setLinearVelocity(Vec3(x = speed, y = y - 0.1635f))
                walker.extendedUpdate(DELTA_TIME, update)
                if (step == 200) check(walker.setShape(standing(0.2f))) { "setShape" }
                hash.add(walker.stateHash())
                highest = maxOf(highest, walker.state().position.y)
            }
            val id = pusher.bodyId()
            if (isPusherOnGround) {
                world.setVelocity(id, linear = Vec3(x = 2f, y = world.bodyState(id).linearVelocity.y), angular = vec())
            }
            world.step(DELTA_TIME)
            val ground = pusher.updateGround()
            isPusherOnGround = ground.state == GroundState.ON_GROUND
            hash.add(ground.normal.x, ground.normal.y, ground.normal.z)
        }
        check(highest > 1.4) { "no character is on the stairs: $highest" }
        for (result in listOf("characters=${world.stateHash()}", "walk=${hash.value}")) compare(numThreads, result)
        check(first.contacts().any { it.body != null }) { "contacts" }
        isInvalid("a wrong time") { first.update(-1f) }
        first.setRotation(Quat(0f, 1f, 0f, 0f))
        val inner = checkNotNull(first.innerBodyId()) { "no inner body" }
        second.setIgnoredBodies(listOf(inner))
        isInvalid("the body of a character") { world.removeBody(inner) }
        for (character in listOf(first, second, pusher)) character.close()
        world.close()
    }

    // The body goes with the character
    makeWorld(1u, floorSize = 10f).use { world ->
        val hash = world.stateHash()
        Character(world, CharacterSettings(CharacterBaseSettings(standing(0.5f), objectLayer = 1u))).use {
            check(world.bodyState(it.bodyId()).isAdded) { "the body of a character" }
        }
        check(world.stateHash() == hash) { "the body is still there" }
    }
}
