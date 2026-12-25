// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

// The scenes of examples/scene_hashes.rs in Kotlin. The arguments are the hashes of Rust: `helloWorld=1 pile=2 constraints=3`....

import java.util.concurrent.Callable
import java.util.concurrent.Executors
import rustyjolt.*

const val DELTA_TIME = 1f / 60f

lateinit var rustHashes: List<String>

fun isInvalid(text: String, body: () -> Unit) {
    try {
        body()
    } catch (_: JoltException.InvalidArgument) {
        return
    }
    error("$text: no error")
}

fun compare(numThreads: UInt, result: String) {
    println("Kotlin, $numThreads threads: $result")
    check(result in rustHashes) { "Rust has another hash: $rustHashes" }
}

private val kept = java.util.concurrent.ConcurrentLinkedQueue<Any>()

/** Keeps an object to the end. UniFFI 0.32 can free one while it is an argument, if nothing uses it later. */
fun <T : Any> T.kept(): T = also { kept += it }

fun vec(x: Number = 0, y: Number = 0, z: Number = 0) = Vec3(x.toFloat(), y.toFloat(), z.toFloat())

fun place(x: Number = 0, y: Number = 0, z: Number = 0) = RVec3(x.toDouble(), y.toDouble(), z.toDouble())

fun makeWorld(numThreads: UInt, floorSize: Float): World {
    val world = World(WorldSettings(
        broadPhaseLayers = listOf(0u, 1u), collidingLayers = listOf(LayerPair(0u, 1u), LayerPair(1u, 1u)),
        numThreads = numThreads, maxBodies = 1024u, maxBodyPairs = 4096u, maxContactConstraints = 4096u))
    val floor = world.createBody(BodySettings(
        shape = Shape.box(vec(floorSize, 1, floorSize)).kept(), motionType = MotionType.STATIC, objectLayer = 0u,
        position = place(y = -1)))
    world.addBody(floor, activate = false)
    return world
}

fun add(world: World, shape: Shape, position: RVec3): ULong {
    val id = world.createBody(BodySettings(shape, MotionType.DYNAMIC, objectLayer = 1u, position = position))
    world.addBody(id)
    return id
}

fun World.steps(num: Int) = repeat(num) { step(DELTA_TIME) }

fun helloWorld(numThreads: UInt): World {
    val world = makeWorld(numThreads, floorSize = 100f)
    val sphere = add(world, Shape.sphere(0.5f).kept(), place(y = 2))
    world.setVelocity(sphere, linear = vec(y = -5), angular = vec())
    return world
}

fun pile(numThreads: UInt): World {
    val world = makeWorld(numThreads, floorSize = 50f)
    val shapes = listOf(
        Shape.sphere(0.5f), Shape.box(vec(0.5, 0.25, 0.375)), Shape.capsule(0.5f, 0.25f)).kept()
    var last = 0uL
    for (i in 0..<250) {
        val y = i / 25
        last = add(world, shapes[i % 3], place(i % 5 + 0.125 * (y % 3), 1 + 1.5 * y, i / 5 % 5))
    }
    world.addImpulse(last, vec(x = 1000, z = -500))
    return world
}

val scenes: Map<String, (UInt) -> World> = mapOf(
    "helloWorld" to ::helloWorld, "pile" to ::pile, "constraints" to { makeConstraints(it).world },
    "vehicles" to ::vehicles, "ragdolls" to ::ragdolls)

fun main(args: Array<String>) {
    rustHashes = args.toList()
    // The hash of `testArrays`, the three of `testShapes` and the two of `testCharacters` and `testSoftBodies` have no entry in `scenes`
    check(args.size == scenes.size + 8) { "give the hashes of all scenes" }
    for ((name, scene) in scenes) {
        for (numThreads in listOf(1u, 4u)) {
            scene(numThreads).use { world ->
                world.optimizeBroadPhase()
                world.steps(600)
                compare(numThreads, "$name=${world.stateHash()}")
            }
        }
    }

    testShapes()
    testCharacters()
    testSoftBodies()
    testArrays()
    testEvents()
    testListener()
    testLifetimes()
    testConstraints()
    testVehicles()
    testRagdolls()
    printTimes()
    printRayTimes()

    // Wrong input
    val world = makeWorld(numThreads = 2u, floorSize = 10f)
    val sphere = Shape.sphere(0.5f).kept()
    val id = add(world, sphere, place(y = 2))
    isInvalid("step") { world.step(Float.NaN) }
    isInvalid("no steps") { world.step(0.01f, collisionSteps = 0u) }
    isInvalid("radius") { Shape.sphere(-1f).kept() }
    isInvalid("world") { World(WorldSettings(broadPhaseLayers = listOf(), collidingLayers = listOf())) }
    isInvalid("added twice") { world.addBody(id) }
    isInvalid("destroyed too early") { world.destroyBody(id) }
    world.removeBody(id)
    world.destroyBody(id)
    try {
        world.bodyState(id)
        error("an old ID gives no error")
    } catch (_: JoltException.NoSuchBody) {}

    // Several threads of Kotlin use one world
    val threads = Executors.newFixedThreadPool(4)
    val tasks = List(4) { i ->
        Callable {
            repeat(50) {
                val body = add(world, sphere, place(i, 2))
                world.step(DELTA_TIME)
                world.bodyState(body)
                world.removeBody(body)
                world.destroyBody(body)
            }
        }
    }
    val results = threads.invokeAll(tasks)
    threads.shutdown()
    results.forEach { it.get() }
    println("Kotlin: all passed")
}
