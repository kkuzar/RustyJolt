// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT
// The tests of the arrays, the events, the contact listener and the lifetimes, and their times.

import java.lang.ref.ReferenceQueue
import java.lang.ref.WeakReference
import java.nio.ByteBuffer
import java.util.concurrent.atomic.AtomicInteger
import kotlin.concurrent.thread
import kotlin.time.Duration
import kotlin.time.DurationUnit
import kotlin.time.measureTime
import rustyjolt.*

/** `==` of two records also compares the sign of a 0. */
infix fun Vec3.isAt(v: Vec3) = x == v.x && y == v.y && z == v.z

fun testArrays() {
    for (numThreads in listOf(1u, 4u)) {
        val world = pile(numThreads)
        world.optimizeBroadPhase()
        world.steps(100)
        // Without the upper half of the IDs: the number of the world
        val data = world.activeBodies()
        val size = 52 + 3 * positionSize().toInt()
        val hash = Hash()
        data.forEachIndexed { i, byte -> if (i % size !in 4..<8) hash.add(byte) }
        compare(numThreads, "activeBodies=${hash.value}")

        val entries = readBodies(data)
        check(entries.size > 200) { "active bodies" }
        for (entry in entries) {
            val state = world.bodyState(entry.id)
            val copy = BodyEntry(
                entry.id, isActive = true, isAdded = true, state.position, state.rotation, state.linearVelocity,
                state.angularVelocity)
            check(entry == copy) { "the entry and the state of a body: $entry $copy" }
        }
        val id = entries[0].id
        val target = BodyTransform(id, place(1.5, 30, -2), Quat(0f, 0.6f, 0f, 0.8f))
        world.setTransforms(listOf(target))
        world.setVelocities(listOf(BodyVelocity(id, linear = vec(x = 1), angular = vec(y = 2))))
        val entry = world.bodyEntries(listOf(id))[0]
        check(entry.position == target.position && entry.rotation == target.rotation) { "setTransforms" }
        check(entry.linearVelocity isAt vec(x = 1) && entry.angularVelocity isAt vec(y = 2)) { "setVelocities" }
        world.addForces(listOf(BodyForce(id, vec(y = 100))))
        world.moveKinematic(listOf(target), 1f)
        check(world.bodyEntries(listOf(id))[0].linearVelocity isAt vec()) { "moveKinematic" }

        isInvalid("a wrong length") { world.setVelocities(ByteBuffer.allocateDirect(31)) }
        isInvalid("a wrong length") { world.bodies(ByteBuffer.allocateDirect(7)) }
        isInvalid("a wrong length to read") { readBodies(ByteArray(65)) }
        world.close()
    }
}

/** The events of each step without the numbers of the worlds. */
fun pileEvents(numThreads: UInt): List<String> = pile(numThreads).use { world ->
    fun low(id: ULong) = id.toUInt()
    List(300) {
        world.step(DELTA_TIME)
        world.takeEvents().joinToString("\n") { event ->
            when (event) {
                is Event.ContactAdded -> "added " + event.contact.let { it.copy(body1 = it.body1 and 0xffffffffu, body2 = it.body2 and 0xffffffffu) }
                is Event.ContactPersisted -> "persisted"
                is Event.ContactRemoved ->
                    "removed ${low(event.body1)} ${low(event.body2)} ${event.subShape1} ${event.subShape2}"
                is Event.BodyActivated -> "activated ${low(event.id)} ${event.userData}"
                is Event.BodyDeactivated -> "deactivated ${low(event.id)} ${event.userData}"
            }
        }
    }
}

fun testEvents() {
    val events = pileEvents(numThreads = 1u)
    check(events == pileEvents(numThreads = 4u)) { "events with 1 and 4 threads" }
    fun num(kind: String) = events.sumOf { step -> step.lines().count { it.startsWith(kind) } }
    check(num("added") > 250 && num("removed") > 100 && num("activated") >= 250) { "kinds of events" }
    check(num("persisted") == 0) { "persisted contacts are off" }
}

/** What a [Listener] does. */
enum class Mode { SAME, REJECT, FAIL, FAIL_WITH_OTHER, FAIL_WITH_ERROR, USE_WORLD }

class Listener(val mode: Mode, val world: World) : ContactListener {
    val numCalls = AtomicInteger()

    override fun validate(contact: Contact): Boolean {
        numCalls.incrementAndGet()
        when (mode) {
            Mode.SAME, Mode.REJECT -> {}
            Mode.FAIL -> throw JoltException.InvalidArgument("from Kotlin")
            Mode.FAIL_WITH_OTHER -> error("other")
            Mode.FAIL_WITH_ERROR -> TODO("later")
            Mode.USE_WORLD -> world.bodyState(contact.body1)
        }
        return mode != Mode.REJECT
    }

    override fun adjust(contact: Contact, settings: ContactSettings): ContactSettings {
        numCalls.incrementAndGet()
        return settings
    }
}

fun testListener() {
    val hashes = (listOf(null) + Mode.entries).associateWith { mode ->
        val world = pile(numThreads = 4u)
        val listener = mode?.let { Listener(it, world) }
        world.setContactListener(listener, objectLayers = listOf(1u))
        val errors = mutableListOf<String>()
        repeat(100) {
            try {
                world.step(DELTA_TIME)
            } catch (e: JoltException.Callback) {
                errors += e.text
            }
        }
        val expected = when (mode) {
            Mode.FAIL -> "from Kotlin"
            Mode.FAIL_WITH_OTHER -> "other"
            Mode.FAIL_WITH_ERROR -> "later"
            Mode.USE_WORLD -> "Busy"
            else -> null
        }
        check(errors.isEmpty() == (expected == null)) { "$mode: ${errors.size} errors" }
        check(errors.all { expected!! in it }) { "$mode: ${errors.first()}" }
        check((listener?.numCalls?.get() ?: 1000) >= 250) { "calls of the listener" }
        // `close` also frees the listener, which has the world
        world.stateHash().also { world.close() }
    }
    for (mode in Mode.entries) {
        check((hashes[mode] == hashes[null]) == (mode != Mode.REJECT)) { "the simulation with $mode" }
    }
}

fun setListener(world: World, freed: ReferenceQueue<Listener>): WeakReference<Listener> {
    val listener = Listener(Mode.SAME, world)
    world.setContactListener(listener, objectLayers = listOf(1u))
    return WeakReference(listener, freed)
}

fun testLifetimes() {
    // A shape can go before its bodies
    val world = makeWorld(1u, floorSize = 10f)
    Shape.sphere(0.5f).use { add(world, it, place(y = 2)) }
    world.steps(10)

    // `close` frees the listener, and a second one does nothing
    val freed = ReferenceQueue<Listener>()
    var old: WeakReference<Listener>? = null
    // A thread of its own: a variable of this one would keep the listener, and also a call of `old.get()`
    thread { old = setListener(world, freed) }.join()
    world.close()
    world.close()
    val isFreed = (0..<100).any {
        Runtime.getRuntime().gc() // On Android `System.gc` does nothing here
        freed.remove(10) != null
    }
    check(isFreed && old != null) { "the listener is not freed" }
    try {
        world.stateHash()
        error("a closed world gives no error")
    } catch (e: IllegalStateException) {
        check("destroyed" in e.message!!) { e.message!! }
    }
}

/** The best time in µs. The first runs are slow until the JVM has compiled them. */
fun time(runs: Int = 200, body: () -> Unit): Double =
    List(runs) { measureTime(body) }.min().toDouble(DurationUnit.MICROSECONDS)

/** Only prints: the times depend on the machine. */
fun printTimes() {
    val world = makeWorld(1u, floorSize = 100f)
    val shape = Shape.sphere(0.5f)
    val ids = world.createAndAddBodies(List(1000) {
        BodySettings(
            shape, MotionType.DYNAMIC, objectLayer = 1u, position = place(it % 32 * 2, 0.49, it / 32 * 2),
            allowSleeping = false)
    })
    world.step(DELTA_TIME)
    fun line(name: String, time: Double) = println("Time of 1000 bodies in us: $name %.1f".format(time))

    val events = world.takeEvents().size
    check(events == 2000) { "$events events" }
    line("activeBodies", time { world.activeBodies() })
    line("activeBodyEntries", time { world.activeBodyEntries() })
    line("1000 bodyState", time { for (id in ids) world.bodyState(id) })
    val velocities = ids.map { BodyVelocity(it, vec(), vec()) }
    line("setVelocities", time { world.setVelocities(velocities) })
    line("1000 setVelocity", time { for (id in ids) world.setVelocity(id, vec(), vec()) })
    val places = world.activeBodyEntries().map { BodyTransform(it.id, it.position, it.rotation) }
    line("setTransforms", time { world.setTransforms(places) })

    // 1000 contacts are new in each run: the best times of a step and of its events
    val high = places.map { it.copy(position = it.position.copy(y = 50.0)) }
    fun contacts(): Pair<Double, Double> {
        val (step, take) = List(100) {
            world.setTransforms(high)
            world.step(DELTA_TIME)
            world.setTransforms(places)
            world.takeEvents()
            val step = measureTime { world.step(DELTA_TIME) }
            step to measureTime { check(world.takeEvents().size == 1000) { "new contacts" } }
        }.unzip()
        fun List<Duration>.best() = min().toDouble(DurationUnit.MICROSECONDS)
        return step.best() to take.best()
    }
    val (without, take) = contacts()
    line("takeEvents of 1000 contacts", take)
    line("step with 1000 new contacts", without)
    val listener = Listener(Mode.SAME, world)
    world.setContactListener(listener, objectLayers = listOf(1u))
    val (with, _) = contacts()
    val calls = listener.numCalls.get() / 100
    line("the same with $calls calls of a listener", with)
    println("One call of a listener in us: %.2f".format((with - without) / calls))
    world.close()
}
