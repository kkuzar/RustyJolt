// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT
// The scene and the queries of examples/shape_hashes.rs, and the time of rays.

import java.nio.ByteBuffer
import java.nio.ByteOrder
import rustyjolt.*

val rotated = Quat(0.6f, 0f, 0f, 0.8f)

fun testMesh(): Shape {
    val vertices = mutableListOf<Vec3>()
    val indices = mutableListOf<Int>()
    for (i in 0..16) {
        for (j in 0..16) {
            vertices += vec(2 * i - 16, (7 * i + 5 * j) % 4 * 0.25, 2 * j - 16)
            if (i < 16 && j < 16) {
                val a = i * 17 + j
                indices += listOf(a, a + 1, a + 17, a + 17, a + 1, a + 18)
            }
        }
    }
    return Shape.mesh(vertices, indices.toIntArray()).kept()
}

fun testShapesOfBodies(): List<Shape> {
    val hull = Shape.convexHull(listOf(
        vec(x = -0.5), vec(x = 0.5), vec(y = -0.75), vec(y = 0.75), vec(z = -0.5), vec(z = 0.5),
        vec(0.375, 0.375, 0.375))).kept()
    val box = Shape.box(vec(0.5, 0.25, 0.375)).kept()
    val capsule = Shape.capsule(0.5f, 0.25f).kept()
    val cylinder = Shape.cylinder(0.5f, 0.25f).kept()
    return listOf(
        Shape.sphere(0.5f).kept(),
        box,
        capsule,
        cylinder,
        Shape.taperedCapsule(0.5f, topRadius = 0.25f, bottomRadius = 0.375f).kept(),
        Shape.taperedCylinder(0.5f, topRadius = 0.25f, bottomRadius = 0.5f).kept(),
        Shape.taperedCylinder(0.5f, topRadius = 0f, bottomRadius = 0.5f).kept(),
        hull,
        Shape.compound(listOf(
            ChildShape(Shape.box(vec(0.5, 0.125, 0.125)).kept()),
            ChildShape(Shape.sphere(0.25f).kept(), position = vec(0.5, 0.25)),
            ChildShape(cylinder, position = vec(x = -0.5), rotation = rotated))).kept(),
        Shape.scaled(hull, vec(1, -1.5, 0.5)).kept(),
        Shape.moved(capsule, position = vec(x = 0.25), rotation = rotated).kept(),
        Shape.offsetCenterOfMass(box, vec(y = -0.125)).kept(),
    )
}

fun shapeScene(numThreads: UInt): World {
    val world = makeWorld(numThreads, floorSize = 50f)
    fun ground(shape: Shape, x: Int) {
        val id = world.createBody(BodySettings(shape, MotionType.STATIC, objectLayer = 0u, position = place(x, 0.5)))
        world.addBody(id, activate = false)
    }
    val samples = FloatArray(256) { (3 * (it % 16) + 5 * (it / 16)) % 4 * 0.25f }
    samples[3 * 16 + 3] = Float.MAX_VALUE
    ground(testMesh(), 0)
    ground(Shape.heightField(16u, samples, offset = vec(-8, 0, -8), scale = vec(1, 1, 1)).kept(), 30)
    ground(Shape.plane(vec(y = 1), halfExtent = 12f).kept(), -30)
    val triangle = world.createBody(BodySettings(
        Shape.triangle(vec(x = -2, z = -2), vec(x = -2, z = 2), vec(x = 2)).kept(), MotionType.KINEMATIC, objectLayer = 1u,
        position = place(y = 3)))
    world.addBody(triangle)
    world.setVelocity(triangle, linear = vec(x = 0.25), angular = vec())
    val shapes = testShapesOfBodies()
    for (x in listOf(0, 30, -30)) {
        shapes.forEachIndexed { i, shape ->
            add(world, shape, place(x + i % 4 * 3 - 4.5, 4 + i * 0.5, i / 4 * 3 - 3))
        }
    }
    return world
}

fun testRays() = List(1024) { Ray(place(it % 32 * 2.5 - 38.75, 20, it / 32 * 0.5 - 7.75), vec(1, -30, 0.5)) }

/** FNV-1a of numbers. */
class Hash {
    var value = 0xcbf29ce484222325uL
        private set

    fun add(byte: Byte) {
        value = (value xor byte.toUByte().toULong()) * 0x100000001b3uL
    }

    fun add(vararg numbers: Any) {
        for (number in numbers) {
            val (bits, size) = when (number) {
                is Float -> number.toRawBits().toLong() to 4
                is Double -> number.toRawBits() to 8
                is UInt -> number.toLong() to 4
                is ULong -> number.toLong() to 8
                else -> error("a number of another type: $number")
            }
            for (i in 0..<size) add((bits shr 8 * i).toByte())
        }
    }

    fun add(hits: List<ShapeHit>) {
        for (hit in hits) {
            add(hit.id.toUInt(), hit.subShape, hit.querySubShape, hit.fraction, hit.penetrationDepth)
            add(hit.point.x, hit.point.y, hit.point.z)
        }
    }
}

fun testShapes() {
    for (numThreads in listOf(1u, 4u)) {
        val world = shapeScene(numThreads)
        world.optimizeBroadPhase()
        world.steps(600)
        val (rays, casts) = Hash() to Hash()
        val hits = world.castRays(testRays())
        for ((entry, ray) in hits zip testRays()) {
            val hit = entry ?: RayEntry(0u, 0u, 0f, vec())
            rays.add(hit.id.toUInt(), hit.subShape, hit.fraction, hit.normal.x, hit.normal.y, hit.normal.z)
            val one = world.castRay(ray.origin, ray.direction)
            check(one?.id == entry?.id && one?.fraction == entry?.fraction) { "castRays and castRay" }
        }
        val shape = testShapesOfBodies()[8]
        for (i in 0..<64) {
            fun at(y: Double) = place(i * 1.25 - 39.375, y, i % 8 * 1.5 - 5.25)
            val cast = world.castShapeAll(shape, position = at(10.0), direction = vec(y = -12), rotation = rotated)
            val first = world.castShape(shape, position = at(10.0), direction = vec(y = -12), rotation = rotated)
            check(cast.firstOrNull() == first) { "castShape and castShapeAll" }
            casts.add(cast)
            casts.add(world.collideShape(shape, position = at(1.0), rotation = rotated, maxDistance = 0.25f))
            for (hit in world.collidePoint(at(0.875))) casts.add(hit.id.toUInt(), hit.subShape)
        }
        for (result in listOf("shapes=${world.stateHash()}", "rays=${rays.value}", "casts=${casts.value}")) {
            compare(numThreads, result)
        }

        val body = hits.firstNotNullOf { it }
        val (origin, direction) = testRays()[0]
        val filter = QueryFilter(objectLayers = listOf(0u), ignoredBodies = listOf(body.id))
        check(world.castRay(origin, direction, filter)?.id != body.id) { "the filter" }
        isInvalid("a layer") { world.castRay(origin, direction, QueryFilter(objectLayers = listOf(2u))) }
        isInvalid("a wrong length") { world.castRays(ByteBuffer.allocateDirect(25)) }
        isInvalid("a wrong length to read") { readRayHits(ByteArray(27)) }
        world.close()
    }
    val mesh = testMesh()
    val saved = mesh.save()
    check(Shape.load(saved).save().contentEquals(saved)) { "save and load" }
    isInvalid("damaged") { Shape.load(saved.copyOf(saved.size - 1)).kept() }
    isInvalid("an index") { Shape.mesh(listOf(vec(), vec(x = 1), vec(y = 1)), intArrayOf(0, 1, 3)).kept() }
    isInvalid("a dynamic mesh") { add(makeWorld(1u, floorSize = 10f), mesh, place()) }
}

/** Only prints: the times depend on the machine. */
fun printRayTimes() {
    val world = shapeScene(numThreads = 1u)
    world.optimizeBroadPhase()
    world.steps(600)
    val rays = testRays().take(1000)
    fun line(name: String, time: Double) = println("Time of 1000 rays in us: $name %.1f".format(time))
    line("castRays", time { check(world.castRays(rays).size == 1000) })
    val data = ByteBuffer.allocateDirect(1000 * (12 + 3 * positionSize().toInt())).order(ByteOrder.LITTLE_ENDIAN)
    for ((o, d) in rays) {
        for (x in listOf(o.x, o.y, o.z)) if (positionSize() == 4u) data.putFloat(x.toFloat()) else data.putDouble(x)
        data.putFloat(d.x).putFloat(d.y).putFloat(d.z)
    }
    data.rewind()
    line("castRays, only the bytes", time { world.castRays(data) })
    line("1000 castRay", time { for ((origin, direction) in rays) world.castRay(origin, direction) })
    world.close()
}
