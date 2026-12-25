// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT
// The arrays of `World` as Kotlin values. Copy this file into your project, next to the generated rustyjolt.kt.

package rustyjolt

import java.lang.ref.Reference
import java.nio.ByteBuffer
import java.nio.ByteOrder

/** What a body is doing. */
data class BodyEntry(
    val id: ULong, val isActive: Boolean, val isAdded: Boolean, val position: RVec3, val rotation: Quat,
    val linearVelocity: Vec3, val angularVelocity: Vec3,
)

/** Where a ray of `World.castRays` hits a body. */
data class RayEntry(val id: ULong, val subShape: UInt, val fraction: Float, val normal: Vec3)

/** The direction has the length of the ray. */
data class Ray(val origin: RVec3, val direction: Vec3)

data class BodyTransform(val id: ULong, val position: RVec3, val rotation: Quat)

data class BodyVelocity(val id: ULong, val linear: Vec3, val angular: Vec3)

data class BodyForce(val id: ULong, val force: Vec3)

/** A vertex of a soft body. Both values are relative to the position and rotation of the body. */
data class SoftBodyVertex(val position: Vec3, val velocity: Vec3)

/** A vertex of `SoftBodySharedSettings`. One with a mass of 0 is pinned. */
data class MassPoint(val position: Vec3, val mass: Float)

/** An edge of `SoftBodySharedSettings` between two vertices. */
data class SoftBodyEdge(val a: Int, val b: Int, val compliance: Float)

/** A tetrahedron of `SoftBodySharedSettings` that keeps its volume. */
data class SoftBodyVolume(val a: Int, val b: Int, val c: Int, val d: Int, val compliance: Float)

private val isSingle by lazy { positionSize() == 4u }
private val positionBytes get() = if (isSingle) 12 else 24

/** Calls `read` for each entry of `size` bytes. */
private fun <T> ByteArray.entries(size: Int, read: ByteBuffer.() -> T): List<T> {
    if (this.size % size != 0) throw JoltException.InvalidArgument("the length is not a multiple of $size")
    val buffer = ByteBuffer.wrap(this).order(ByteOrder.LITTLE_ENDIAN)
    return List(this.size / size) { buffer.read() }
}

private fun ByteBuffer.vec3() = Vec3(getFloat(), getFloat(), getFloat())

private fun ByteBuffer.quat() = Quat(getFloat(), getFloat(), getFloat(), getFloat())

private fun ByteBuffer.real() = if (isSingle) getFloat().toDouble() else getDouble()

/** UniFFI gives only the address of a buffer to Rust, so this keeps the buffers to the end of `call`. */
private inline fun <R> withBuffers(vararg buffers: ByteBuffer, call: () -> R): R = try {
    call()
} finally {
    Reference.reachabilityFence(buffers)
}

/** The buffer must be direct. UniFFI 0.32 reads `remaining()` bytes from its start, so its position must be 0. */
private fun <T> List<T>.bytes(size: Int, write: ByteBuffer.(T) -> Unit): ByteBuffer {
    val buffer = ByteBuffer.allocateDirect(this.size * size).order(ByteOrder.LITTLE_ENDIAN)
    for (entry in this) buffer.write(entry)
    buffer.rewind()
    return buffer
}

private fun ByteBuffer.put(v: Vec3) {
    putFloat(v.x).putFloat(v.y).putFloat(v.z)
}

private fun ByteBuffer.put(p: RVec3) {
    for (x in doubleArrayOf(p.x, p.y, p.z)) if (isSingle) putFloat(x.toFloat()) else putDouble(x)
}

private fun List<BodyTransform>.transformBytes() = bytes(24 + positionBytes) { (id, position, q) ->
    putLong(id.toLong())
    put(position)
    putFloat(q.x).putFloat(q.y).putFloat(q.z).putFloat(q.w)
}

private fun List<Vec3>.vertexBytes() = bytes(12) { put(it) }

private fun IntArray.bytes() = asList().bytes(4) { putInt(it) }

private fun FloatArray.bytes() = asList().bytes(4) { putFloat(it) }

/** Reads the bytes of `World.activeBodies()` and `World.bodies(ids)`. */
fun readBodies(data: ByteArray): List<BodyEntry> = data.entries(52 + positionBytes) {
    val id = getLong().toULong()
    val flags = getInt()
    BodyEntry(id, flags and 1 != 0, flags and 2 != 0, RVec3(real(), real(), real()), quat(), vec3(), vec3())
}

/** Reads the bytes of `World.castRays(rays)`: `null` for a ray without a hit. */
fun readRayHits(data: ByteArray): List<RayEntry?> = data.entries(28) {
    RayEntry(getLong().toULong(), getInt().toUInt(), getFloat(), vec3()).takeIf { it.id != 0uL }
}

/** Three indices for each triangle, counter clockwise when you look at its front. */
fun Shape.Companion.mesh(vertices: List<Vec3>, indices: IntArray): Shape {
    val (points, triangles) = vertices.vertexBytes() to indices.bytes()
    return withBuffers(points, triangles) { mesh(points, triangles) }
}

fun Shape.Companion.convexHull(points: List<Vec3>, maxConvexRadius: Float = 0.05f): Shape {
    val bytes = points.vertexBytes()
    return withBuffers(bytes) { convexHull(bytes, maxConvexRadius) }
}

/** `Float.MAX_VALUE` is a hole. */
fun Shape.Companion.heightField(sampleCount: UInt, samples: FloatArray, offset: Vec3, scale: Vec3): Shape {
    val bytes = samples.bytes()
    return withBuffers(bytes) { heightField(sampleCount, bytes, offset, scale) }
}

/** Makes the shape from the bytes of `Shape.save()`. */
fun Shape.Companion.load(data: ByteArray): Shape {
    val buffer = ByteBuffer.allocateDirect(data.size).put(data)
    buffer.rewind()
    return withBuffers(buffer) { load(buffer) }
}

/** Three indices for each face. */
fun SoftBodySharedSettings.Companion.of(
    vertices: List<MassPoint>, faces: IntArray = intArrayOf(), edges: List<SoftBodyEdge> = listOf(),
    volumes: List<SoftBodyVolume> = listOf(), constraints: FaceConstraints? = null,
): SoftBodySharedSettings {
    val points = vertices.bytes(16) {
        put(it.position)
        putFloat(it.mass)
    }
    val triangles = faces.bytes()
    val lines = edges.bytes(12) { putInt(it.a).putInt(it.b).putFloat(it.compliance) }
    val tetrahedra = volumes.bytes(20) { putInt(it.a).putInt(it.b).putInt(it.c).putInt(it.d).putFloat(it.compliance) }
    return withBuffers(points, triangles, lines, tetrahedra) {
        SoftBodySharedSettings(points, triangles, lines, tetrahedra, constraints)
    }
}

fun World.softBodyVertexEntries(id: ULong): List<SoftBodyVertex> =
    softBodyVertices(id).entries(24) { SoftBodyVertex(vec3(), vec3()) }

fun World.setSoftBodyVertices(id: ULong, vertices: List<SoftBodyVertex>, activate: Boolean = true) {
    val bytes = vertices.bytes(24) {
        put(it.position)
        put(it.velocity)
    }
    withBuffers(bytes) { setSoftBodyVertices(id, bytes, activate) }
}

fun World.setSoftBodyMasses(id: ULong, masses: FloatArray, activate: Boolean = true) {
    val bytes = masses.bytes()
    withBuffers(bytes) { setSoftBodyMasses(id, bytes, activate) }
}

/** The first hit of each ray, in the order of the rays. */
fun World.castRays(rays: List<Ray>, filter: QueryFilter? = null): List<RayEntry?> {
    val bytes = rays.bytes(12 + positionBytes) {
        put(it.origin)
        put(it.direction)
    }
    return readRayHits(withBuffers(bytes) { castRays(bytes, filter) })
}

/** The bodies that move, in the order of their IDs. */
fun World.activeBodyEntries(): List<BodyEntry> = readBodies(activeBodies())

fun World.bodyEntries(ids: List<ULong>): List<BodyEntry> {
    val bytes = ids.bytes(8) { putLong(it.toLong()) }
    return readBodies(withBuffers(bytes) { bodies(bytes) })
}

fun World.setTransforms(transforms: List<BodyTransform>, activate: Boolean = true) {
    val bytes = transforms.transformBytes()
    withBuffers(bytes) { setTransforms(bytes, activate) }
}

fun World.moveKinematic(transforms: List<BodyTransform>, deltaTime: Float) {
    val bytes = transforms.transformBytes()
    withBuffers(bytes) { moveKinematic(bytes, deltaTime) }
}

fun World.setVelocities(velocities: List<BodyVelocity>) {
    val bytes = velocities.bytes(32) {
        putLong(it.id.toLong())
        put(it.linear)
        put(it.angular)
    }
    withBuffers(bytes) { setVelocities(bytes) }
}

fun World.addForces(forces: List<BodyForce>) {
    val bytes = forces.bytes(20) {
        putLong(it.id.toLong())
        put(it.force)
    }
    withBuffers(bytes) { addForces(bytes) }
}
