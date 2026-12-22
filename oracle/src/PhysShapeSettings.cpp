// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"
#include <Jolt/ObjectStream/ObjectStreamOut.h>
#include <Jolt/Physics/Collision/PhysicsMaterialSimple.h>
#include <Jolt/Physics/Collision/Shape/CapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/ConvexHullShape.h>
#include <Jolt/Physics/Collision/Shape/CylinderShape.h>
#include <Jolt/Physics/Collision/Shape/EmptyShape.h>
#include <Jolt/Physics/Collision/Shape/HeightFieldShape.h>
#include <Jolt/Physics/Collision/Shape/MeshShape.h>
#include <Jolt/Physics/Collision/Shape/MutableCompoundShape.h>
#include <Jolt/Physics/Collision/Shape/OffsetCenterOfMassShape.h>
#include <Jolt/Physics/Collision/Shape/PlaneShape.h>
#include <Jolt/Physics/Collision/Shape/RotatedTranslatedShape.h>
#include <Jolt/Physics/Collision/Shape/ScaledShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Collision/Shape/StaticCompoundShape.h>
#include <Jolt/Physics/Collision/Shape/TaperedCapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/TaperedCylinderShape.h>
#include <Jolt/Physics/Collision/Shape/TriangleShape.h>
#include <sstream>

/// The ObjectStream file of an object as text: the number of bytes, then the bytes, padded to 4
template <class T>
static void sWrite(Out &o, const Ref<T> &inObject)
{
	std::ostringstream stream;
	ObjectStreamOut::sWriteObject(stream, ObjectStream::EStreamType::Text, *inObject);
	std::string bytes = stream.str();
	o(uint32(bytes.size()));
	bytes.resize((bytes.size() + 3) & ~size_t(3));
	for (size_t b = 0; b < bytes.size(); b += 4)
	{
		uint32 word;
		memcpy(&word, bytes.data() + b, 4);
		o(word);
	}
}

template <class T>
static void sWriteCompound(Out &o, Vec3Arg inPosition, QuatArg inRotation, const ShapeSettings *inShape, uint32 inUserData)
{
	Ref<T> compound = new T;
	compound->AddShape(inPosition, inRotation, inShape, inUserData);
	compound->AddShape(-inPosition, Quat::sIdentity(), inShape);
	sWrite(o, compound);
}

static Register sShapeSettings("phys.shape_settings", {
	{ "convex", [](In &i, Out &o) {
		float a = i.Range(-1000, 1000), b = i.Range(-1000, 1000), c = i.Range(-1000, 1000), d = i.Range(-1000, 1000); Vec3 v = i.V3(-1000, 1000), w = i.V3(-1000, 1000);
		PhysicsMaterialRefC material = new PhysicsMaterialSimple("Material", Color(i.Bits()));
		sWrite(o, Ref(new CapsuleShapeSettings(a, b, material)));
		sWrite(o, Ref(new TaperedCapsuleShapeSettings(a, b, c, material)));
		sWrite(o, Ref(new CylinderShapeSettings(a, b, c, material)));
		sWrite(o, Ref(new TaperedCylinderShapeSettings(a, b, c, d, material)));
		sWrite(o, Ref(new TriangleShapeSettings(v, w, v + w, a, material)));
		sWrite(o, Ref(new ConvexHullShapeSettings({ v, w }, a, material)));
		sWrite(o, Ref(new ConvexHullShapeSettings)); } },
	{ "other", [](In &i, Out &o) {
		float a = i.Range(-1000, 1000), b = i.Range(-1000, 1000); Vec3 v = i.V3(-1000, 1000), w = i.V3(-1000, 1000); Quat q(i.V4(-1000, 1000)); uint32 user_data = i.Bits();
		PhysicsMaterialRefC material = new PhysicsMaterialSimple("Material", Color(i.Bits()));
		Ref<ShapeSettings> sphere = new SphereShapeSettings(a);
		sWrite(o, Ref(new PlaneShapeSettings(Plane(v, a), material, b)));
		sWrite(o, Ref(new PlaneShapeSettings(Plane(v, a))));
		sWrite(o, Ref(new EmptyShapeSettings(v)));
		sWrite(o, Ref(new ScaledShapeSettings(sphere, v)));
		sWrite(o, Ref(new RotatedTranslatedShapeSettings(v, q, sphere)));
		sWrite(o, Ref(new OffsetCenterOfMassShapeSettings(v, sphere)));
		sWriteCompound<StaticCompoundShapeSettings>(o, v, q, sphere, user_data);
		sWriteCompound<MutableCompoundShapeSettings>(o, v, q, sphere, user_data);
		Ref<MeshShapeSettings> mesh = new MeshShapeSettings({ Float3(0, 0, 0), Float3(1, 0, 0), Float3(0, 0, 1) }, { IndexedTriangle(0, 2, 1, 0, user_data) }, { material });
		sWrite(o, mesh);
		mesh->mBuildQuality = MeshShapeSettings::EBuildQuality::FavorBuildSpeed;
		sWrite(o, mesh);
		float samples[] = { a, b, b, a }; uint8 indices[] = { 0 };
		sWrite(o, Ref(new HeightFieldShapeSettings(samples, v, w, 2, indices, { material })));
		sWrite(o, Ref(new HeightFieldShapeSettings)); } },
});
