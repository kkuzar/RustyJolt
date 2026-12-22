// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"
#include <Jolt/Geometry/AABox.h>
#include <Jolt/Geometry/IndexedTriangle.h>
#include <Jolt/Geometry/Plane.h>
#include <Jolt/ObjectStream/ObjectStreamOut.h>
#include <Jolt/ObjectStream/TypeDeclarations.h>
#include <Jolt/Physics/Body/MassProperties.h>
#include <Jolt/Physics/Collision/PhysicsMaterialSimple.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <sstream>

/// The ObjectStream file of an object: the number of bytes, then the bytes, padded to 4
template <class T>
static void sWrite(Out &o, const T &inObject)
{
	for (ObjectStream::EStreamType type : { ObjectStream::EStreamType::Text, ObjectStream::EStreamType::Binary })
	{
		std::ostringstream stream;
		ObjectStreamOut::sWriteObject(stream, type, inObject);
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
}

static void sFill(In &i, ConvexShapeSettings &o)
{
	o.mUserData = i.Bits();
	o.mDensity = i.F();
	uint32 color = i.Bits();
	if (i.Int(0, 1) != 0)
		o.mMaterial = new PhysicsMaterialSimple("Material", Color(color));
}

static Register sAttributes("phys.attributes", {
	{ "geometry", [](In &i, Out &o) {
		Vec3 a = i.V3(), b = i.V3(), c = i.V3(); float f = i.F(); uint32 x = i.Bits(), y = i.Bits(), z = i.Bits(), m = i.Bits(), u = i.Bits();
		sWrite(o, AABox(a, b)); sWrite(o, Plane(a, f)); sWrite(o, Triangle(a, b, c, m, u)); sWrite(o, IndexedTriangleNoMaterial(x, y, z)); sWrite(o, IndexedTriangle(x, y, z, m, u)); } },
	{ "mass_properties", [](In &i, Out &o) {
		MassProperties m; m.mMass = i.F(); Vec4 x = i.V4(), y = i.V4(), z = i.V4(), w = i.V4(); m.mInertia = Mat44(x, y, z, w); sWrite(o, m); } },
	{ "shapes", [](In &i, Out &o) {
		SphereShapeSettings s; sFill(i, s); s.mRadius = i.F(); sWrite(o, s);
		BoxShapeSettings b; sFill(i, b); b.mHalfExtent = i.V3(); b.mConvexRadius = i.F(); sWrite(o, b); } },
});
