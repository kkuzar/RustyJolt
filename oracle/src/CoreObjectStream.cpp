// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"
#include <Jolt/Core/Factory.h>
#include <Jolt/Core/LinearCurve.h>
#include <Jolt/ObjectStream/ObjectStreamTextIn.h>
#include <Jolt/ObjectStream/ObjectStreamTextOut.h>
#include <Jolt/ObjectStream/SerializableObject.h>
#include <Jolt/ObjectStream/TypeDeclarations.h>
#include <sstream>

JPH_CLANG_SUPPRESS_WARNING("-Winvalid-offsetof")
JPH_GCC_SUPPRESS_WARNING("-Winvalid-offsetof")

// The classes of third_party/JoltPhysics/UnitTests/ObjectStream/ObjectStreamTest.cpp
enum TestEnum { A, B, C };

class TestSerializableBase : public RefTarget<TestSerializableBase>
{
	JPH_DECLARE_SERIALIZABLE_VIRTUAL_BASE(JPH_NO_EXPORT, TestSerializableBase)

public:
	virtual						~TestSerializableBase() = default;

	uint8						mUInt8 = 0;
	uint16						mUInt16 = 0;
	int							mInt = 0;
	uint32						mUInt32 = 0;
	uint64						mUInt64 = 0;
	float						mFloat = 0;
	double						mDouble = 0;
	bool						mBool = false;
	Float3						mFloat3 = { };
	Float4						mFloat4 = { };
	Double3						mDouble3 = { };
	Quat						mQuat = Quat::sIdentity();
	Vec3						mVec3 = Vec3::sZero();
	DVec3						mDVec3 = DVec3::sZero();
	Vec4						mVec4 = Vec4::sZero();
	UVec4						mUVec4 = UVec4::sZero();
	Mat44						mMat44 = Mat44::sIdentity();
	DMat44						mDMat44 = DMat44::sIdentity();
	JPH::String					mString;
};

class TestSerializableBase2
{
	JPH_DECLARE_SERIALIZABLE_VIRTUAL_BASE(JPH_NO_EXPORT, TestSerializableBase2)

public:
	virtual						~TestSerializableBase2() = default;

	uint32						mBase2 = 0;
};

class TestSerializable : public TestSerializableBase, public TestSerializableBase2
{
	JPH_DECLARE_SERIALIZABLE_VIRTUAL(JPH_NO_EXPORT, TestSerializable)

public:
	TestEnum					mEnum = A;
	Array<int>					mIntVector;
	StaticArray<bool, 10>		mBoolVector;
	float						mFloatVector[3] = { 0, 0, 0 };
	Array<float>				mArrayOfVector[3];
	Array<Array<int>>			mVectorOfVector;
	TestSerializable *			mPointer = nullptr;
	Ref<TestSerializable>		mReference;
	RefConst<TestSerializable>	mReferenceConst;
};

JPH_IMPLEMENT_SERIALIZABLE_VIRTUAL(TestSerializableBase)
{
	JPH_ADD_ATTRIBUTE(TestSerializableBase, mUInt8)
	JPH_ADD_ATTRIBUTE(TestSerializableBase, mUInt16)
	JPH_ADD_ATTRIBUTE(TestSerializableBase, mInt)
	JPH_ADD_ATTRIBUTE(TestSerializableBase, mUInt32)
	JPH_ADD_ATTRIBUTE(TestSerializableBase, mUInt64)
	JPH_ADD_ATTRIBUTE(TestSerializableBase, mFloat)
	JPH_ADD_ATTRIBUTE(TestSerializableBase, mDouble)
	JPH_ADD_ATTRIBUTE(TestSerializableBase, mBool)
	JPH_ADD_ATTRIBUTE(TestSerializableBase, mFloat3)
	JPH_ADD_ATTRIBUTE(TestSerializableBase, mFloat4)
	JPH_ADD_ATTRIBUTE(TestSerializableBase, mDouble3)
	JPH_ADD_ATTRIBUTE(TestSerializableBase, mQuat)
	JPH_ADD_ATTRIBUTE(TestSerializableBase, mVec3)
	JPH_ADD_ATTRIBUTE(TestSerializableBase, mDVec3)
	JPH_ADD_ATTRIBUTE(TestSerializableBase, mVec4)
	JPH_ADD_ATTRIBUTE(TestSerializableBase, mUVec4)
	JPH_ADD_ATTRIBUTE(TestSerializableBase, mMat44)
	JPH_ADD_ATTRIBUTE(TestSerializableBase, mDMat44)
	JPH_ADD_ATTRIBUTE(TestSerializableBase, mString)
}

JPH_IMPLEMENT_SERIALIZABLE_VIRTUAL(TestSerializableBase2)
{
	JPH_ADD_ATTRIBUTE(TestSerializableBase2, mBase2)
}

JPH_IMPLEMENT_SERIALIZABLE_VIRTUAL(TestSerializable)
{
	JPH_ADD_BASE_CLASS(TestSerializable, TestSerializableBase)
	JPH_ADD_BASE_CLASS(TestSerializable, TestSerializableBase2)

	JPH_ADD_ENUM_ATTRIBUTE(TestSerializable, mEnum)
	JPH_ADD_ATTRIBUTE(TestSerializable, mIntVector)
	JPH_ADD_ATTRIBUTE(TestSerializable, mBoolVector)
	JPH_ADD_ATTRIBUTE(TestSerializable, mFloatVector)
	JPH_ADD_ATTRIBUTE(TestSerializable, mArrayOfVector)
	JPH_ADD_ATTRIBUTE(TestSerializable, mVectorOfVector)
	JPH_ADD_ATTRIBUTE(TestSerializable, mPointer)
	JPH_ADD_ATTRIBUTE(TestSerializable, mReference)
	JPH_ADD_ATTRIBUTE(TestSerializable, mReferenceConst)
}

/// Adds the number of bytes and the bytes, padded to 4
static void sBytes(Words &o, std::string inBytes)
{
	sPush(o, uint32(inBytes.size()));
	inBytes.resize((inBytes.size() + 3) & ~size_t(3));
	for (size_t b = 0; b < inBytes.size(); b += 4)
	{
		uint32 word;
		memcpy(&word, inBytes.data() + b, 4);
		sPush(o, word);
	}
}

template <class T>
static void sText(Out &o, const T &inValue)
{
	std::ostringstream stream;
	static_cast<IObjectStreamOut &&>(ObjectStreamTextOut(stream)).WritePrimitiveData(inValue);
	sBytes(o.mWords, stream.str().substr(8)); // Without the header
}

/// Any bits, denormals, short decimal numbers, and numbers next to a power of 10, where %g changes its form.
/// Without NaN: glibc prints the sign. The inputs are the numbers.
static void sFloatText(In &i, Out &o)
{
	Words values;
	for (int n = 0; n < 16; ++n)
	{
		uint32 bits = i.Bits();
		float v = BitCast<float>(bits);
		switch (n % 4)
		{
		case 0:	break;
		case 1:	v = BitCast<float>(bits & 0x807fffff); break;
		case 2:	v = float(int(bits) >> (bits % 32)) / 1000.0f; break;
		case 3:	v = BitCast<float>(BitCast<uint32>(strtof(("1e" + std::to_string(int(bits % 76) - 37)).c_str(), nullptr)) + (bits >> 8) % 5 - 2); break;
		}
		if (v != v)
			v = 0.0f;
		sPush(values, v);
		sText(o, v);
	}
	i.mWords = values;
}

static void sDoubleText(In &i, Out &o)
{
	Words values;
	for (int n = 0; n < 12; ++n)
	{
		uint64 bits = i.Bits();
		bits |= uint64(i.Bits()) << 32;
		double v = BitCast<double>(bits);
		switch (n % 4)
		{
		case 0:	break;
		case 1:	v = BitCast<double>(bits & 0x800fffffffffffffULL); break;
		case 2:	v = double(int64(bits) >> (bits % 64)) / 1000.0; break;
		case 3:	v = BitCast<double>(BitCast<uint64>(strtod(("1e" + std::to_string(int(bits % 50) - 25)).c_str(), nullptr)) + (bits >> 8) % 5 - 2); break;
		}
		if (v != v)
			v = 0.0;
		sPush(values, v);
		sText(o, v);
	}
	i.mWords = values;
}

static void sSpecialText(In &, Out &o)
{
	for (float v : { 0.0f, -0.0f, INFINITY, -INFINITY, NAN, FLT_MIN, FLT_MAX, -FLT_MAX, 1.0e-45f, -1.0e-45f, 0.0001f, 0.00001f, 999999999.0f, 1.0e9f, 123456789.0f, 100000.0f })
		sText(o, v);
	for (double v : { 0.0, -0.0, double(INFINITY), -double(INFINITY), double(NAN), DBL_MIN, DBL_MAX, -DBL_MAX, 4.9406564584124654e-324, 0.0001, 0.00001, 99999999999999999.0, 1.0e16, 1.0e17, 0.1 })
		sText(o, v);
}

static void sFill(In &i, TestSerializable &o)
{
	o.mUInt8 = uint8(i.Int(0, 255));
	o.mUInt16 = uint16(i.Int(0, 65535));
	o.mInt = int(i.Bits());
	o.mUInt32 = i.Bits();
	o.mUInt64 = i.Bits();
	o.mUInt64 |= uint64(i.Bits()) << 32;
	o.mFloat = i.F();
	o.mDouble = i.D();
	o.mBool = i.Int(0, 1) != 0;
	i.V3().StoreFloat3(&o.mFloat3);
	i.V4().StoreFloat4(&o.mFloat4);
	i.D3().StoreDouble3(&o.mDouble3);
	o.mQuat = Quat(i.V4());
	o.mVec3 = i.V3();
	o.mDVec3 = i.D3();
	o.mVec4 = i.V4();
	o.mUVec4 = i.U4();
	Vec4 x = i.V4(), y = i.V4(), z = i.V4(), w = i.V4();
	o.mMat44 = Mat44(x, y, z, w);
	x = i.V4(); y = i.V4(); z = i.V4();
	o.mDMat44 = DMat44(x, y, z, i.D3());
	for (int n = i.Int(0, 12); n > 0; --n)
		o.mString.push_back("\"\\\n\t ntx{"[i.Int(0, 8)]);
	o.mBase2 = i.Bits();
	o.mEnum = TestEnum(i.Int(0, 2));
	for (int n = i.Int(0, 3); n > 0; --n)
		o.mIntVector.push_back(int(i.Bits()));
	for (int n = i.Int(0, 10); n > 0; --n)
		o.mBoolVector.push_back(i.Int(0, 1) != 0);
	for (float &v : o.mFloatVector)
		v = i.F();
	for (Array<float> &a : o.mArrayOfVector)
		for (int n = i.Int(0, 2); n > 0; --n)
			a.push_back(i.F());
	for (int n = i.Int(0, 2); n > 0; --n)
	{
		o.mVectorOfVector.emplace_back();
		for (int m = i.Int(0, 2); m > 0; --m)
			o.mVectorOfVector.back().push_back(int(i.Bits()));
	}
}

/// 3 objects: each can refer to the later ones, one of them can be shared
static void sWriteObject(In &i, Out &o)
{
	Ref<TestSerializable> objects[4]; // The last is null
	for (int n = 0; n < 3; ++n)
	{
		objects[n] = new TestSerializable;
		if (n < 2)
			sFill(i, *objects[n]);
	}
	for (int n = 0; n < 3; ++n)
	{
		objects[n]->mReference = objects[i.Int(n + 1, 3)];
		objects[n]->mPointer = objects[n]->mReference;
		objects[n]->mReferenceConst = objects[i.Int(n + 1, 3)];
	}
	std::ostringstream stream;
	bool text = i.Int(0, 1) != 0;
	ObjectStreamOut::sWriteObject(stream, text? ObjectStream::EStreamType::Text : ObjectStream::EStreamType::Binary, *objects[0]);
	sBytes(o.mWords, stream.str());
}

static void sWriteCurve(In &i, Out &o)
{
	LinearCurve curve;
	for (int n = i.Int(0, 3); n > 0; --n)
	{
		float x = i.F();
		curve.AddPoint(x, i.F());
	}
	std::ostringstream text, binary;
	ObjectStreamOut::sWriteObject(text, ObjectStream::EStreamType::Text, curve);
	ObjectStreamOut::sWriteObject(binary, ObjectStream::EStreamType::Binary, curve);
	sBytes(o.mWords, text.str());
	sBytes(o.mWords, binary.str());
}

/// Text files with other attributes than the class: C++ skips or converts them. The input is the file.
static void sReadOther(In &i, Out &o)
{
	static const char *cAttributes[][2] = {
		{ "mReferenceConst instance TestSerializable", "2" }, { "mUInt8 uint8", "7" }, { "mUInt64 uint64", "12345678901" }, { "mBool bool", "True" },
		{ "mVec3 dvec3", "1.5 2.1 1e10" }, { "mDVec3 vec3", "0.1 -2.5 3" },	// Converted
		{ "mFloat double", "9" }, { "mIntVector int", "9" }, { "mQuat vec4", "1 2 3 4" }, { "mEnum int", "1" },	// Another type
		{ "mReference pointer TestSerializable", "2" },	// Only the declaration differs
		{ "mPointer pointer TestSerializable", "00000002" }, { "mReference instance TestSerializable", "3" },
		{ "mString string", "\"a \\\"b\\\" \\n\\q\\\\\"" }, { "mIntVector array int", "2 -5 6" }, { "mFloatVector array float", "3 1 2 0.3" },
		{ "mVectorOfVector array array int", "2 1 5 2 6 7" }, { "mEnum uint32", "2" },
		{ "mGone1 array float", "2 5 6" }, { "mGone2 instance Gone", "5 1 2" }, { "mGone3 array instance Gone", "2 5 0 6 1 A" }, { "mGone4 pointer Gone", "4" },
		{ "mGone5 string", "\"x y\"" }, { "mGone6 dmat44", "1 2 3 4 5 6 7 8 9 10 11 12 13 14 15" }, { "mGone7 array array uint16", "1 2 5 6" }
	};
	Array<int> used = { 0 }; // The first one, so that something else than mPointer owns the object
	for (int n = i.Int(0, 12); n > 0; --n)
		used.push_back(i.Int(0, int(std::size(cAttributes)) - 1));
	i.mWords.clear();
	String file = "TOS 1.00\r\ndeclare TestSerializable " + String(std::to_string(used.size()).c_str());
	for (int a : used)
		file += String("\r\n  ") + cAttributes[a][0];
	file += "\r\ndeclare Gone 2 x float y array pointer Gone";
	for (const char *id : { "1", "3", "2" }) // 2 is the last, 3 is not referred to by all
	{
		file += String("\r\nobject Gone 4 1.5 1 0\r\nobject TestSerializable ") + id;
		for (int a : used)
			file += String("\v ") + (*id != '1' && strstr(cAttributes[a][0], " TestSerializable") != nullptr? "0" : cAttributes[a][1]);
	}
	sBytes(i.mWords, std::string(file.c_str()));

	Factory::sInstance->Register(JPH_RTTI(TestSerializable));
	std::istringstream stream(file.c_str());
	TestSerializable *object = nullptr;
	bool result = ObjectStreamIn::sReadObject(stream, object);
	o(result);
	if (!result)
		return;
	std::ostringstream again;
	ObjectStreamOut::sWriteObject(again, ObjectStream::EStreamType::Binary, *object);
	sBytes(o.mWords, again.str());
}

static Register sObjectStream("core.object_stream", {
	{ "float_text", sFloatText },
	{ "double_text", sDoubleText },
	{ "special_text", sSpecialText },
	{ "write_object", sWriteObject },
	{ "write_curve", sWriteCurve },
	{ "read_other", sReadOther },
});
