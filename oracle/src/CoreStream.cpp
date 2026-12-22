// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"
#include <Jolt/Core/LinearCurve.h>
#include <Jolt/Core/StreamUtils.h>
#include <Jolt/Core/StreamWrapper.h>
#include <Jolt/Physics/Collision/PhysicsMaterialSimple.h>
#include <sstream>

using MaterialArray = Array<RefConst<PhysicsMaterial>>;

/// Adds the number of bytes and the bytes, padded to 4
static void sBytes(Out &o, std::string inBytes)
{
	o(uint32(inBytes.size()));
	inBytes.resize((inBytes.size() + 3) & ~size_t(3));
	for (size_t b = 0; b < inBytes.size(); b += 4)
	{
		uint32 word;
		memcpy(&word, inBytes.data() + b, 4);
		o(word);
	}
}

/// inWrite writes values and inRead reads them again. The output is the bytes, and if reading them fails when they are cut at a random place.
template <class W, class R>
static void sWriteRead(In &i, Out &o, const W &inWrite, const R &inRead)
{
	std::stringstream data;
	StreamOutWrapper out(data);
	inWrite(out);
	std::string bytes = data.str();

	uint32 cut = i.Bits() % uint32(bytes.size() + 1);
	std::stringstream cut_data(bytes.substr(0, cut));
	StreamInWrapper in(cut_data);
	inRead(in);
	o(in.IsEOF() || in.IsFailed());
	sBytes(o, bytes);
}

/// Text of at most 20 ASCII characters
static String sText(In &i)
{
	int length = i.Int(0, 20);
	String s;
	for (int c = 0; c < length; ++c)
		s.push_back(char(i.Int(0, 127)));
	return s;
}

static DMat44 sDMat44(In &i)
{
	Vec4 x = i.V4(), y = i.V4(), z = i.V4();
	return DMat44(x, y, z, i.D3());
}

static void sNumbers(In &i, Out &o)
{
	uint8 a = uint8(i.Int(0, 255));
	uint16 b = uint16(i.Int(0, 65535));
	int c = int(i.Bits());
	uint32 d = i.Bits();
	uint64 e = i.Bits(); e |= uint64(i.Bits()) << 32;
	float f = i.F();
	double g = i.D();
	bool h = i.Int(0, 1) != 0;
	Real r = Real(i.D());
	sWriteRead(i, o,
		[&](StreamOut &s) { s.Write(a); s.Write(b); s.Write(c); s.Write(d); s.Write(e); s.Write(f); s.Write(g); s.Write(h); s.Write(r); },
		[&](StreamIn &s) { s.Read(a); s.Read(b); s.Read(c); s.Read(d); s.Read(e); s.Read(f); s.Read(g); s.Read(h); s.Read(r); });
}

static void sVectors(In &i, Out &o)
{
	Vec3 a = i.V3();
	DVec3 b = i.D3();
	Vec4 c = i.V4();
	UVec4 d = i.U4();
	Quat e(i.V4());
	Vec4 x = i.V4(), y = i.V4(), z = i.V4(), w = i.V4();
	Mat44 f(x, y, z, w);
	DMat44 g = sDMat44(i);
	Float3 h; i.V3().StoreFloat3(&h);
	Float4 j; i.V4().StoreFloat4(&j);
	Double3 k; i.D3().StoreDouble3(&k);
	Color l(i.Bits());
	RVec3 r(i.D3());
	sWriteRead(i, o,
		[&](StreamOut &s) { s.Write(a); s.Write(b); s.Write(c); s.Write(d); s.Write(e); s.Write(f); s.Write(g); s.Write(h); s.Write(j); s.Write(k); s.Write(l); s.Write(r); },
		[&](StreamIn &s) { s.Read(a); s.Read(b); s.Read(c); s.Read(d); s.Read(e); s.Read(f); s.Read(g); s.Read(h); s.Read(j); s.Read(k); s.Read(l); s.Read(r); });
}

static void sArrays(In &i, Out &o)
{
	Array<uint8> a;
	Array<Vec3> b;
	Array<DVec3> c;
	Array<DMat44> d;
	Array<Float3> e;
	Array<String> f;
	float g[3];
	for (int n = i.Int(0, 5); n > 0; --n)
		a.push_back(uint8(i.Int(0, 255)));
	for (int n = i.Int(0, 3); n > 0; --n)
		b.push_back(i.V3());
	for (int n = i.Int(0, 3); n > 0; --n)
		c.push_back(i.D3());
	for (int n = i.Int(0, 2); n > 0; --n)
		d.push_back(sDMat44(i));
	for (int n = i.Int(0, 3); n > 0; --n)
	{
		Float3 v;
		i.V3().StoreFloat3(&v);
		e.push_back(v);
	}
	for (int n = i.Int(0, 3); n > 0; --n)
		f.push_back(sText(i));
	for (float &v : g)
		v = i.F();
	String h = sText(i);
	sWriteRead(i, o,
		[&](StreamOut &s) { s.Write(a); s.Write(b); s.Write(c); s.Write(d); s.Write(e); s.Write(f, [](const String &inS, StreamOut &ioS) { ioS.Write(inS); }); s.Write(g); s.Write(h); },
		[&](StreamIn &s) { s.Read(a); s.Read(b); s.Read(c); s.Read(d); s.Read(e); s.Read(f, [](StreamIn &ioS, String &outS) { ioS.Read(outS); }); s.Read(g); s.Read(h); });
}

/// References to a few shared materials, with null references, then one reference without a map
static void sObjects(In &i, Out &o)
{
	Ref<PhysicsMaterial> materials[4]; // The first is null
	for (int m = 1; m < 4; ++m)
	{
		String name = sText(i);
		materials[m] = new PhysicsMaterialSimple(name, Color(i.Bits()));
	}
	MaterialArray array;
	for (int n = i.Int(0, 8); n > 0; --n)
		array.push_back(materials[i.Int(0, 3)]);
	sWriteRead(i, o,
		[&](StreamOut &s) {
			StreamUtils::ObjectToIDMap<PhysicsMaterial> map;
			StreamUtils::SaveObjectArray(s, array, &map);
			StreamUtils::SaveObjectReference<PhysicsMaterial>(s, materials[1], &map);
			StreamUtils::SaveObjectReference<PhysicsMaterial>(s, materials[1], nullptr);
		},
		[&](StreamIn &s) {
			// The functions of C++ return null references without an error when they cannot read a number, the stream does fail
			StreamUtils::IDToObjectMap<PhysicsMaterial> map;
			if (StreamUtils::RestoreObjectArray<MaterialArray>(s, map).HasError())
				return;
			for (int n = 0; n < 2; ++n)
				if (StreamUtils::RestoreObjectReference(s, map).HasError())
					return;
		});
}

/// Few different x, so that some are equal
static void sLinearCurve(In &i, Out &o)
{
	LinearCurve curve;
	for (int n = i.Int(0, 3) * i.Int(0, 20); n > 0; --n)
	{
		float x = 0.3f * float(i.Int(-20, 20));
		curve.AddPoint(x, i.F(cNoNegativeZero));
	}
	curve.Sort();
	for (int n = 0; n < 10; ++n)
		o(curve.GetValue(0.1f * float(i.Int(-65, 65))));
	sWriteRead(i, o, [&](StreamOut &s) { curve.SaveBinaryState(s); }, [&](StreamIn &s) { curve.RestoreBinaryState(s); });
}

/// Points in any order, and NaN: std::lower_bound decides which points are used
static void sUnsortedCurve(In &i, Out &o)
{
	auto draw = [&i]() { int x = i.Int(-6, 6); return x == 6? NAN : 0.3f * float(x); };
	LinearCurve curve;
	for (int n = i.Int(0, 12); n > 0; --n)
	{
		float x = draw();
		curve.AddPoint(x, i.F(cNoNegativeZero));
	}
	for (int n = 0; n < 10; ++n)
		o(curve.GetValue(draw()));
}

static Register sStream("core.stream", {
	{ "numbers", sNumbers },
	{ "vectors", sVectors },
	{ "arrays", sArrays },
	{ "objects", sObjects },
	{ "linear_curve", sLinearCurve },
	{ "unsorted_curve", sUnsortedCurve },
	{ "class_hash", [](In &, Out &o) { o(JPH_RTTI(LinearCurve)->GetHash(), JPH_RTTI(LinearCurve::Point)->GetHash(), JPH_RTTI(PhysicsMaterialSimple)->GetHash()); } },
});
