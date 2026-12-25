// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"
#include <Jolt/Core/StreamWrapper.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Physics/Collision/PhysicsMaterialSimple.h>
#include <Jolt/Physics/Collision/Shape/HeightFieldShape.h>
#include <Jolt/Physics/Collision/Shape/SubShapeID.h>
#include <filesystem>
#include <fstream>
#include <sstream>

namespace { // Other files have types and functions with these names

const PhysicsMaterialList &sPool()
{
	static const PhysicsMaterialList pool = []() {
		PhysicsMaterialList list;
		for (int i = 0; i < 12; ++i)
			list.push_back(new PhysicsMaterialSimple("Material", Color::sGetDistinctColor(i)));
		return list; }();
	return pool;
}

/// The index in the pool, or 100 for the default material
uint32 sPoolIndex(const PhysicsMaterial *inMaterial)
{
	for (uint32 i = 0; i < 12; ++i)
		if (sPool()[i] == inMaterial)
			return i;
	return 100;
}

uint64 sSaved(const Shape &inShape, std::string *outBytes = nullptr)
{
	std::ostringstream stream;
	StreamOutWrapper wrapper(stream);
	inShape.SaveBinaryState(wrapper);
	std::string bytes = stream.str();
	if (outBytes != nullptr)
		*outBytes = bytes;
	return HashBytes(bytes.data(), uint(bytes.size()));
}

/// The size and the bytes, 4 in a word
void sPushBytes(Out &o, const std::string &inBytes)
{
	o(uint32(inBytes.size()));
	for (size_t i = 0; i < inBytes.size(); i += 4)
	{
		uint32 word = 0;
		memcpy(&word, inBytes.data() + i, min<size_t>(4, inBytes.size() - i));
		o(word);
	}
}

/// The positions and holes of all samples
uint64 sPositions(const HeightFieldShape &inShape)
{
	Words words;
	for (uint y = 0; y < inShape.GetSampleCount(); ++y)
		for (uint x = 0; x < inShape.GetSampleCount(); ++x)
		{
			sPush(words, inShape.IsNoCollision(x, y));
			sPush(words, inShape.GetPosition(x, y));
		}
	return HashBytes(words.data(), uint(words.size() * sizeof(uint32)));
}

/// A height for a sample: a hole, or in the range
float sHeight(In &i, float inRange)
{
	return i.Int(0, 11) == 0? HeightFieldShapeConstants::cNoCollisionValue : i.Range(-inRange, inRange);
}

Ref<HeightFieldShapeSettings> sSettings(In &i, float &outRange)
{
	Ref<HeightFieldShapeSettings> settings = new HeightFieldShapeSettings;
	int block = i.Int(2, 8);
	uint32 n = uint32(block + i.Int(1, min(3 * block, 24 - block)));
	settings->mSampleCount = n;
	settings->mBlockSize = uint32(block);
	settings->mBitsPerSample = uint32(i.Int(1, 16));
	settings->mOffset = i.V3(-10, 10);
	settings->mScale = i.V3(0.25f, 3);
	if (i.Int(0, 5) == 0)
		settings->mScale.SetY(-settings->mScale.GetY());
	outRange = i.Int(0, 7) == 0? 0.0f : i.Range(0, 20);
	bool all_holes = i.Int(0, 15) == 0;
	for (uint32 s = 0; s < n * n; ++s)
		settings->mHeightSamples.push_back(all_holes? HeightFieldShapeConstants::cNoCollisionValue : sHeight(i, outRange));
	if (i.Int(0, 2) == 0)
	{
		settings->mMinHeightValue = i.Range(-30, 0);
		settings->mMaxHeightValue = i.Range(0, 30);
	}
	int materials = i.Int(0, 6);
	for (int m = 0; m < materials; ++m)
		settings->mMaterials.push_back(sPool()[m]);
	if (materials > 0)
		for (uint32 s = 0; s < (n - 1) * (n - 1); ++s)
			settings->mMaterialIndices.push_back(uint8(i.Int(0, materials - 1)));
	if (i.Int(0, 3) == 0)
		settings->mMaterialsCapacity = uint32(i.Int(0, 40));
	if (i.Int(0, 1) == 0)
		settings->mActiveEdgeCosThresholdAngle = i.Range(-0.1f, 1.0f);
	return settings;
}

/// What the shape tells about itself
void sQueries(In &i, Out &o, const HeightFieldShape &inShape)
{
	AABox bounds = inShape.GetLocalBounds();
	o(bounds.mMin, bounds.mMax, sPositions(inShape));
	uint count = inShape.GetSampleCount();
	for (int n = 0; n < 8; ++n)
	{
		float x = i.Range(-0.5f, float(count)), y = i.Range(-20, 20), z = i.Range(-0.5f, float(count));
		if (i.Int(0, 3) == 0)
			x = floor(x), z = floor(z);
		Vec3 point = inShape.GetPosition(0, 0);
		Vec3 step = inShape.GetPosition(count - 1, count - 1) - point;
		Vec3 position(point.GetX() + x * step.GetX() / float(count - 1), y, point.GetZ() + z * step.GetZ() / float(count - 1));
		Vec3 surface;
		SubShapeID id;
		bool hit = inShape.ProjectOntoSurface(position, surface, id);
		o(hit);
		if (hit)
			o(surface, id.GetValue());
	}
	for (int n = 0; n < 4; ++n)
	{
		uint x = uint(i.Int(0, int(count) - 2)), y = uint(i.Int(0, int(count) - 2)), t = uint(i.Int(0, 1));
		SubShapeID id = SubShapeIDCreator().PushID((x + y * count) * 2 + t, inShape.GetSubShapeIDBitsRecursive()).GetID();
		uint out_x, out_y, out_t;
		inShape.GetSubShapeCoordinates(id, out_x, out_y, out_t);
		o(out_x, out_y, out_t, sPoolIndex(inShape.GetMaterial(id)), sPoolIndex(inShape.GetMaterial(x, y)));
		o(inShape.GetSurfaceNormal(id, Vec3::sZero()));
		Vec3 scale = i.V3(-2, 2);
		Mat44 transform = i.Transform(5);
		Shape::SupportingFace face;
		inShape.GetSupportingFace(id, Vec3::sZero(), scale, transform, face);
		for (Vec3 v : face)
			o(v);
	}
}

void sMaterialState(Out &o, const HeightFieldShape &inShape)
{
	o(uint32(inShape.GetMaterialList().size()));
	for (const PhysicsMaterial *m : inShape.GetMaterialList())
		o(sPoolIndex(m));
}

void sCreate(In &i, Out &o)
{
	float range;
	Ref<HeightFieldShapeSettings> settings = sSettings(i, range);
	float min_value, max_value, scale;
	settings->DetermineMinAndMaxSample(min_value, max_value, scale);
	o(min_value, max_value, scale);
	o(settings->CalculateBitsPerSampleForError(i.Range(0, i.Int(0, 1) == 0? 0.05f : 2.0f)));
	Ref<HeightFieldShape> shape = StaticCast<HeightFieldShape>(settings->Create().Get());
	std::string bytes;
	sSaved(*shape, &bytes);
	sPushBytes(o, bytes);
	o(shape->GetSampleCount(), shape->GetStats().mNumTriangles, shape->GetSubShapeIDBitsRecursive(), shape->GetMinHeightValue(), shape->GetMaxHeightValue());
	sMaterialState(o, *shape);
	sQueries(i, o, *shape);
}

void sEdit(In &i, Out &o)
{
	float range;
	Ref<HeightFieldShapeSettings> settings = sSettings(i, range);
	Ref<HeightFieldShape> shape = StaticCast<HeightFieldShape>(settings->Create().Get());
	int n = int(shape->GetSampleCount());
	int block = int(shape->GetBlockSize());
	int blocks = n / block;
	TempAllocatorMalloc allocator;
	for (int edit = 0; edit < 6; ++edit)
	{
		int kind = i.Int(0, 2);
		// C++ casts (height - offset) / scale of a block to int, which overflows for a height far above the range of the
		// shape and then gives the bottom on x86 and the top on arm64. So the heights stay near the range.
		float low = shape->GetMinHeightValue(), high = shape->GetMaxHeightValue();
		if (kind < 2 && shape->GetStats().mNumTriangles > 0 && abs(high - low) > 0.1f)
		{
			// Heights, some outside of the range of the shape
			int bx = i.Int(0, blocks - 1), by = i.Int(0, blocks - 1);
			int sx = block * i.Int(0, blocks - bx), sy = block * i.Int(0, blocks - by);
			int stride = sx + i.Int(0, 2);
			bool flip = i.Int(0, 1) == 0;
			Array<float> heights(size_t(stride * sy + 1), 0.0f);
			bool all_holes = i.Int(0, 7) == 0;
			for (int y = 0; y < sy; ++y)
				for (int x = 0; x < sx; ++x)
				{
					float part = all_holes? HeightFieldShapeConstants::cNoCollisionValue : sHeight(i, 0.75f);
					heights[y * stride + x] = part == HeightFieldShapeConstants::cNoCollisionValue? part : low + (0.5f + part) * (high - low);
				}
			float threshold = i.Int(0, 1) == 0? i.Range(-0.1f, 1.0f) : 0.996195f;
			const float *first = flip && sy > 0? heights.data() + (sy - 1) * stride : heights.data();
			shape->SetHeights(uint(block * bx), uint(block * by), uint(sx), uint(sy), first, flip? -stride : stride, allocator, threshold);
		}
		else if (kind == 2)
		{
			int x = i.Int(0, n - 2), y = i.Int(0, n - 2);
			int sx = i.Int(0, n - 1 - x), sy = i.Int(0, n - 1 - y);
			PhysicsMaterialList list;
			if (i.Int(0, 2) != 0)
				for (int m = i.Int(1, i.Int(0, 3) == 0? 12 : 3); m > 0; --m)
					list.push_back(sPool()[i.Int(0, 11)]);
			bool use_list = !list.empty();
			int size = int(use_list? list.size() : shape->GetMaterialList().size());
			if (size > 0)
			{
				int stride = sx + i.Int(0, 2);
				Array<uint8> indices(size_t(stride * sy + 1), 0);
				for (int v = 0; v < sy; ++v)
					for (int u = 0; u < sx; ++u)
						indices[v * stride + u] = uint8(i.Int(0, size - 1));
				o(shape->SetMaterials(uint(x), uint(y), uint(sx), uint(sy), indices.data(), stride, use_list? &list : nullptr, allocator));
				Array<uint8> result(size_t(sx * sy + 1), 0);
				shape->GetMaterials(uint(x), uint(y), uint(sx), uint(sy), result.data(), sx);
				for (int v = 0; v < sx * sy; ++v)
					o(uint32(result[v]));
			}
		}
		o(sSaved(*shape));
		sMaterialState(o, *shape);
		// Read a region of blocks
		int bx = i.Int(0, blocks - 1), by = i.Int(0, blocks - 1);
		int sx = block * i.Int(0, blocks - bx), sy = block * i.Int(0, blocks - by);
		Array<float> heights(size_t(sx * sy + 1), 0.0f);
		shape->GetHeights(uint(block * bx), uint(block * by), uint(sx), uint(sy), heights.data(), sx);
		Words words;
		for (int v = 0; v < sx * sy; ++v)
			sPush(words, heights[v]);
		o(HashBytes(words.data(), uint(words.size() * sizeof(uint32))));
	}
	sQueries(i, o, *shape);
	Ref<HeightFieldShape> clone = shape->Clone();
	o(sSaved(*clone), sPositions(*clone));
}

/// The terrain of the samples, only for the first records
void sAsset(In &i, Out &o)
{
	constexpr int n = 1024;
	static const std::vector<float> samples = []() {
		std::vector<float> data(n * n);
		std::ifstream file(std::filesystem::path(__FILE__).parent_path() / "../../third_party/JoltPhysics/Assets/heightfield1.bin", std::ios::binary);
		if (!file.read(reinterpret_cast<char *>(data.data()), std::streamsize(data.size() * sizeof(float))))
		{
			fprintf(stderr, "heightfield1.bin is missing\n");
			exit(1);
		}
		return data; }();

	static int sRecords = 0;
	bool run = sRecords++ < 2;
	sPush(i.mWords, run);
	if (!run)
		return;

	Ref<HeightFieldShapeSettings> settings = new HeightFieldShapeSettings(samples.data(), Vec3(-256, 0, -256), Vec3(0.5f, 1, 0.5f), n);
	settings->mBlockSize = uint32(sRecords == 1? i.Int(2, 4) : i.Int(5, 8));
	settings->mBitsPerSample = uint32(i.Int(1, 16));
	o(settings->CalculateBitsPerSampleForError(0.05f));
	Ref<HeightFieldShape> shape = StaticCast<HeightFieldShape>(settings->Create().Get());
	o(sSaved(*shape), shape->GetLocalBounds().mMin, shape->GetLocalBounds().mMax, sPositions(*shape));

	// A change in the middle and one at the far corner
	int block = int(shape->GetBlockSize()), blocks = int(shape->GetSampleCount()) / block;
	TempAllocatorMalloc allocator;
	for (int edit = 0; edit < 2; ++edit)
	{
		int size = 100 / block;
		int bx = edit == 0? i.Int(1, blocks - size - 1) : blocks - size;
		int by = edit == 0? i.Int(1, blocks - size - 1) : blocks - size;
		Array<float> heights(size_t(Square(size * block)), 0.0f);
		shape->GetHeights(uint(bx * block), uint(by * block), uint(size * block), uint(size * block), heights.data(), size * block);
		float raise = i.Range(-5, 5);
		for (float &h : heights)
			if (h != HeightFieldShapeConstants::cNoCollisionValue)
				h += raise;
		shape->SetHeights(uint(bx * block), uint(by * block), uint(size * block), uint(size * block), heights.data(), size * block, allocator);
		o(sSaved(*shape));
	}
}
}

static Register sHeightField("phys.height_field", {
	{ "create", sCreate },
	{ "edit", sEdit },
	{ "asset", sAsset },
});
