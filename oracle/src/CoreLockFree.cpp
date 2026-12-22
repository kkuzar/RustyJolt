// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"
#include <Jolt/Core/FixedSizeFreeList.h>
#include <Jolt/Core/LockFreeHashMap.h>

// Both containers are used by one thread here: a random sequence of operations, then everything that is left.

static void sFreeList(In &i, Out &o)
{
	using List = FixedSizeFreeList<uint32>;
	List list;
	uint32 max_objects = uint32(i.Int(0, 20)), page_size = 1U << i.Int(0, 4);
	list.Init(max_objects, page_size);
	std::vector<uint32> used;
	List::Batch batch;
	auto construct = [&]() { uint32 index = list.ConstructObject(0U); o(index); if (index != List::cInvalidObjectIndex) used.push_back(index); return index != List::cInvalidObjectIndex; };
	auto take = [&]() { size_t at = i.Bits() % used.size(); uint32 index = used[at]; used.erase(used.begin() + std::ptrdiff_t(at)); return index; };
	for (int n = i.Int(0, 80); n > 0; --n)
	{
		int op = i.Int(0, 9);
		if (op < 5 || used.empty())
			construct();
		else if (op < 7)
			list.DestructObject(take());
		else if (op < 9)
			list.AddObjectToBatch(batch, take());
		else
		{
			list.DestructObjectBatch(batch);
			batch = List::Batch();
		}
	}
	list.DestructObjectBatch(batch);
	while (construct()) { }
}

// The two maps of ContactConstraintManager::ManifoldCache, with the same sizes and alignments
struct alignas(uint64) PairKey { bool operator == (const PairKey &inRHS) const { return mV[0] == inRHS.mV[0] && mV[1] == inRHS.mV[1]; } uint32 mV[2]; };
struct ManifoldKey { bool operator == (const ManifoldKey &inRHS) const { return memcmp(mV, inRHS.mV, sizeof(mV)) == 0; } uint32 mV[4]; };
struct PairValue { uint32 mV[7]; };
struct ManifoldValue { uint32 mV[15]; };
static_assert(sizeof(LockFreeHashMap<PairKey, PairValue>::KeyValue) == 40);
static_assert(sizeof(LockFreeHashMap<ManifoldKey, ManifoldValue>::KeyValue) == 80);

template <class Map> static void sAll(Out &o, Map &ioMap)
{
	Array<const typename Map::KeyValue *> all;
	static_cast<const Map &>(ioMap).GetAllKeyValues(all);
	o(uint32(all.size()));
	size_t n = 0;
	for (typename Map::KeyValue &kv : ioMap)
	{
		if (&kv != all[n++])
			abort();
		o(ioMap.ToHandle(&kv), kv.GetKey().mV[1], kv.GetValue().mV[0]);
	}
}

static void sHashMap(In &i, Out &o)
{
	uint32 block_size = 8 * uint32(i.Int(10, 40));
	// Often a few bytes more than whole blocks: the last block is then too small for anything
	uint32 size = block_size * uint32(i.Int(0, 12));
	size += uint32(i.Int(0, 1) == 0? i.Int(0, 3) : i.Int(0, int(block_size)));
	LFHMAllocator allocator;
	allocator.Init(size);
	LockFreeHashMap<PairKey, PairValue> pairs(allocator);
	LockFreeHashMap<ManifoldKey, ManifoldValue> manifolds(allocator);
	pairs.Init(16);
	manifolds.Init(16);
	for (int rounds = i.Int(1, 3); rounds > 0; --rounds)
	{
		// Two threads whose blocks interleave
		LFHMAllocatorContext contexts[] = { { allocator, block_size }, { allocator, block_size } };
		for (int n = i.Int(0, 80); n > 0; --n)
		{
			LFHMAllocatorContext &context = contexts[i.Int(0, 1)];
			uint32 key = uint32(i.Int(0, 60));
			uint64 hash = key * 0x9e3779b97f4a7c15ULL;
			int points = i.Int(0, 4);
			uint32 handle = 0xffffffffU;
			bool found;
			if (points == 0)
			{
				PairKey k { { 7, key } };
				const auto *kv = pairs.Find(k, hash);
				found = kv != nullptr;
				if (!found)
				{
					auto *created = pairs.Create(context, k, hash, 0);
					if (created != nullptr)
						for (uint32 &v : created->GetValue().mV)
							v = uint32(n);
					kv = created;
				}
				if (kv != nullptr)
					handle = pairs.ToHandle(kv);
			}
			else
			{
				ManifoldKey k { { 7, key, 8, 9 } };
				const auto *kv = manifolds.Find(k, hash);
				found = kv != nullptr;
				if (!found)
				{
					int extra = (points - 1) * 28;
					auto *created = manifolds.Create(context, k, hash, extra);
					if (created != nullptr)
						for (uint32 *v = created->GetValue().mV, *end = v + 15 + extra / 4; v < end; ++v)
							*v = uint32(n);
					kv = created;
				}
				if (kv != nullptr)
					handle = manifolds.ToHandle(kv);
			}
			o(found, handle);
		}
		sAll(o, pairs);
		sAll(o, manifolds);
		pairs.Clear();
		manifolds.Clear();
		allocator.Clear();
		pairs.SetNumBuckets(1U << i.Int(2, 4));
		manifolds.SetNumBuckets(1U << i.Int(2, 4));
	}
}

static Register sLockFree("core.lock_free", {
	{ "fixed_size_free_list", sFreeList },
	{ "lock_free_hash_map", sHashMap },
});
