// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"
#include <Jolt/Core/BinaryHeap.h>
#include <Jolt/Core/QuickSort.h>
#include <Jolt/Core/StaticArray.h>
#include <Jolt/Core/UnorderedMap.h>
#include <Jolt/Core/UnorderedSet.h>

static uint64 sBits64(In &i)				{ uint64 low = i.Bits(); return low | uint64(i.Bits()) << 32; }

// Random text of at most 20 characters from 1 to 127
static String sText(In &i)
{
	int length = i.Int(0, 20);
	String s;
	for (int c = 0; c < length; ++c)
		s.push_back(char(i.Int(1, 127)));
	return s;
}

static Register sHash("core.hash", {
	{ "bytes", [](In &i, Out &o) { uint64 seed = sBits64(i); int n = i.Int(0, 20); Array<uint8> d; for (int b = 0; b < n; ++b) d.push_back(uint8(i.Int(0, 255))); o(HashBytes(d.data(), uint(n), seed)); } },
	{ "string", [](In &i, Out &o) { String s = sText(i); o(Hash<String> { } (s), Hash<std::string_view> { } (s), Hash<const char *> { } (s.c_str())); } },
	{ "hash64", [](In &i, Out &o) { o(Hash64(sBits64(i))); } },
	{ "integers", [](In &i, Out &o) { uint32 a = i.Bits(); uint64 b = sBits64(i); o(Hash<int> { } (int(a)), Hash<uint32> { } (a), Hash<uint64> { } (b)); } },
	{ "floats", [](In &i, Out &o) { float a = i.F(); double b = i.D(); o(Hash<float> { } (a), Hash<double> { } (b)); } },
	{ "combine", [](In &i, Out &o) { uint64 seed = sBits64(i); uint32 a = i.Bits(); float b = i.F(); HashCombine(seed, a); o(seed); HashCombine(seed, b); o(seed); } },
	{ "args", [](In &i, Out &o) { float a = i.F(), b = i.F(), c = i.F(); o(HashCombineArgs(a, b, c)); } },
	{ "static_array", [](In &i, Out &o) { int n = i.Int(0, 8); StaticArray<uint32, 8> a; for (int e = 0; e < n; ++e) a.push_back(i.Bits()); o(a.GetHash()); } },
});

// The functions below make many random operations from one recorded seed. The output is a hash of everything that
// happens: each comparison with its arguments, and the order of all elements.

namespace { // Another file has a type with this name
struct Item
{
	float		mKey;
	uint32		mID;
};
}

static Array<Item> sItems(std::mt19937 &ioRandom, uint32 inCount, int inKind)
{
	Array<Item> items;
	for (uint32 id = 0; id < inCount; ++id)
	{
		uint32 r = ioRandom() >> 8;
		float key = 0.0f;
		switch (inKind)
		{
		case 0:		key = float(r); break;
		case 1:		key = float(r % 8); break;
		case 2:		key = float(id / 2); break;
		case 3:		key = -float(id / 2); break;
		case 4:		break;
		default:	key = r % 5 == 0? NAN : float(r % 50); break;
		}
		items.push_back({ key, id });
	}
	return items;
}

template <class F>
static void sSort(In &i, Out &o, const F &inSort)
{
	std::mt19937 random(i.Bits());
	int kind = i.Int(0, 5);
	for (uint32 count : { 0, 1, 2, 3, 5, 31, 32, 33, 34, 50, 100, 257, 1000 })
	{
		uint64 hash = 0;
		Array<Item> items = sItems(random, count, kind);
		inSort(items, [&hash](const Item &inLHS, const Item &inRHS) { HashCombine(hash, inLHS.mID); HashCombine(hash, inRHS.mID); return inLHS.mKey < inRHS.mKey; });
		for (const Item &item : items)
			HashCombine(hash, item.mID);
		o(hash);
	}
}

static Register sSorts("core.sort", {
	{ "insertion_sort", [](In &i, Out &o) { sSort(i, o, [](Array<Item> &ioItems, auto inLess) { InsertionSort(ioItems.begin(), ioItems.end(), inLess); }); } },
	{ "quick_sort", [](In &i, Out &o) { sSort(i, o, [](Array<Item> &ioItems, auto inLess) { QuickSort(ioItems.begin(), ioItems.end(), inLess); }); } },
	{ "binary_heap", [](In &i, Out &o) {
		std::mt19937 random(i.Bits());
		uint64 hash = 0;
		auto less = [&hash](const Item &inLHS, const Item &inRHS) { HashCombine(hash, inLHS.mID); HashCombine(hash, inRHS.mID); return inLHS.mKey < inRHS.mKey; };
		Array<Item> heap;
		for (const Item &item : sItems(random, 1000, i.Int(0, 5)))
		{
			heap.push_back(item);
			BinaryHeapPush(heap.begin(), heap.end(), less);
			while (!heap.empty() && random() % 5 < 2)
			{
				BinaryHeapPop(heap.begin(), heap.end(), less);
				HashCombine(hash, heap.back().mID);
				heap.pop_back();
			}
			for (const Item &h : heap)
				HashCombine(hash, h.mID);
		}
		o(hash);
	} },
});

// Many keys start at the same bucket, so that searches look at many groups of 16 buckets
struct BadHash
{
	uint64		operator () (int inValue) const						{ return uint64(inValue % 5) * 128000 + uint64(inValue & 1); }
};

using Map = UnorderedMap<int, int>;
using Set = UnorderedSet<int, BadHash>;

static bool sInsert(Map &ioMap, int inKey, int inValue)				{ return ioMap.try_emplace(inKey, inValue).second; }
static bool sInsert(Set &ioSet, int inKey, int)						{ return ioSet.insert(inKey).second; }
static void sHashElement(uint64 &ioHash, const Map::value_type &inV) { HashCombine(ioHash, inV.first); HashCombine(ioHash, inV.second); }
static void sHashElement(uint64 &ioHash, int inV)					{ HashCombine(ioHash, inV); }

template <class Table>
static void sHashTable(uint64 &ioHash, const Table &inTable)
{
	HashCombine(ioHash, inTable.bucket_count());
	for (const auto &v : inTable)
		sHashElement(ioHash, v);
}

template <class Table>
static void sHashTableOperations(In &i, Out &o)
{
	std::mt19937 random(i.Bits());
	uint32 num_keys = uint32(i.Int(1, 60));
	num_keys *= num_keys;
	Table table;
	uint64 hash = 0;
	for (int step = 1; step <= 4000; ++step)
	{
		uint32 operation = random() % 2000;
		int key = int(random() % num_keys);
		if (operation < 960)
			HashCombine(hash, uint32(sInsert(table, key, step)));
		else if (operation < 1880)
			HashCombine(hash, uint32(table.erase(key)));
		else if (operation < 1980)
		{
			auto it = table.find(key);
			if (it != table.end())
				sHashElement(hash, *it);
		}
		else if (operation < 1988)
		{
			if (table.bucket_count() > 0) // C++ writes to a null pointer without buckets
				table.rehash(0);
		}
		else if (operation < 1994)
			table.reserve(uint32(key));
		else if (operation < 1998)
			sHashTable(hash, Table(table));
		else if (operation < 1999)
			table.ClearAndKeepMemory();
		else
			table.clear();
		HashCombine(hash, table.size());
		if (step % 20 == 0)
			sHashTable(hash, table);
		if (step % 500 == 0)
			o(hash);
	}
}

// Consecutive keys start at consecutive buckets
struct LinearHash
{
	uint64		operator () (int inValue) const						{ return uint64(inValue) << 7 | uint64(inValue & 0x7f); }
};

// A full table with just less, exactly and just more than the number of deleted buckets for which it is rehashed instead of grown
static void sLoadLimit(In &i, Out &o)
{
	int num_buckets = 32 << i.Int(0, 4);
	int first = i.Int(0, 1000);
	for (int num_deleted = num_buckets / 8 - 1; num_deleted <= num_buckets / 8 + 1; ++num_deleted)
	{
		// Each bucket is the first choice of 2 keys, so the elements fill one range and half of them are not in their best bucket
		UnorderedMap<int, int, LinearHash> map;
		int half = num_buckets * 7 / 16;
		for (int key = first; key < first + half; ++key)
			map.try_emplace(key, ~key);
		for (int key = first + 1024; key < first + 1024 + half; ++key)
			map.try_emplace(key, ~key);

		// These are in the middle of the range, so their buckets become deleted and not empty
		for (int key = first + 1024; key < first + 1024 + num_deleted; ++key)
			map.erase(key);

		uint64 hash = 0;
		sHashTable(hash, map);
		o(map.bucket_count());
		map.try_emplace(first + 2048, 1);
		sHashTable(hash, map);
		o(map.bucket_count(), hash);
	}
}

static Register sTables("core.hash_table", {
	{ "unordered_map", sHashTableOperations<Map> },
	{ "unordered_set", sHashTableOperations<Set> },
	{ "load_limit", sLoadLimit },
});
