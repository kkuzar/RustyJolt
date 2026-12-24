// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"
#include <Jolt/Core/Factory.h>
#include <Jolt/RegisterTypes.h>
#include <cstring>
#include <filesystem>
#include <fstream>

static int sFill = -1;

/// Fills all new memory with one byte, so that two runs with different bytes show which state bytes are garbage
void InstallFillAllocator(int inFill)
{
	sFill = inFill;
	Allocate = [](size_t inSize) { void *p = malloc(inSize); memset(p, sFill, inSize); return p; };
	Reallocate = [](void *inBlock, size_t inOldSize, size_t inNewSize) {
		void *p = realloc(inBlock, inNewSize);
		if (inNewSize > inOldSize)
			memset(static_cast<char *>(p) + inOldSize, sFill, inNewSize - inOldSize);
		return p;
	};
	Free = [](void *inBlock) { free(inBlock); };
	AlignedAllocate = [](size_t inSize, size_t inAlignment) {
		void *p = nullptr;
		if (posix_memalign(&p, inAlignment < sizeof(void *)? sizeof(void *) : inAlignment, inSize) != 0)
			abort();
		memset(p, sFill, inSize);
		return p;
	};
	AlignedFree = [](void *inBlock) { free(inBlock); };
}

std::map<std::string, std::vector<std::pair<std::string, Function>>> &GetModules()
{
	static std::map<std::string, std::vector<std::pair<std::string, Function>>> modules;
	return modules;
}

static void sWrite(std::ofstream &ioFile, const Words &inWords)
{
	// All supported hosts are little endian
	ioFile.write(reinterpret_cast<const char *>(inWords.data()), std::streamsize(inWords.size() * sizeof(uint32)));
}

static void sRun(const Function &inFunction, In &ioIn, Out &outOut)
{
#ifdef __ARM_NEON
	gToIntDiffers = false;
#endif
	inFunction(ioIn, outOut);
}

/// File: "JGV1", number of functions; per function: name length, name padded to 4 bytes, number of records;
/// per record: number of input words, number of output words, the words. All numbers are little endian u32.
static bool sWriteModule(const std::string &inPath, const std::vector<std::pair<std::string, Function>> &inFunctions, uint32 inSeed, uint32 inCount)
{
	std::ofstream file(inPath, std::ios::binary);
	file.write("JGV1", 4);
	sWrite(file, { uint32(inFunctions.size()) });
	for (const auto &[name, function] : inFunctions)
	{
		std::string padded = name;
		padded.resize((name.size() + 3) & ~size_t(3));
		sWrite(file, { uint32(name.size()) });
		file.write(padded.data(), std::streamsize(padded.size()));
		sWrite(file, { inCount });
		for (uint32 i = 0; i < inCount; ++i)
		{
			// Other inputs when the result on NEON is not the reference, see ToInt.h
			uint32 seed = uint32(HashBytes(name.data(), uint(name.size()), inSeed)) + i;
			In in(seed);
			Out out;
			sRun(function, in, out);
			while (gToIntDiffers)
			{
				in = In(seed += inCount);
				out = Out();
				sRun(function, in, out);
			}
			sWrite(file, { uint32(in.mWords.size()), uint32(out.mWords.size()) });
			sWrite(file, in.mWords);
			sWrite(file, out.mWords);
		}
	}
	file.close();
	return file.good();
}

#ifndef ORACLE_DRAW
int TraceScene(const std::string &inScene, int inSteps, int inThreads, const char *inPath);
#endif

int main(int inArgc, char **inArgv)
{
	if (inArgc == 2 && std::string(inArgv[1]) == "modules")
	{
		for (const auto &[module, functions] : GetModules())
			printf("%s\n", module.c_str());
		return 0;
	}
	// The one module to write, so that golden.sh can run a process for each. A record does not depend on the other modules
	const char *only = getenv("ORACLE_MODULE");
	if (only != nullptr && GetModules().count(only) == 0)
	{
		fprintf(stderr, "no module %s\n", only);
		return 1;
	}

	bool trace = inArgc > 1 && std::string(inArgv[1]) == "trace";
	int count = inArgc > 2? atoi(inArgv[2]) : 32;
	if (trace? inArgc < 6 || inArgc > 7 || atoi(inArgv[3]) < 0 || atoi(inArgv[4]) < 1 : inArgc < 2 || inArgc > 5 || count < 1)
	{
		fprintf(stderr, "usage: jolt-oracle <output directory> [records per function = 32] [seed = 1] [byte that fills new memory]\n"
			"       jolt-oracle trace <scene or *.scene> <steps, 0 = as in the file> <threads> <output file, *.jgt or *.jgh> [byte that fills new memory]\n");
		return 1;
	}

#ifdef ORACLE_DRAW
	if (trace) // This build has no traces
		return 1;
#endif
	int fill = trace? 6 : 4;
	if (inArgc > fill)
		InstallFillAllocator(atoi(inArgv[fill]));
	else
		RegisterDefaultAllocator();
	Factory::sInstance = new Factory();
	RegisterTypes();

#ifndef ORACLE_DRAW
	if (trace)
		return TraceScene(inArgv[2], atoi(inArgv[3]), atoi(inArgv[4]), inArgv[5]);
#endif

	uint32 seed = inArgc > 3? uint32(atoi(inArgv[3])) : 1;
	std::filesystem::create_directories(inArgv[1]);
	for (const auto &[module, functions] : GetModules())
		if ((only == nullptr || module == only) && !sWriteModule(std::string(inArgv[1]) + "/" + module + ".jgv", functions, seed, uint32(count)))
		{
			fprintf(stderr, "cannot write %s\n", module.c_str());
			return 1;
		}

	UnregisterTypes();
	delete Factory::sInstance;
	return 0;
}
