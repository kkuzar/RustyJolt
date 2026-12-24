// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

// The shaders of the hair solver, run by the ComputeSystemCPU of Jolt: one dispatch of one group per record.

#include "Oracle.h"
#include <atomic> // HLSLToCPP.h does not include it
#include <Jolt/Compute/CPU/ComputeSystemCPU.h>
#include <Jolt/Shaders/HairStructs.h>
#include <Jolt/Shaders/HairWrapper.h>

namespace HairShadersSolverOracle {

struct Binding
{
	const char *mName;
	Words &		mWords;
	uint		mStride; // In words
};

// The inputs of a record are the buffers as the shader gets them, not the random numbers that made them. Zero words are
// left out: the length, then for each 32 words a mask and the words that are not zero
static void Record(Words &ioRecord, const Words &inBuffer)
{
	ioRecord.push_back(uint32(inBuffer.size()));
	for (size_t at = 0; at < inBuffer.size(); at += 32)
	{
		size_t mask_at = ioRecord.size();
		ioRecord.push_back(0);
		for (size_t b = 0; b < 32 && at + b < inBuffer.size(); ++b)
			if (inBuffer[at + b] != 0)
			{
				ioRecord[mask_at] |= 1u << b;
				ioRecord.push_back(inBuffer[at + b]);
			}
	}
}

// Dispatches one group and records all buffers, and the RW buffers after the dispatch. All RW buffers have floats
static void Run(In &i, Out &o, const char *inShader, uint32 inGroupSize, std::initializer_list<Binding> inConstants, std::initializer_list<Binding> inBuffers, std::initializer_list<Binding> inRWBuffers)
{
	static Ref<ComputeSystem> sSystem = []() {
		Ref<ComputeSystem> system = CreateComputeSystemCPU().Get();
		HairRegisterShaders(static_cast<ComputeSystemCPU *>(system.GetPtr()));
		return system;
	}();
	i.mWords.clear();
	Ref<ComputeQueue> queue = sSystem->CreateComputeQueue().Get();
	queue->SetShader(sSystem->CreateComputeShader(inShader, inGroupSize, 1, 1).Get());
	auto create = [&i](ComputeBuffer::EType inType, const Binding &inBinding)
	{
		Record(i.mWords, inBinding.mWords);
		return sSystem->CreateComputeBuffer(inType, inBinding.mWords.size() / inBinding.mStride, 4 * inBinding.mStride, inBinding.mWords.data()).Get();
	};
	for (const Binding &b : inConstants)
		queue->SetConstantBuffer(b.mName, create(ComputeBuffer::EType::ConstantBuffer, b));
	for (const Binding &b : inBuffers)
		queue->SetBuffer(b.mName, create(ComputeBuffer::EType::Buffer, b));
	std::vector<Ref<ComputeBuffer>> written;
	for (const Binding &b : inRWBuffers)
	{
		written.push_back(create(ComputeBuffer::EType::RWBuffer, b));
		queue->SetRWBuffer(b.mName, written.back());
	}
	queue->Dispatch(1);
	queue->ExecuteAndWait();
	for (const Ref<ComputeBuffer> &buffer : written)
	{
		const float *data = buffer->Map<float>(ComputeBuffer::EMode::Read);
		for (uint64 w = 0; w < buffer->GetSize() * buffer->GetStride() / 4; ++w)
			o(data[w]);
		buffer->Unmap();
	}
}

// The places in HairUpdateContext, in words
enum { NumStrands = 0, NumVertices = 1, GridSizeMin2 = 4, TwoDivDeltaTime = 7, GridSizeMin1 = 8, DeltaTime = 11, GridOffset = 12, HalfDeltaTime = 15, GridScale = 16, SubStepGravity = 20, GridStride = 24, ContextWords = 64 };

// The places in HairMaterial, in words
enum { GlobalPose = 4, SkinGlobalPose = 8, GravityFactor = 12, HairRadius = 16, BendMultiplier = 20, GridVelocityFactor = 24, EnableCollision = 28, EnableLRA = 29, EnableGrid = 30, Friction = 31, ExpLinear = 32, ExpAngular = 33, BendCompliance = 34, StretchCompliance = 35, DensityForce = 36, Inertia = 37, MaxLinear = 38, MaxAngular = 39, MaterialWords = 40 };

static uint32 Draw(In &i, uint32 inEnd)		{ return i.Bits() % inEnd; }
static uint32 PutF(In &, float inValue)		{ return inValue != inValue? 0x7fc00000U : BitCast<uint32>(inValue); }
static uint32 Put(In &, uint32 inValue)		{ return inValue; }

// One of the values, or a random number in [inMin, inMax]
static float Pick(In &i, std::initializer_list<float> inValues, float inMin, float inMax)
{
	uint32 r = i.Bits();
	if ((r & 1) != 0)
		return *(inValues.begin() + (r >> 1) % inValues.size());
	return inMin + (inMax - inMin) * (float(r >> 8) * 0x1p-24f);
}

// A component of a vector. In a wild record it can also be something that is not finite
static float Component(In &i, bool inWild)
{
	static const float cWild[] = { INFINITY, -INFINITY, std::numeric_limits<float>::quiet_NaN(), 1.0e20f, -1.0e20f, FLT_MAX, 1.0e-45f, FLT_MIN };
	uint32 r = i.Bits();
	if (inWild && r % 29 == 0)
		return cWild[(r >> 8) % std::size(cWild)];
	static const float cSpecial[] = { 0.0f, -0.0f, 1.0f, -1.0f, 0.5f };
	if (r % 7 == 0)
		return cSpecial[(r >> 8) % std::size(cSpecial)];
	return 2.0f * (float(r >> 8) * 0x1p-24f) - 1.0f;
}

static void Vector(In &i, Words &w, int inCount, bool inWild, float inScale = 1.0f)
{
	for (int c = 0; c < inCount; ++c)
		w.push_back(PutF(i, inScale * Component(i, inWild)));
}

// A quaternion: the identity, a half turn, a unit quaternion or any 4 numbers
static void Rotation(In &i, Words &w, bool inWild)
{
	uint32 kind = i.Bits() % 8;
	float q[4] = { 0, 0, 0, 0 };
	if (kind < 2)
		q[kind == 0? 3 : i.Bits() % 3] = 1.0f;
	if (kind >= 2)
		for (float &c : q)
			c = Component(i, inWild && kind == 2);
	if (kind >= 4)
	{
		Quat n(q[0], q[1], q[2], q[3]);
		if (n.LengthSq() > 0.01f)
			n.Normalized().GetXYZW().StoreFloat4(reinterpret_cast<Float4 *>(q));
	}
	for (float c : q)
		w.push_back(PutF(i, c));
}

// HairPosition
static void Position(In &i, Words &w, bool inWild)
{
	Vector(i, w, 3, inWild);
	Rotation(i, w, inWild);
}

// The Float4 of a gradient. With equal fractions its multiplier and offset are not finite
static void Sampler(In &i, Words &ioMaterial, uint inAt)
{
	uint32 r = i.Bits();
	float min = Pick(i, { 0.0f, -0.0f, 0.5f, 1.0f }, 0, 1), max = Pick(i, { 0.0f, -0.0f, 0.5f, 1.0f }, 0, 1);
	if (max < min)
		std::swap(min, max);
	float multiplier = Pick(i, { 0.0f, -0.0f, 1.0f, -1.0f }, -2, 2), offset = Pick(i, { 0.0f, -0.0f, 1.0f }, -1, 2);
	switch (r % 8)
	{
	case 0:		multiplier = INFINITY; offset = -INFINITY; break;
	case 1:		multiplier = -INFINITY; offset = INFINITY; break;
	case 2:		multiplier = offset = std::numeric_limits<float>::quiet_NaN(); break;
	case 3:		multiplier = INFINITY; offset = std::numeric_limits<float>::quiet_NaN(); break;
	}
	ioMaterial[inAt] = PutF(i, multiplier);
	ioMaterial[inAt + 1] = PutF(i, offset);
	ioMaterial[inAt + 2] = PutF(i, min);
	ioMaterial[inAt + 3] = PutF(i, max);
}

static void Scalar(In &i, Words &ioMaterial, uint inAt, std::initializer_list<float> inValues, float inMin, float inMax)
{
	ioMaterial[inAt] = PutF(i, Pick(i, inValues, inMin, inMax));
}

static void Flag(In &i, Words &ioMaterial, uint inAt, uint32 inOff)
{
	uint32 r = i.Bits();
	ioMaterial[inAt] = Put(i, r % inOff == 0? 0 : 1 + (r >> 8) % 2);
}

// One bit per vertex: one in inOneIn is fixed
static void Fixed(In &i, Words &w, uint inNumVertices, uint inOneIn)
{
	uint32 bits = 0;
	for (uint v = 0; v < inNumVertices; ++v)
	{
		if (i.Bits() % inOneIn == 0)
			bits |= 1u << v;
	}
	w.push_back(Put(i, bits));
}

static void Bytes(In &i, Words &w, uint inCount, uint32 inEnd)
{
	for (uint word = 0; word < (inCount + 3) / 4; ++word)
	{
		uint32 bytes = 0;
		for (uint b = 0; b < 4; ++b)
		{
			bytes |= (i.Bits() % inEnd) << (8 * b);
		}
		w.push_back(Put(i, bytes));
	}
}

// The context and the buffers that the grid needs
struct Grid
{
	Grid(In &i, Words &ioContext, uint inSize, bool inWild)
	{
		ioContext[GridSizeMin2] = ioContext[GridSizeMin2 + 1] = ioContext[GridSizeMin2 + 2] = inSize - 2;
		for (int c = 0; c < 3; ++c)
		{
			ioContext[GridSizeMin1 + c] = BitCast<uint32>(float(inSize - 1));
			ioContext[GridOffset + c] = PutF(i, Pick(i, { 0.0f, -1.0f }, -1.5f, 0.0f));
			ioContext[GridScale + c] = PutF(i, Pick(i, { 1.0f, 0.5f }, 0.25f, 2.0f));
		}
		ioContext[GridStride] = 1;
		ioContext[GridStride + 1] = inSize;
		ioContext[GridStride + 2] = inSize * inSize;
		uint cells = inSize * inSize * inSize;
		for (uint c = 0; c < cells; ++c)
			Vector(i, mNeutralDensity, 1, inWild);
		for (uint c = 0; c < cells; ++c)
			Vector(i, mVelocityAndDensity, 4, inWild);
	}

	Words mNeutralDensity, mVelocityAndDensity;
};

static void Gravity(In &i, Words &ioContext)
{
	// With a long step the last bits of the velocity reach the position
	float dt = Pick(i, { 1.0f / 360.0f, 1.0f, 1.0f, 1.0f }, 0.001f, 0.1f);
	ioContext[DeltaTime] = PutF(i, dt);
	ioContext[HalfDeltaTime] = PutF(i, 0.5f * dt);
	ioContext[TwoDivDeltaTime] = PutF(i, 2.0f / dt);
	for (int c = 0; c < 3; ++c)
		ioContext[SubStepGravity + c] = PutF(i, Component(i, false) * 0.1f);
}

static void IntegrateMaterial(In &i, Words &ioMaterial, bool inWild)
{
	if (!inWild) // The grid converts a position to an integer, which is not defined for every number
		Flag(i, ioMaterial, EnableGrid, 3);
	Sampler(i, ioMaterial, GravityFactor);
	Sampler(i, ioMaterial, GridVelocityFactor);
	Scalar(i, ioMaterial, DensityForce, { 0.0f, -0.0f, 1.0f }, 0, 10);
	Scalar(i, ioMaterial, ExpLinear, { 0.0f, 1.0f }, 0, 1);
	Scalar(i, ioMaterial, ExpAngular, { 0.0f, 1.0f }, 0, 1);
}

static void VelocityMaterial(In &i, Words &ioMaterial)
{
	Sampler(i, ioMaterial, SkinGlobalPose);
	Sampler(i, ioMaterial, GlobalPose);
	Sampler(i, ioMaterial, HairRadius);
	Flag(i, ioMaterial, EnableCollision, 3);
	Scalar(i, ioMaterial, Friction, { 0.0f, -0.0f, 0.2f, 1.0f, 100.0f }, 0, 2);
	Scalar(i, ioMaterial, MaxLinear, { 0.0f, 1.0f, 100.0f, 1.0e20f }, 0, 1000);
	Scalar(i, ioMaterial, MaxAngular, { 0.0f, 1.0f, 2500.0f, 1.0e20f }, 0, 1000);
}

// Numbers that are exact in every operation of the collision, so that its limits are met: no global pose, an axis as the
// normal of the plane, a shape that does not move and a movement along one axis
static void ExactMaterial(In &i, Words &ioMaterial)
{
	for (uint c = 0; c < 4; ++c)
		ioMaterial[SkinGlobalPose + c] = ioMaterial[GlobalPose + c] = 0;
	float radius = Pick(i, { 0.0f, 0.5f }, 0.0f, 0.0f);
	ioMaterial[HairRadius] = ioMaterial[HairRadius + 1] = 0;
	ioMaterial[HairRadius + 2] = ioMaterial[HairRadius + 3] = PutF(i, radius);
	ioMaterial[EnableCollision] = 1;
	Scalar(i, ioMaterial, Friction, { 0.0f, 0.2f }, 0, 0);
	ioMaterial[MaxLinear] = ioMaterial[MaxAngular] = PutF(i, 1.0e20f);
}

static float Half(In &i)
{
	static const float cValues[] = { 0.0f, -0.0f, 0.5f, -0.5f, 1.0f };
	return cValues[Draw(i, 5)];
}

// The buffers of HairUpdateVelocity and HairUpdateVelocityIntegrate
struct Velocity
{
	static constexpr uint cNumStrands = 3, cNumVertices = 12, cNumShapes = 2;

	Velocity(In &i, Words &ioContext, bool inWild, bool inExact)
	{
		Fixed(i, mFixed, cNumVertices, 5);
		Bytes(i, mFractions, cNumVertices, 256);
		Bytes(i, mMaterialIndex, cNumStrands, 2);
		ioContext[NumStrands] = cNumStrands;
		ioContext[NumVertices] = Put(i, cNumVertices - Draw(i, 2));
		mIteration = { PutF(i, Pick(i, { 0.0f, 1.0f / 60.0f }, 0, 0.1f)), 0 };
		for (uint v = 0; v < cNumVertices; ++v)
		{
			Position(i, mPositions, inWild);
			// Sometimes the vertex did not move
			if (Draw(i, 6) == 0)
				mPrevious.insert(mPrevious.end(), mPositions.end() - 7, mPositions.end());
			else
				Position(i, mPrevious, inWild);
			Vector(i, mInitialPositions, 3, inWild);
			mInitialBishops.push_back(i.Bits());
			Vector(i, mPlanes, 3, inWild);
			Vector(i, mPlanes, 1, inWild, 0.5f);
			mPlanes.push_back(Put(i, Draw(i, cNumShapes)));
		}
		if (inExact)
		{
			ioContext[DeltaTime] = PutF(i, 1.0f);
			mIteration[0] = 0;
			for (uint v = 0; v < cNumVertices; ++v)
			{
				for (int c = 0; c < 3; ++c)
					mPositions[7 * v + c] = mPrevious[7 * v + c] = PutF(i, Half(i));
				uint32 axis = Draw(i, 3);
				float position = BitCast<float>(mPositions[7 * v + axis]);
				mPrevious[7 * v + axis] = PutF(i, position - Half(i));
				std::fill(mPlanes.begin() + 5 * v, mPlanes.begin() + 5 * v + 4, 0);
				uint32 normal = Draw(i, 3);
				mPlanes[5 * v + normal] = PutF(i, Draw(i, 2) == 0? 1.0f : -1.0f);
				mPlanes[5 * v + 3] = PutF(i, Half(i));
			}
		}
		for (uint s = 0; s < cNumStrands; ++s)
			Position(i, mTransforms, inWild);
		for (uint s = 0; s < cNumShapes; ++s)
		{
			Vector(i, mShapes, 3, inWild);
			// Sometimes a plane that does not move
			float scale = Draw(i, 2) == 0? 0.0f : 1.0f;
			Vector(i, mShapes, 6, inWild, inExact? 0.0f : scale);
		}
	}

	Words mFixed, mFractions, mMaterialIndex, mIteration, mPositions, mPrevious, mInitialPositions, mInitialBishops, mPlanes, mTransforms, mShapes;
};

static Register sHairShadersSolver("phys.hair_shaders_solver", {
	{ "integrate", [](In &i, Out &o)
		{
			constexpr uint cNumStrands = 3, cNumVertices = 12;
			bool wild = Draw(i, 4) == 0;
			Words context(ContextWords, 0), materials(2 * MaterialWords, 0), fixed, fractions, material_index, positions, velocities;
			context[NumStrands] = cNumStrands;
			context[NumVertices] = Put(i, cNumVertices - Draw(i, 2));
			Gravity(i, context);
			Grid grid(i, context, 3, wild);
			for (int m = 0; m < 2; ++m)
			{
				Words material(MaterialWords, 0);
				IntegrateMaterial(i, material, wild);
				std::copy(material.begin(), material.end(), materials.begin() + m * MaterialWords);
			}
			Fixed(i, fixed, cNumVertices, 5);
			Bytes(i, fractions, cNumVertices, 256);
			Bytes(i, material_index, cNumStrands, 2);
			for (uint v = 0; v < cNumVertices; ++v)
			{
				Position(i, positions, wild);
				Vector(i, velocities, 6, wild);
			}
			Words previous(positions.size(), 0);
			Run(i, o, "HairIntegrate", cHairPerVertexBatch, { { "gContext", context, ContextWords } },
				{ { "gVerticesFixed", fixed, 1 }, { "gStrandFractions", fractions, 1 }, { "gNeutralDensity", grid.mNeutralDensity, 1 }, { "gVelocityAndDensity", grid.mVelocityAndDensity, 4 }, { "gStrandMaterialIndex", material_index, 1 }, { "gMaterials", materials, MaterialWords }, { "gVelocities", velocities, 6 } },
				{ { "gPositions", positions, 7 }, { "gPreviousPositions", previous, 7 } });
		} },
	{ "update_strands", [](In &i, Out &o)
		{
			constexpr uint cNumStrands = 4, cMaxVertices = 8, cNumVertices = cNumStrands * cMaxVertices;
			bool wild = Draw(i, 6) == 0, exact = !wild && Draw(i, 5) == 0;
			Words context(ContextWords, 0), materials(2 * MaterialWords, 0), fixed, fractions(cNumVertices / 4, 0), material_index, counts, positions, initial_positions, omega0s, lengths;
			context[NumStrands] = cNumStrands;
			for (int m = 0; m < 2; ++m)
			{
				Words material(MaterialWords, 0);
				Flag(i, material, EnableLRA, 4);
				Scalar(i, material, Inertia, { 0.0f, 1.0f, 10.0f }, 0.1f, 100);
				Scalar(i, material, StretchCompliance, { 0.0f, -0.0f, 1.0e-12f, 1.0e-12f, 1.0e-12f, 1.0f, INFINITY }, 0, 0.1f);
				Scalar(i, material, BendCompliance, { 0.0f, -0.0f, 1.0e-12f, 1.0e-12f, 1.0f }, 0, 0.1f);
				for (uint c = 0; c < 4; ++c)
					Scalar(i, material, BendMultiplier + c, { 0.0f, 1.0f, 100.0f }, 0, 10);
				std::copy(material.begin(), material.end(), materials.begin() + m * MaterialWords);
			}
			Fixed(i, fixed, cNumVertices, Draw(i, 4) == 0? 1 : 4); // Also with all vertices fixed
			Bytes(i, material_index, cNumStrands, 2);
			uint32 count[cNumStrands];
			uint32 count_word = 0;
			for (uint s = 0; s < cNumStrands; ++s)
			{
				static constexpr uint32 cCounts[] = { 0, 2, 2, 3, 4, 5, 6, 8, 8, 8 };
				count[s] = cCounts[i.Bits() % std::size(cCounts)];
				count_word |= count[s] << (8 * s);
			}
			counts.push_back(Put(i, count_word));
			for (uint v = 0; v < cNumVertices; ++v)
			{
				// Only the last vertex of a strand has the fraction 1: C++ reads past the multipliers for a middle one
				static constexpr uint32 cBytes[] = { 0, 85, 170, 254 };
				uint32 r = i.Bits();
				uint32 byte = v / cNumStrands + 1 == count[v % cNumStrands]? 255 : ((r & 1) != 0? cBytes[(r >> 1) % 4] : (r >> 8) % 255);
				fractions[v / 4] |= byte << (8 * (v % 4));
			}
			Words roots;
			Vector(i, roots, 3 * cNumStrands, wild);
			initial_positions = roots;
			initial_positions.resize(3 * cNumVertices, 0);
			for (uint v = 0; v < cNumVertices; ++v)
			{
				// Sometimes two vertices are at the same place
				if (v >= cNumStrands && Draw(i, 8) == 0)
				{
					Words copy(positions.end() - 7 * cNumStrands, positions.end() - 7 * cNumStrands + 3);
					positions.insert(positions.end(), copy.begin(), copy.end());
					Rotation(i, positions, wild);
				}
				else
					Position(i, positions, wild);
				uint32 r = i.Bits();
				omega0s.push_back(r % 4 == 0? Quat::sIdentity().CompressUnitQuat() : r);
				lengths.push_back(PutF(i, Pick(i, { 0.0f, -0.0f, 0.25f, 1.0f, 2.0f }, 0.01f, 0.5f)));
			}
			if (exact)
			{
				// A straight strand, rotated by nothing or by a half turn around it: nothing stretches, and the two
				// rotations of the bend are equally short
				for (uint v = 0; v < cNumVertices; ++v)
				{
					uint32 *position = positions.data() + 7 * v;
					position[0] = position[1] = 0;
					position[2] = PutF(i, 0.5f * float(v / cNumStrands));
					position[3] = position[4] = 0;
					uint32 half_turn = Draw(i, 2);
					position[5] = PutF(i, float(half_turn));
					position[6] = PutF(i, float(1 - half_turn));
					omega0s[v] = (Draw(i, 2) == 0? Quat::sIdentity() : Quat(0, 0, 1, 0)).CompressUnitQuat();
					lengths[v] = PutF(i, 0.5f);
				}
				std::fill(initial_positions.begin(), initial_positions.end(), 0);
			}
			Run(i, o, "HairUpdateStrands", cHairPerStrandBatch, { { "gContext", context, ContextWords } },
				{ { "gVerticesFixed", fixed, 1 }, { "gStrandFractions", fractions, 1 }, { "gInitialPositions", initial_positions, 3 }, { "gOmega0s", omega0s, 1 }, { "gInitialLengths", lengths, 1 }, { "gStrandVertexCounts", counts, 1 }, { "gStrandMaterialIndex", material_index, 1 }, { "gMaterials", materials, MaterialWords } },
				{ { "gPositions", positions, 7 } });
		} },
	{ "update_velocity", [](In &i, Out &o)
		{
			bool wild = Draw(i, 4) == 0, exact = !wild && Draw(i, 3) == 0;
			Words context(ContextWords, 0), materials(2 * MaterialWords, 0);
			Gravity(i, context);
			for (int m = 0; m < 2; ++m)
			{
				Words material(MaterialWords, 0);
				VelocityMaterial(i, material);
				if (exact)
					ExactMaterial(i, material);
				std::copy(material.begin(), material.end(), materials.begin() + m * MaterialWords);
			}
			Velocity v(i, context, wild, exact);
			Words velocities(6 * Velocity::cNumVertices, 0);
			Run(i, o, "HairUpdateVelocity", cHairPerVertexBatch, { { "gContext", context, ContextWords }, { "gIterationContext", v.mIteration, 2 } },
				{ { "gVerticesFixed", v.mFixed, 1 }, { "gStrandFractions", v.mFractions, 1 }, { "gInitialPositions", v.mInitialPositions, 3 }, { "gInitialBishops", v.mInitialBishops, 1 }, { "gStrandMaterialIndex", v.mMaterialIndex, 1 }, { "gMaterials", materials, MaterialWords }, { "gPreviousPositions", v.mPrevious, 7 }, { "gGlobalPoseTransforms", v.mTransforms, 7 }, { "gCollisionShapes", v.mShapes, 9 }, { "gCollisionPlanes", v.mPlanes, 5 } },
				{ { "gPositions", v.mPositions, 7 }, { "gVelocities", velocities, 6 } });
		} },
	{ "update_velocity_integrate", [](In &i, Out &o)
		{
			bool wild = Draw(i, 4) == 0;
			Words context(ContextWords, 0), materials(2 * MaterialWords, 0);
			Gravity(i, context);
			Grid grid(i, context, 2, wild);
			for (int m = 0; m < 2; ++m)
			{
				Words material(MaterialWords, 0);
				IntegrateMaterial(i, material, wild);
				VelocityMaterial(i, material);
				std::copy(material.begin(), material.end(), materials.begin() + m * MaterialWords);
			}
			Velocity v(i, context, wild, false);
			Run(i, o, "HairUpdateVelocityIntegrate", cHairPerVertexBatch, { { "gContext", context, ContextWords }, { "gIterationContext", v.mIteration, 2 } },
				{ { "gVerticesFixed", v.mFixed, 1 }, { "gStrandFractions", v.mFractions, 1 }, { "gInitialPositions", v.mInitialPositions, 3 }, { "gInitialBishops", v.mInitialBishops, 1 }, { "gNeutralDensity", grid.mNeutralDensity, 1 }, { "gVelocityAndDensity", grid.mVelocityAndDensity, 4 }, { "gStrandMaterialIndex", v.mMaterialIndex, 1 }, { "gMaterials", materials, MaterialWords }, { "gGlobalPoseTransforms", v.mTransforms, 7 }, { "gCollisionShapes", v.mShapes, 9 }, { "gCollisionPlanes", v.mPlanes, 5 } },
				{ { "gPreviousPositions", v.mPrevious, 7 }, { "gPositions", v.mPositions, 7 } });
		} },
});

} // HairShadersSolverOracle
