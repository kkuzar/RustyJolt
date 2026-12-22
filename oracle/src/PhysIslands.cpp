// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Body/BodyManager.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Constraints/CalculateSolverSteps.h>
#include <Jolt/Physics/Constraints/Constraint.h>
#include <Jolt/Physics/IslandBuilder.h>
#include <Jolt/Physics/PhysicsUpdateContext.h>

// To make contacts without a collision and to read the status of the splitter
#define private public
#include <Jolt/Physics/Constraints/ContactConstraintManager.h>
#include <Jolt/Physics/LargeIslandSplitter.h>
#undef private

static TempAllocatorMalloc sAllocator;

static void sHashIslands(uint64 &ioHash, const IslandBuilder &inBuilder)
{
	for (uint32 island = 0; island < inBuilder.GetNumIslands(); ++island)
	{
		BodyID *body, *body_end;
		inBuilder.GetBodiesInIsland(island, body, body_end);
		HashCombine(ioHash, uint32(body_end - body));
		for (; body < body_end; ++body)
			HashCombine(ioHash, body->GetIndex());
		uint32 *begin, *end;
		inBuilder.GetConstraintsInIsland(island, begin, end);
		HashCombine(ioHash, uint32(end - begin));
		for (; begin < end; ++begin)
			HashCombine(ioHash, *begin);
		inBuilder.GetContactsInIsland(island, begin, end);
		HashCombine(ioHash, uint32(end - begin));
		for (; begin < end; ++begin)
			HashCombine(ioHash, *begin);
	}
}

/// Random links, also with bodies that are not active, in two steps with one builder
static void sLinks(In &i, Out &o)
{
	std::mt19937 random(i.Bits());
	static constexpr uint32 cSizes[] = { 0, 1, 33, 500, 5000 };
	uint32 max_bodies = cSizes[i.Int(0, 4)];
	IslandBuilder builder;
	builder.Init(max_bodies);
	for (int step = 0; step < 2; ++step)
	{
		uint32 num_bodies = max_bodies == 0? 0 : 1 + random() % max_bodies;
		uint32 num_links = random() % (num_bodies + 1);
		uint32 num_constraints = random() % 3 == 0? 0 : random() % (2 * num_bodies + 1);
		uint32 num_contacts = random() % 3 == 0? 0 : random() % (2 * num_bodies + 1);
		if (num_bodies == 0)
			num_constraints = num_contacts = 0;

		builder.PrepareContactConstraints(num_contacts, &sAllocator);
		builder.PrepareNonContactConstraints(num_constraints, &sAllocator);
		for (uint32 l = 0; l < num_links; ++l)
		{
			uint32 first = random() % num_bodies, second = random() % num_bodies, kind = random() % 16;
			if (kind == 0)
				second = Body::cInactiveIndex;
			else if (kind < 8)
				second = min(first + kind, num_bodies - 1);
			if (random() % 2 == 0)
				std::swap(first, second);
			builder.LinkBodies(first, second);
		}
		for (uint32 c = 0; c < num_constraints; ++c)
			builder.LinkConstraint(c, random() % num_bodies);
		for (uint32 c = 0; c < num_contacts; ++c)
			builder.LinkContact(c, random() % num_bodies);

		Array<BodyID> active;
		for (uint32 b = 0; b < num_bodies; ++b)
			active.push_back(BodyID(random() & BodyID::cMaxBodyIndex));
		builder.Finalize(active.data(), num_bodies, num_contacts, &sAllocator);
		uint64 hash = 0;
		sHashIslands(hash, builder);
		o(builder.GetNumIslands(), hash);
		builder.ResetIslands(&sAllocator);
	}
}

/// A contact or constraint between two bodies, at least one is dynamic
namespace { // Another file has a type with this name
struct Item
{
	uint32		mBody1;
	uint32		mBody2;
	bool		mIsContact;
	bool		mIsVehicle;														///< A constraint that must be in the non-parallel split
};
}

/// Body 0 is static, body 1 is kinematic, the others are dynamic
struct Graph
{
				Graph(std::mt19937 &ioRandom, const Array<uint32> &inIslandSizes, int inKind)
	{
		for (uint32 size : inIslandSizes)
		{
			uint32 style = ioRandom() % 5, few = 2 + ioRandom() % 7;
			bool hub = ioRandom() % 4 == 0;
			uint32 num_bodies = min(style == 0? 1 : style == 1? few : style == 2? size / 4 + 1 : style == 3? size / 2 + 1 : size + 1, size + 1);
			for (uint32 i = 0; i < size; ++i)
			{
				// The first items connect all bodies
				bool connect = i + 1 < num_bodies;
				uint32 r1 = ioRandom(), r2 = ioRandom(), r3 = ioRandom();
				uint32 body1 = hub? 0 : connect? i - r1 % min(i + 1, 8U) : r1 % num_bodies;
				uint32 body2 = connect? i + 1 : r2 % num_bodies;
				Item item;
				item.mBody1 = mNumBodies + body1;
				item.mBody2 = !connect && (body1 == body2 || r3 % 8 == 0)? (r3 >> 3) % 2 : mNumBodies + body2;
				item.mIsContact = inKind == 1 || (inKind == 0 && (r3 >> 4) % 2 == 0);
				item.mIsVehicle = !item.mIsContact && (r3 >> 5) % 32 == 0;
				if ((r3 >> 10) % 2 == 0)
					std::swap(item.mBody1, item.mBody2);
				mItems.push_back(item);
			}
			mNumBodies += num_bodies;
		}
		for (uint32 i = uint32(mItems.size()); i > 1; --i)
			std::swap(mItems[i - 1], mItems[ioRandom() % i]);
		for (uint32 b = 1; b < mNumBodies; ++b)
			mActive.push_back(b);
		for (uint32 i = uint32(mActive.size()); i > 1; --i)
			std::swap(mActive[i - 1], mActive[ioRandom() % i]);
		mActiveIndex.resize(mNumBodies, Body::cInactiveIndex);
		for (uint32 i = 0; i < mActive.size(); ++i)
			mActiveIndex[mActive[i]] = i;
	}

	/// As ContactConstraintManager and TwoBodyConstraint do it. The builder must be reset by the caller.
	void		Build(IslandBuilder &ioBuilder) const
	{
		uint32 num_contacts = 0;
		for (const Item &item : mItems)
			num_contacts += item.mIsContact;
		ioBuilder.Init(uint32(mActive.size()));
		ioBuilder.PrepareContactConstraints(num_contacts, &sAllocator);
		ioBuilder.PrepareNonContactConstraints(uint32(mItems.size()) - num_contacts, &sAllocator);
		uint32 contact = 0, constraint = 0;
		for (const Item &item : mItems)
		{
			uint32 index1 = mActiveIndex[item.mBody1], index2 = mActiveIndex[item.mBody2];
			if (item.mBody1 > 1 && item.mBody2 > 1)
				ioBuilder.LinkBodies(index1, index2);
			uint32 link = item.mBody1 > 1? index1 : index2;
			if (item.mIsContact)
				ioBuilder.LinkContact(contact++, link);
			else
				ioBuilder.LinkConstraint(constraint++, link);
		}
		Array<BodyID> active;
		for (uint32 b : mActive)
			active.push_back(BodyID(b));
		ioBuilder.Finalize(active.data(), uint32(active.size()), num_contacts, &sAllocator);
	}

	uint32		mNumBodies = 2;
	Array<Item>	mItems;
	Array<uint32> mActive;														///< Body indices of the active bodies
	Array<uint32> mActiveIndex;
};

static void sGraph(In &i, Out &o)
{
	std::mt19937 random(i.Bits());
	Array<uint32> sizes;
	for (int n = i.Int(0, 40); n > 0; --n)
		sizes.push_back(random() % 12);
	static constexpr uint32 cSizes[] = { 0, 127, 128, 129, 2000 };
	sizes.push_back(cSizes[i.Int(0, 4)]);
	Graph graph(random, sizes, i.Int(0, 2));
	IslandBuilder builder;
	graph.Build(builder);
	uint64 hash = 0;
	sHashIslands(hash, builder);
	o(builder.GetNumIslands(), hash);
	builder.ResetIslands(&sAllocator);
}

static Register sIslands("physics.islands", {
	{ "links", sLinks },
	{ "graph", sGraph },
});

/// Only the function that the splitter calls does something
class SplitConstraint : public Constraint
{
	class Settings : public ConstraintSettings { };

public:
				SplitConstraint(const Body *inBody1, const Body *inBody2, bool inIsVehicle) : Constraint(Settings()), mBody1(inBody1), mBody2(inBody2), mIsVehicle(inIsVehicle) { }

	uint		BuildIslandSplits(LargeIslandSplitter &ioSplitter) const override
	{
		return mIsVehicle? ioSplitter.AssignToNonParallelSplit(mBody1->IsDynamic()? mBody1 : mBody2) : ioSplitter.AssignSplit(mBody1, mBody2);
	}

	EConstraintSubType GetSubType() const override								{ return EConstraintSubType::User1; }
	void		NotifyShapeChanged(const BodyID &, Vec3Arg) override			{ }
	void		ResetWarmStart() override										{ }
	void		SetupVelocityConstraint(float) override							{ }
	void		WarmStartVelocityConstraint(float) override						{ }
	bool		SolveVelocityConstraint(float) override							{ return false; }
	bool		SolvePositionConstraint(float, float) override					{ return false; }
	void		BuildIslands(uint32, IslandBuilder &, BodyManager &) override	{ }
#ifdef JPH_DEBUG_RENDERER
	void		DrawConstraint(DebugRenderer *) const override					{ }
#endif
	Ref<ConstraintSettings> GetConstraintSettings() const override				{ return nullptr; }

private:
	const Body *mBody1;
	const Body *mBody2;
	bool		mIsVehicle;
};

class OneLayer : public BroadPhaseLayerInterface
{
public:
	uint		GetNumBroadPhaseLayers() const override							{ return 1; }
	BroadPhaseLayer GetBroadPhaseLayer(ObjectLayer) const override				{ return BroadPhaseLayer(0); }
#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
	const char * GetBroadPhaseLayerName(BroadPhaseLayer) const override			{ return ""; }
#endif
};

static void sSplit(In &i, Out &o)
{
	std::mt19937 random(i.Bits());
	static constexpr uint32 cSizes[] = { 127, 128, 129, 300, 2000 };
	Array<uint32> sizes { 0, 5 };
	sizes.push_back(cSizes[i.Int(0, 4)]);
	sizes.push_back(cSizes[i.Int(0, 3)]);
	Graph graph(random, sizes, i.Int(0, 2));
	PhysicsSettings settings;
	settings.mNumVelocitySteps = uint(i.Int(1, 3));
	settings.mNumPositionSteps = uint(i.Int(0, 2));

	// Real bodies with the same active list
	OneLayer layers;
	BodyManager bodies;
	bodies.Init(graph.mNumBodies, 1, layers);
	Ref<Shape> shape = new SphereShape(1.0f);
	for (uint32 b = 0; b < graph.mNumBodies; ++b)
		bodies.AddBody(bodies.AllocateBody(BodyCreationSettings(shape, RVec3::sZero(), Quat::sIdentity(), b == 0? EMotionType::Static : b == 1? EMotionType::Kinematic : EMotionType::Dynamic, 0)));
	Array<BodyID> active;
	for (uint32 b : graph.mActive)
		active.push_back(bodies.GetBodies()[b]->GetID());
	bodies.ActivateBodies(active.data(), int(active.size()));

	// Contacts without a collision. As in PhysicsSystem, the island has the offset of a contact and not its index.
	ContactConstraintManager contacts(settings);
	using Contact = ContactConstraintManager::ContactConstraintBase;
	Array<Contact> contact_buffer;
	Array<Ref<Constraint>> constraint_refs;
	Array<Constraint *> constraints;
	for (const Item &item : graph.mItems)
	{
		Body *body1 = bodies.GetBodies()[item.mBody1], *body2 = bodies.GetBodies()[item.mBody2];
		if (item.mIsContact)
		{
			Contact contact { };
			contact.mBody1 = body1;
			contact.mBody2 = body2;
			contact.mReportContactSolved = contact_buffer.size() % 3 == 0;
			contact_buffer.push_back(contact);
		}
		else
		{
			constraint_refs.push_back(new SplitConstraint(body1, body2, item.mIsVehicle));
			constraints.push_back(constraint_refs.back());
		}
	}
	contacts.mConstraints = reinterpret_cast<uint8 *>(contact_buffer.data());

	IslandBuilder builder;
	graph.Build(builder);
	LargeIslandSplitter splitter;
	splitter.Prepare(builder, uint32(active.size()), &sAllocator);
	uint32 num_large = splitter.mNumSplitIslands, num_split = 0;
	o(num_large);

	uint64 hash = 0;
	uint32 num_batches = 0;
	struct Batch { uint mIsland; uint32 *mConstraints, *mConstraintsEnd, *mContacts, *mContactsEnd; };
	for (int phase = 0; phase < 2; ++phase)
	{
		// Random operations of a few threads
		Array<Batch> taken;
		for (bool done = false; !done;)
		{
			uint32 operation = random() % 16;
			if (operation == 0 && num_split < num_large)
			{
				uint32 *begin, *end;
				builder.GetContactsInIsland(num_split, begin, end);
				for (uint32 *c = begin; c < end; ++c)
					*c *= uint32(sizeof(Contact));
				CalculateSolverSteps steps(settings);
				splitter.SplitIsland(num_split, builder, bodies, contacts, constraints.data(), steps);
				HashCombine(hash, uint32(splitter.GetNumOnContactSolvedCallbacks(num_split)));
				++num_split;
			}
			else if (operation < 9)
			{
				Batch b { };
				bool first_iteration = false;
				LargeIslandSplitter::EStatus status = splitter.FetchNextBatch(b.mIsland, b.mConstraints, b.mConstraintsEnd, b.mContacts, b.mContactsEnd, first_iteration);
				HashCombine(hash, uint32(status));
				if (status == LargeIslandSplitter::EStatus::BatchRetrieved)
				{
					HashCombine(hash, splitter.GetIslandIndex(b.mIsland));
					HashCombine(hash, uint32(first_iteration));
					HashCombine(hash, uint32(b.mConstraintsEnd - b.mConstraints));
					for (uint32 *c = b.mConstraints; c < b.mConstraintsEnd; ++c)
						HashCombine(hash, *c);
					HashCombine(hash, uint32(b.mContactsEnd - b.mContacts));
					for (uint32 *c = b.mContacts; c < b.mContactsEnd; ++c)
						HashCombine(hash, *c / uint32(sizeof(Contact)));
					taken.push_back(b);
					++num_batches;
				}
				else
					done = status == LargeIslandSplitter::EStatus::AllBatchesDone;
			}
			else if (!taken.empty())
			{
				uint32 at = random() % uint32(taken.size());
				Batch b = taken[at];
				taken.erase(taken.begin() + at);
				bool last_iteration, final_batch;
				splitter.MarkBatchProcessed(b.mIsland, b.mConstraints, b.mConstraintsEnd, b.mContacts, b.mContactsEnd, last_iteration, final_batch);
				HashCombine(hash, uint32(last_iteration));
				HashCombine(hash, uint32(final_batch));
			}
			for (uint32 s = 0; s < num_large; ++s)
				HashCombine(hash, splitter.mSplitIslands[s].mStatus.load());
		}
		o(num_batches, hash);
		splitter.PrepareForSolvePositions();
	}

	splitter.Reset(&sAllocator);
	builder.ResetIslands(&sAllocator);
	contacts.mConstraints = nullptr;
}

static Register sSplitter("physics.island_splitter", {
	{ "split", sSplit },
});
