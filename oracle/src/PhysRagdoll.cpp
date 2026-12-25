// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"
#include <Jolt/Core/StreamWrapper.h>
#include <Jolt/ObjectStream/ObjectStreamIn.h>
#include <Jolt/ObjectStream/ObjectStreamOut.h>
#include <Jolt/Physics/Collision/GroupFilterTable.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/CapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Constraints/DistanceConstraint.h>
#include <Jolt/Physics/Constraints/HingeConstraint.h>
#include <Jolt/Physics/Constraints/SwingTwistConstraint.h>
#include <Jolt/Physics/Ragdoll/Ragdoll.h>
#include <sstream>

/// The number of bytes, then the bytes, padded to 4
static void sPushBytes(Words &w, std::string inBytes)
{
	sPush(w, uint32(inBytes.size()));
	inBytes.resize((inBytes.size() + 3) & ~size_t(3));
	for (size_t b = 0; b < inBytes.size(); b += 4)
	{
		uint32 word;
		memcpy(&word, inBytes.data() + b, 4);
		sPush(w, word);
	}
}

static std::string sBinary(const RagdollSettings &inSettings, bool inSaveShapes, bool inSaveGroupFilter)
{
	std::ostringstream stream;
	StreamOutWrapper wrapper(stream);
	inSettings.SaveBinaryState(wrapper, inSaveShapes, inSaveGroupFilter);
	return stream.str();
}

static std::string sText(const RagdollSettings &inSettings)
{
	std::ostringstream stream;
	ObjectStreamOut::sWriteObject(stream, ObjectStream::EStreamType::Text, inSettings);
	return stream.str();
}

static Ref<RagdollSettings> sRestore(const std::string &inBytes)
{
	std::istringstream stream(inBytes);
	StreamInWrapper wrapper(stream);
	RagdollSettings::RagdollResult result = RagdollSettings::sRestoreFromBinaryState(wrapper);
	if (result.HasError())
	{
		fprintf(stderr, "%s\n", result.GetError().c_str());
		exit(1);
	}
	return result.Get();
}

/// Priorities of the constraints (~0 without one), group of each part, the pairs that collide
static void sPushDerived(Words &w, const RagdollSettings &inSettings)
{
	for (const RagdollSettings::Part &p : inSettings.mParts)
		sPush(w, p.mToParent != nullptr? p.mToParent->mConstraintPriority : ~0U);
	for (const RagdollSettings::AdditionalConstraint &c : inSettings.mAdditionalConstraints)
		sPush(w, c.mConstraint->mConstraintPriority);
	for (const RagdollSettings::Part &p : inSettings.mParts)
		sPush(w, uint32(p.mCollisionGroup.GetSubGroupID()));
	const GroupFilterTable *filter = static_cast<const GroupFilterTable *>(inSettings.mParts[0].mCollisionGroup.GetGroupFilter());
	for (int i = 0; i < int(inSettings.mParts.size()); ++i)
		for (int j = i + 1; j < int(inSettings.mParts.size()); ++j)
			sPush(w, filter->IsCollisionEnabled(i, j));
}

static void sPushMasses(Words &w, const RagdollSettings &inSettings)
{
	for (const RagdollSettings::Part &p : inSettings.mParts)
	{
		sPush(w, uint32(p.mOverrideMassProperties));
		sPush(w, p.mMassPropertiesOverride.mMass);
		sPush(w, p.mMassPropertiesOverride.mInertia);
	}
}

/// A skeleton tree with boxes, spheres and capsules, and constraints between some of them
static Ref<RagdollSettings> sRandom(In &i)
{
	Ref<RagdollSettings> settings = new RagdollSettings;
	settings->mSkeleton = new Skeleton;
	int n = i.Int(1, 7);
	for (int j = 0; j < n; ++j)
		settings->mSkeleton->AddJoint(std::string(1, char('a' + j)), j == 0 || i.Int(0, 7) == 0? -1 : i.Int(0, j - 1));
	settings->mParts.resize(n);
	for (int j = 0; j < n; ++j)
	{
		RagdollSettings::Part &part = settings->mParts[j];
		int shape = i.Int(0, 2);
		float a = i.Range(0.1f, 1.0f), b = i.Range(0.1f, 1.0f), c = i.Range(0.1f, 1.0f);
		if (shape == 0)
			part.SetShape(new BoxShape(Vec3(a, b, c), 0.05f));
		else if (shape == 1)
			part.SetShape(new SphereShape(a));
		else
			part.SetShape(new CapsuleShape(a, b));
		part.mPosition = RVec3(i.V3(-2, 2));
		part.mMotionType = i.Int(0, 4) == 0? EMotionType::Static : EMotionType::Dynamic;
		part.mOverrideMassProperties = EOverrideMassProperties(i.Int(0, 2));
		part.mInertiaMultiplier = i.Range(0.5f, 2.0f);
		float mass = i.Range(0.1f, 100.0f);
		Vec3 diagonal = i.V3(0.1f, 10.0f);
		Mat44 rotation = Mat44::sRotation(i.Rot());
		if (part.mOverrideMassProperties != EOverrideMassProperties::CalculateMassAndInertia)
			part.mMassPropertiesOverride.mMass = mass;
		if (part.mOverrideMassProperties == EOverrideMassProperties::MassAndInertiaProvided)
		{
			part.mMassPropertiesOverride.mInertia = rotation * Mat44::sScale(diagonal) * rotation.Inversed3x3();
			part.mMassPropertiesOverride.mInertia.SetColumn4(3, Vec4(0, 0, 0, 1));
		}
		int constraint = i.Int(0, 3);
		if (settings->mSkeleton->GetJoint(j).mParentJointIndex >= 0 && constraint > 0)
		{
			if (constraint == 1)
				part.mToParent = new SwingTwistConstraintSettings;
			else if (constraint == 2)
				part.mToParent = new HingeConstraintSettings;
			else
				part.mToParent = new DistanceConstraintSettings;
		}
	}
	for (int k = n > 1? i.Int(0, 2) : 0; k > 0; --k)
	{
		int a = i.Int(0, n - 1), b = (a + i.Int(1, n - 1)) % n;
		settings->mAdditionalConstraints.emplace_back(a, b, new DistanceConstraintSettings);
	}
	return settings;
}

/// The base priority, then the collisions with or without a pose
static void sDerive(In &i, RagdollSettings &ioSettings)
{
	ioSettings.CalculateConstraintPriorities(uint32(i.Int(0, 100)));
	Array<Mat44> matrices;
	for (size_t j = 0; j < ioSettings.mParts.size(); ++j)
		matrices.push_back(i.Transform(1.5f));
	int mode = i.Int(0, 2);
	float separation = i.Range(0.0f, 0.5f);
	ioSettings.DisableParentChildCollisions(mode == 0? nullptr : matrices.data(), mode == 1? 0.0f : separation);
}

static Register sRagdollModule("phys.ragdoll", {
	{ "stabilize", [](In &i, Out &o) {
		Ref<RagdollSettings> settings = sRandom(i);
		o(settings->Stabilize());
		sPushMasses(o.mWords, *settings); } },
	{ "derive", [](In &i, Out &o) {
		Ref<RagdollSettings> settings = sRandom(i);
		sDerive(i, *settings);
		sPushDerived(o.mWords, *settings); } },
	{ "stream", [](In &i, Out &o) {
		Ref<RagdollSettings> settings = sRandom(i);
		sDerive(i, *settings);
		bool shapes = i.Int(0, 3) != 0, filter = i.Int(0, 1) != 0;
		std::string bytes = sBinary(*settings, shapes, filter);
		sPushBytes(i.mWords, bytes);
		Ref<RagdollSettings> restored = sRestore(bytes);
		sPushBytes(o.mWords, sBinary(*restored, shapes, filter));
		std::string text = sText(*restored);
		o(HashBytes(text.data(), uint(text.size())));
		for (int index : restored->GetBodyIndexToConstraintIndex())
			o(index);
		for (const RagdollSettings::BodyIdxPair &pair : restored->GetConstraintIndexToBodyIdxPair())
			o(pair.first, pair.second); } },
	{ "human", [](In &i, Out &o) {
		static Ref<RagdollSettings> loaded;
		if (loaded == nullptr && !ObjectStreamIn::sReadObject("third_party/JoltPhysics/Assets/Human.tof", loaded))
			exit(1);
		Ref<RagdollSettings> settings = sRestore(sBinary(*loaded, true, true));
		settings->mSkeleton->CalculateParentJointIndices();
		o(settings->Stabilize());
		sPushMasses(o.mWords, *settings);
		settings->CalculateBodyIndexToConstraintIndex();
		settings->CalculateConstraintIndexToBodyIdxPair();
		settings->CalculateConstraintPriorities(uint32(i.Int(0, 100)));
		Array<Mat44> matrices;
		for (const RagdollSettings::Part &p : settings->mParts)
			matrices.push_back(Mat44::sRotationTranslation(p.mRotation, Vec3(p.mPosition)));
		settings->DisableParentChildCollisions(i.Int(0, 1) == 0? nullptr : matrices.data(), i.Range(0.0f, 0.3f));
		sPushDerived(o.mWords, *settings);
		std::string binary = sBinary(*settings, true, true), text = sText(*settings);
		o(HashBytes(binary.data(), uint(binary.size())), HashBytes(text.data(), uint(text.size()))); } },
});
