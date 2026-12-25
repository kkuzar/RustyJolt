// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"
#include <Jolt/Core/StreamWrapper.h>
#include <Jolt/ObjectStream/ObjectStreamIn.h>
#include <Jolt/ObjectStream/ObjectStreamOut.h>
#include <Jolt/Physics/Ragdoll/Ragdoll.h>
#include <Jolt/Skeleton/SkeletalAnimation.h>
#include <Jolt/Skeleton/Skeleton.h>
#include <Jolt/Skeleton/SkeletonMapper.h>
#include <Jolt/Skeleton/SkeletonPose.h>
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

template <class T>
static std::string sBinary(const T &inObject)
{
	std::ostringstream stream;
	StreamOutWrapper wrapper(stream);
	inObject.SaveBinaryState(wrapper);
	return stream.str();
}

template <class T>
static std::string sText(const T &inObject)
{
	std::ostringstream stream;
	ObjectStreamOut::sWriteObject(stream, ObjectStream::EStreamType::Text, inObject);
	return stream.str();
}

static uint64 sHash(const std::string &inBytes)		{ return HashBytes(inBytes.data(), uint(inBytes.size())); }
static uint64 sHash(const Words &inWords)			{ return HashBytes(inWords.data(), uint(inWords.size() * sizeof(uint32))); }

static std::string sName(int inIndex)				{ return std::string(1, char('a' + inIndex)); }

template <class T>
static Ref<T> sLoad(const char *inPath)
{
	Ref<T> object;
	if (!ObjectStreamIn::sReadObject(inPath, object))
	{
		fprintf(stderr, "cannot read %s\n", inPath);
		exit(1);
	}
	return object;
}

/// The skeleton of the ragdoll of the samples and that of the high detail character
static Skeleton *sSkeleton(bool inHighDetail)
{
	static Ref<RagdollSettings> ragdoll = sLoad<RagdollSettings>("third_party/JoltPhysics/Assets/Human.tof");
	static Ref<Skeleton> high = sLoad<Skeleton>("third_party/JoltPhysics/Assets/Human/skeleton_hd.tof");
	Skeleton *skeleton = inHighDetail? high.GetPtr() : ragdoll->GetSkeleton();
	skeleton->CalculateParentJointIndices();
	return skeleton;
}

static const char *cAnimations[] = { "dead_pose1", "dead_pose2", "dead_pose3", "dead_pose4", "neutral", "sprint", "walk", "jog_hd", "neutral_hd" };
static constexpr int cFirstHighDetail = 7;

static const SkeletalAnimation &sAnimation(int inIndex)
{
	static Ref<SkeletalAnimation> animations[std::size(cAnimations)];
	if (animations[inIndex] == nullptr)
		animations[inIndex] = sLoad<SkeletalAnimation>((std::string("third_party/JoltPhysics/Assets/Human/") + cAnimations[inIndex] + ".tof").c_str());
	return *animations[inIndex];
}

static SkeletonPose sSample(int inAnimation, float inTime)
{
	const Skeleton *skeleton = sSkeleton(inAnimation >= cFirstHighDetail);
	const SkeletalAnimation &animation = sAnimation(inAnimation);
	// C++ writes out of bounds for a joint that the skeleton does not have
	for (const SkeletalAnimation::AnimatedJoint &joint : animation.GetAnimatedJoints())
		if (skeleton->GetJointIndex(joint.mJointName) < 0 || joint.mKeyframes.empty())
		{
			fprintf(stderr, "%s does not fit its skeleton\n", cAnimations[inAnimation]);
			exit(1);
		}
	SkeletonPose pose;
	pose.SetSkeleton(skeleton);
	for (SkeletonPose::JointState &state : pose.GetJoints())
		state = SkeletonPose::JointState();
	animation.Sample(inTime, pose);
	pose.CalculateJointMatrices();
	return pose;
}

static void sPushState(Words &w, const SkeletonPose::JointState &inState)
{
	sPush(w, inState.mRotation);
	sPush(w, inState.mTranslation);
}

static Register sSkeletonModule("phys.skeleton", {
	{ "joints", [](In &i, Out &o) {
		Skeleton skeleton;
		int n = i.Int(0, 8);
		for (int j = 0; j < n; ++j)
		{
			std::string name = sName(i.Int(0, 5)), parent = i.Int(0, 3) == 0? std::string() : sName(i.Int(0, 5));
			o(uint32(skeleton.AddJoint(name, parent)));
		}
		skeleton.CalculateParentJointIndices();
		for (const Skeleton::Joint &joint : skeleton.GetJoints())
			o(joint.mParentJointIndex);
		o(skeleton.AreJointsCorrectlyOrdered());
		for (int j = 0; j < 6; ++j)
			o(skeleton.GetJointIndex(sName(j)));
		sPushBytes(o.mWords, sText(skeleton));
		int parent = i.Int(-1, n - 1);
		o(uint32(skeleton.AddJoint(sName(i.Int(0, 5)), parent)));
		o(skeleton.GetJointCount(), skeleton.AreJointsCorrectlyOrdered());
		sPushBytes(o.mWords, sBinary(skeleton)); } },
	{ "pose", [](In &i, Out &o) {
		Ref<Skeleton> skeleton = new Skeleton;
		int n = i.Int(1, 8);
		for (int j = 0; j < n; ++j)
			skeleton->AddJoint(sName(j), i.Int(-1, j - 1));
		SkeletonPose pose;
		pose.SetSkeleton(skeleton);
		o(pose.GetJointCount());
		for (SkeletonPose::JointState &state : pose.GetJoints())
		{
			state.mRotation = i.Rot();
			state.mTranslation = i.V3(-10, 10);
		}
		pose.CalculateJointMatrices();
		for (const Mat44 &m : pose.GetJointMatrices())
			o(m);
		Array<Mat44> local(n);
		pose.CalculateLocalSpaceJointMatrices(local.data());
		for (const Mat44 &m : local)
			o(m);
		for (Mat44 &m : pose.GetJointMatrices())
			if (i.Int(0, 3) == 0)
				m = i.Transform(10);
		pose.CalculateJointStates();
		for (const SkeletonPose::JointState &state : pose.GetJoints())
			sPushState(o.mWords, state); } },
	{ "resize", [](In &i, Out &o) {
		// A second skeleton with another number of joints keeps the joints and matrices that both have
		Ref<Skeleton> first = new Skeleton, second = new Skeleton;
		int n = i.Int(1, 8), m = i.Int(0, 8);
		for (int j = 0; j < n; ++j)
			first->AddJoint(sName(j), j - 1);
		for (int j = 0; j < m; ++j)
			second->AddJoint(sName(j), j - 1);
		SkeletonPose pose;
		pose.SetSkeleton(first);
		for (SkeletonPose::JointState &state : pose.GetJoints())
		{
			state.mRotation = i.Rot();
			state.mTranslation = i.V3(-10, 10);
		}
		pose.CalculateJointMatrices();
		pose.SetSkeleton(second);
		o(pose.GetJointCount());
		for (const SkeletonPose::JointState &state : pose.GetJoints())
			sPushState(o.mWords, state);
		// New matrices are not initialized in C++
		for (int j = 0; j < min(n, m); ++j)
			o(pose.GetJointMatrix(j)); } },
});

static Register sAnimationModule("phys.skeletal_animation", {
	{ "sample", [](In &i, Out &o) {
		Ref<Skeleton> skeleton = new Skeleton;
		for (int j = 0; j < 3; ++j)
			skeleton->AddJoint(sName(j));
		SkeletalAnimation animation;
		animation.SetIsLooping(i.Int(0, 1) != 0);
		Array<float> times;
		int num_joints = i.Int(0, 3);
		for (int j = 0; j < num_joints; ++j)
		{
			SkeletalAnimation::AnimatedJoint joint;
			joint.mJointName = sName(i.Int(0, 2));
			float time = i.Int(0, 1) == 0? 0.0f : i.Range(0, 1);
			for (int k = i.Int(1, 5); k > 0; --k)
			{
				SkeletalAnimation::Keyframe key;
				key.mRotation = i.Rot();
				key.mTranslation = i.V3(-10, 10);
				key.mTime = time;
				joint.mKeyframes.push_back(key);
				times.push_back(time);
				if (i.Int(0, 3) != 0)
					time += i.Range(0, 1);
			}
			animation.GetAnimatedJoints().push_back(joint);
		}
		float duration = animation.GetDuration();
		o(duration);
		SkeletonPose pose;
		pose.SetSkeleton(skeleton);
		for (SkeletonPose::JointState &state : pose.GetJoints())
			state = SkeletonPose::JointState();
		float key_time = times.empty()? 0.0f : times[i.Int(0, int(times.size()) - 1)];
		for (float time : { 0.0f, key_time, i.Range(0, 3), duration, 2.0f * duration + key_time, i.Range(0, 1000) })
		{
			animation.Sample(time, pose);
			for (const SkeletonPose::JointState &state : pose.GetJoints())
				sPushState(o.mWords, state);
		}
		animation.ScaleJoints(i.Range(-4, 4));
		sPushBytes(o.mWords, sBinary(animation));
		o(sHash(sText(animation)));
		Mat44 m = i.Transform(100);
		SkeletalAnimation::JointState state;
		state.FromMatrix(m);
		sPushState(o.mWords, state);
		o(state.ToMatrix()); } },
	{ "files", [](In &i, Out &o) {
		sPushBytes(i.mWords, sBinary(*sSkeleton(false)));
		for (int a = 0; a < int(std::size(cAnimations)); ++a)
		{
			SkeletonPose pose = sSample(a, i.Range(0, 4));
			Words words;
			for (const SkeletonPose::JointState &state : pose.GetJoints())
				sPushState(words, state);
			for (const Mat44 &m : pose.GetJointMatrices())
				sPush(words, m);
			o(sAnimation(a).GetDuration(), sHash(words), sHash(sBinary(sAnimation(a))), sHash(sText(sAnimation(a))));
		} } },
});

/// Everything of an initialized mapper, its maps of pose1 and pose2 and back
static void sPushMapper(Words &w, const SkeletonMapper &inMapper, const Array<Mat44> &inPose1, const Array<Mat44> &inPose2Local, bool inHash)
{
	Words matrices;
	sPush(w, uint32(inMapper.GetMappings().size()));
	for (const SkeletonMapper::Mapping &m : inMapper.GetMappings())
	{
		sPush(w, m.mJointIdx1);
		sPush(w, m.mJointIdx2);
		sPush(matrices, m.mJoint1To2);
		sPush(matrices, m.mJoint2To1);
	}
	sPush(w, uint32(inMapper.GetChains().size()));
	for (const SkeletonMapper::Chain &c : inMapper.GetChains())
		for (const Array<int> *chain : { &c.mJointIndices1, &c.mJointIndices2 })
		{
			sPush(w, uint32(chain->size()));
			for (int j : *chain)
				sPush(w, j);
		}
	sPush(w, uint32(inMapper.GetUnmapped().size()));
	for (const SkeletonMapper::Unmapped &u : inMapper.GetUnmapped())
	{
		sPush(w, u.mJointIdx);
		sPush(w, u.mParentJointIdx);
	}
	sPush(w, uint32(inMapper.GetLockedTranslations().size()));
	for (const SkeletonMapper::Locked &l : inMapper.GetLockedTranslations())
	{
		sPush(w, l.mJointIdx);
		sPush(w, l.mParentJointIdx);
		sPush(w, l.mTranslation);
	}

	Array<Mat44> pose2(inPose2Local.size(), Mat44::sIdentity());
	inMapper.Map(inPose1.data(), inPose2Local.data(), pose2.data());
	for (const Mat44 &m : pose2)
		sPush(matrices, m);
	Array<Mat44> pose1(inPose1.size(), Mat44::sIdentity());
	inMapper.MapReverse(pose2.data(), pose1.data());
	for (const Mat44 &m : pose1)
		sPush(matrices, m);

	if (inHash)
		sPush(w, sHash(matrices));
	else
		w.insert(w.end(), matrices.begin(), matrices.end());
}

static Register sMapperModule("phys.skeleton_mapper", {
	{ "children_first", [](In &i, Out &o) {
		// A line of joints, each before its parent, with other joints in between. One joint of skeleton 1 has no mapping.
		Skeleton skeleton1, skeleton2;
		int n1 = i.Int(2, 4), skip = i.Int(0, n1 - 1);
		for (int j = 0; j < n1; ++j)
		{
			skeleton1.AddJoint(sName(j));
			skeleton1.GetJoint(j).mParentJointIndex = j + 1 < n1? j + 1 : -1;
			skeleton2.AddJoint(j == skip? std::string("u") : sName(j));
			if (j + 1 < n1 && i.Int(0, 1) != 0)
				skeleton2.AddJoint("x" + std::to_string(j));
		}
		int n2 = skeleton2.GetJointCount();
		for (int j = 0; j < n2; ++j)
			skeleton2.GetJoint(j).mParentJointIndex = j + 1 < n2? j + 1 : -1;
		Array<Mat44> neutral1, neutral2;
		for (int j = 0; j < n1; ++j)
			neutral1.push_back(i.Transform(5));
		for (int j = 0; j < n2; ++j)
			neutral2.push_back(i.Transform(5));
		SkeletonMapper mapper;
		mapper.Initialize(&skeleton1, neutral1.data(), &skeleton2, neutral2.data());
		o(uint32(mapper.GetMappings().size()), uint32(mapper.GetChains().size()), uint32(mapper.GetUnmapped().size()));
		for (const SkeletonMapper::Unmapped &u : mapper.GetUnmapped())
			o(u.mJointIdx, u.mParentJointIdx);
		for (int j = 0; j < n1; ++j)
			o(mapper.GetMappedJointIdx(j)); } },
	{ "random", [](In &i, Out &o) {
		// Skeleton 2 has the joints of skeleton 1 with other joints in between, above and below them
		Skeleton skeleton1, skeleton2;
		int n1 = i.Int(1, 6);
		Array<int> in_2;
		int extra = 0;
		for (int j = 0; j < n1; ++j)
		{
			int parent1 = j == 0 || i.Int(0, 7) == 0? -1 : i.Int(0, j - 1);
			skeleton1.AddJoint(sName(j), parent1);
			int parent2 = parent1 < 0? -1 : in_2[parent1];
			for (int k = i.Int(0, 4) - 2; k > 0; --k)
				parent2 = int(skeleton2.AddJoint("x" + std::to_string(extra++), parent2));
			// Sometimes another hierarchy
			if (i.Int(0, 9) == 0)
				parent2 = i.Int(-1, skeleton2.GetJointCount() - 1);
			in_2.push_back(int(skeleton2.AddJoint(sName(j), parent2)));
			if (i.Int(0, 3) == 0)
				skeleton2.AddJoint("x" + std::to_string(extra++), i.Int(-1, skeleton2.GetJointCount() - 1));
		}
		int n2 = skeleton2.GetJointCount();
		Array<Mat44> neutral1, neutral2, pose1, pose2;
		for (int j = 0; j < n1; ++j)
		{
			neutral1.push_back(i.Transform(5));
			pose1.push_back(i.Transform(5));
		}
		for (int j = 0; j < n2; ++j)
		{
			neutral2.push_back(i.Transform(5));
			pose2.push_back(i.Transform(1));
		}
		SkeletonMapper mapper;
		mapper.Initialize(&skeleton1, neutral1.data(), &skeleton2, neutral2.data());
		int lock = i.Int(0, 2);
		if (lock == 1)
			mapper.LockAllTranslations(&skeleton2, neutral2.data());
		else if (lock == 2)
		{
			// C++ reads before the array for a locked root
			bool locked[32];
			for (int j = 0; j < n2; ++j)
				locked[j] = i.Int(0, 2) == 0 && skeleton2.GetJoint(j).mParentJointIndex >= 0;
			mapper.LockTranslations(&skeleton2, locked, neutral2.data());
		}
		sPushMapper(o.mWords, mapper, pose1, pose2, false);
		for (int j = 0; j < n1; ++j)
			o(mapper.GetMappedJointIdx(j));
		for (int j = 0; j < n2; ++j)
			o(mapper.IsJointTranslationLocked(j)); } },
	{ "files", [](In &i, Out &o) {
		const Skeleton *ragdoll = sSkeleton(false), *high = sSkeleton(true);
		sPushBytes(i.mWords, sBinary(*ragdoll));
		SkeletonPose neutral1 = sSample(4, 0.0f), neutral2 = sSample(cFirstHighDetail + 1, 0.0f);
		SkeletonPose pose1 = sSample(6, i.Range(0, 4)), pose2 = sSample(cFirstHighDetail, i.Range(0, 4));
		SkeletonMapper mapper;
		mapper.Initialize(ragdoll, neutral1.GetJointMatrices().data(), high, neutral2.GetJointMatrices().data());
		if (i.Int(0, 1) != 0)
			mapper.LockAllTranslations(high, neutral2.GetJointMatrices().data());
		Array<Mat44> local(pose2.GetJointCount());
		pose2.CalculateLocalSpaceJointMatrices(local.data());
		sPushMapper(o.mWords, mapper, pose1.GetJointMatrices(), local, true); } },
});
