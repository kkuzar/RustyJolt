// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"

// To call the functions of the solver one by one on any vertices
#define private public
#include <Jolt/Physics/SoftBody/SoftBodyMotionProperties.h>
#include <Jolt/Physics/SoftBody/SoftBodySharedSettings.h>
#undef private
#include <Jolt/Physics/SoftBody/SoftBodyUpdateContext.h>

namespace {

using Settings = SoftBodySharedSettings;

/// The parts of a world that a function needs
enum : uint32 { VELOCITY = 1, FACE = 2, ROD = 4, EDGE = 8, BEND = 16, VOLUME = 32, SKIN = 64, BEND_TWIST = 128, LRA = 256, MOTION = 512, GROUPS = 1024 };

/// Draws with its own generator and records only the final values, which the Rust test reads
struct Draw
{
	float		F(float inV)							{ sPush(mIn.mWords, inV); return inV; }
	uint32		U(uint32 inV)							{ sPush(mIn.mWords, inV); return inV; }
	Vec3		V(Vec3Arg inV)							{ sPush(mIn.mWords, inV); return inV; }
	Quat		Q(QuatArg inV)							{ sPush(mIn.mWords, inV); return inV; }

	int			Int(int inMin, int inMax)				{ return mRandom.Int(inMin, inMax); }
	float		Range(float inMin, float inMax)			{ return mRandom.Range(inMin, inMax); }
	bool		OneIn(int inN)							{ return Int(1, inN) == 1; }

	/// The settings also accept negative values, so a few of them are
	bool		Negative()								{ return !mBounded && OneIn(24); }
	float		InvMass()
	{
		float v = mAllFixed || OneIn(4)? 0.0f : OneIn(3)? 1.0f : Range(0.01f, 10.0f);
		return F(Negative()? -v : v);
	}
	float		Compliance()
	{
		int k = Int(0, 7);
		float v;
		if (mBounded)
			v = k < 4? Range(1.0e-4f, 0.01f) : k == 4? FLT_MAX : Range(0.01f, 1.0f);
		else
			v = k < 3? 0.0f : k == 3? 1.0e-7f : k == 4? FLT_MAX : Range(0.0f, 0.01f);
		return F(Negative()? -v : v);
	}
	Vec3		Small(float inRange)					{ float x = Range(-inRange, inRange), y = Range(-inRange, inRange), z = Range(-inRange, inRange); return Vec3(x, y, z); }
	Quat		Rotation()								{ return Q(mRandom.Rot()); }

	/// A point: on a small grid, so that points are equal and faces flat or degenerate, or anywhere
	Vec3		Point()
	{
		Vec3 p;
		if (mMode == 0)
		{
			int x = Int(-1, 1), y = Int(-1, 1), z = Int(-1, 1);
			p = Vec3(float(x), float(y), float(z));
		}
		else
		{
			p = Small(2.0f);
			if (mMode == 2 && !OneIn(8))
				p.SetY(0.0f);
		}
		return V(mScale * p);
	}

	In &		mIn;
	In			mRandom;
	int			mMode = 0;
	float		mScale = 1.0f;
	bool		mAllFixed = false;
	bool		mBounded = false;
};

void sRun(uint32 inParts, In &i, Out &o, const std::function<void(SoftBodyMotionProperties &, const SoftBodyUpdateContext &)> &inApply)
{
	Draw d { i, In(i.Bits()) };
	static constexpr float cScales[] = { 1.0f, 1.0f, 1.0f, 100.0f, 1.0e-3f, 3.0e-4f, 1.0e-6f, 1.0e-7f };
	d.mMode = d.Int(0, 2);
	d.mScale = cScales[d.Int(0, int(std::size(cScales)) - 1)];
	d.mAllFixed = d.OneIn(8);
	// All constraints after each other: stiff ones on small or large shapes blow up to NaN, which a debug build refuses
	if ((inParts & GROUPS) != 0)
	{
		d.mScale = 1.0f;
		d.mBounded = true;
	}

	Ref<Settings> s = new Settings;
	SoftBodyMotionProperties mp;
	mp.mSettings = s;
	SoftBodyUpdateContext context;
	context.mSubStepDeltaTime = d.F(d.OneIn(2)? 1.0f / 300.0f : d.Range(1.0e-4f, 0.1f));

	int n = int(d.U(uint32(d.Int(4, 8))));
	mp.mVertices.resize(n);
	for (SoftBodyVertex &v : mp.mVertices)
	{
		v.mPosition = d.Point();
		v.mInvMass = d.InvMass();
		v.mVelocity = (inParts & VELOCITY) != 0? d.V(d.Small(5.0f)) : Vec3::sZero();
		v.mPreviousPosition = v.mPosition;
	}
	auto vertex = [&]() { return d.U(uint32(d.Int(0, n - 1))); };
	// The end index of each list for each group
	int num_groups = (inParts & GROUPS) != 0? 3 : 1;
	s->mUpdateGroups.resize(num_groups, { 0, 0, 0, 0, 0, 0, 0 });
	auto count = [&]() { return int(d.U(uint32((inParts & GROUPS) != 0? d.Int(0, 2) : d.Int(1, 4)))); };

	uint32 num_rods = 0;
	if ((inParts & ROD) != 0)
	{
		num_rods = d.U(uint32(d.Int(1, 4)));
		for (uint32 r = 0; r < num_rods; ++r)
		{
			uint32 a = vertex(), b = vertex();
			Settings::RodStretchShear rod(a, b);
			rod.mLength = d.F(d.OneIn(8)? 0.0f : d.mScale * d.Range(0.1f, 3.0f));
			rod.mInvMass = d.InvMass();
			rod.mCompliance = d.Compliance();
			s->mRodStretchShearConstraints.push_back(rod);
			SoftBodyMotionProperties::RodState state;
			state.mRotation = d.Rotation();
			state.mAngularVelocity = d.V(d.Small(5.0f));
			mp.mRodStates.push_back(state);
		}
	}

	if ((inParts & SKIN) != 0)
	{
		mp.mEnableSkinConstraints = d.U(!d.OneIn(8)) != 0;
		mp.mSkinStatePreviousPositionValid = d.U(!d.OneIn(3)) != 0;
		mp.mSkinnedMaxDistanceMultiplier = d.F(d.OneIn(2)? 1.0f : d.Range(0.0f, 2.0f));
		mp.mNumIterations = d.U(uint32(d.Int(1, 7)));
		context.mNextIteration = d.U(uint32(d.Int(1, int(mp.mNumIterations))));
	}

	for (int g = 0; g < num_groups; ++g)
	{
		if ((inParts & EDGE) != 0)
			for (int c = count(); c > 0; --c)
			{
				uint32 a = vertex(), b = vertex();
				Settings::Edge e(a, b);
				e.mRestLength = d.F(d.mScale * (d.OneIn(3)? 1.0f : d.Range(0.0f, 3.0f)));
				e.mCompliance = d.Compliance();
				s->mEdgeConstraints.push_back(e);
			}
		if ((inParts & BEND) != 0)
			for (int c = count(); c > 0; --c)
			{
				Settings::DihedralBend b;
				for (uint32 &v : b.mVertex) v = vertex();
				b.mCompliance = d.Compliance();
				b.mInitialAngle = d.F(d.OneIn(3)? 0.0f : d.Range(-7.0f, 7.0f));
				s->mDihedralBendConstraints.push_back(b);
			}
		if ((inParts & VOLUME) != 0)
			for (int c = count(); c > 0; --c)
			{
				Settings::Volume v;
				for (uint32 &x : v.mVertex) x = vertex();
				v.mSixRestVolume = d.F(Cubed(d.mScale) * (d.OneIn(3)? 0.0f : d.Range(0.0f, 8.0f)));
				v.mCompliance = d.Compliance();
				s->mVolumeConstraints.push_back(v);
			}
		if ((inParts & SKIN) != 0)
		{
			mp.mSkinState.resize(n);
			for (int c = count(); c > 0; --c)
			{
				uint32 v = vertex();
				int k = d.Int(0, 7);
				float max_distance = d.F(k == 0? 0.0f : k == 1? FLT_MAX : (k == 2 && !d.mBounded? -1.0f : 1.0f) * d.mScale * d.Range(0.0f, 2.0f));
				float back_stop_distance = d.F(d.OneIn(3)? FLT_MAX : d.mScale * d.Range(0.0f, 1.0f));
				float radius = d.F(d.OneIn(8)? 0.0f : d.mScale * d.Range(0.0f, 2.0f));
				s->mSkinnedConstraints.push_back(Settings::Skinned(v, max_distance, back_stop_distance, radius));

				SoftBodyMotionProperties::SkinState &state = mp.mSkinState[v];
				state.mNormal = d.mRandom.Dir();
				state.mPosition = d.mScale * d.Small(2.0f);
				// Sometimes the vertex is in the center of the back stop sphere
				if (d.OneIn(4) && back_stop_distance < FLT_MAX)
					state.mPosition = mp.mVertices[v].mPosition + state.mNormal * (back_stop_distance + radius);
				state.mPreviousPosition = d.OneIn(2)? state.mPosition : d.mScale * d.Small(2.0f);
				if (d.OneIn(16))
					state.mPreviousPosition = Vec3::sNaN();
				d.U(v);
				d.V(state.mPreviousPosition);
				d.V(state.mPosition);
				d.V(state.mNormal);
			}
		}
		if ((inParts & BEND_TWIST) != 0)
			for (int c = count(); c > 0; --c)
			{
				uint32 a = d.U(uint32(d.Int(0, int(num_rods) - 1))), b = d.U(uint32(d.Int(0, int(num_rods) - 1)));
				Settings::RodBendTwist r(a, b);
				r.mCompliance = d.Compliance();
				r.mOmega0 = d.OneIn(4)? d.Q(Quat::sZero()) : d.Rotation();
				s->mRodBendTwistConstraints.push_back(r);
			}
		if ((inParts & LRA) != 0)
			for (int c = count(); c > 0; --c)
			{
				uint32 a = vertex(), b = vertex();
				float max_distance = d.F(d.OneIn(4)? 0.0f : d.OneIn(8)? FLT_MAX : d.mScale * d.Range(0.0f, 3.0f));
				s->mLRAConstraints.push_back({ a, b, max_distance });
			}
		Settings::UpdateGroup &group = s->mUpdateGroups[g];
		group.mEdgeEndIndex = uint(s->mEdgeConstraints.size());
		group.mLRAEndIndex = uint(s->mLRAConstraints.size());
		group.mRodStretchShearEndIndex = (inParts & GROUPS) != 0? d.U(uint32(g == 2? num_rods : d.Int(g == 0? 0 : int(s->mUpdateGroups[g - 1].mRodStretchShearEndIndex), int(num_rods)))) : num_rods;
		group.mRodBendTwistEndIndex = uint(s->mRodBendTwistConstraints.size());
		group.mDihedralBendEndIndex = uint(s->mDihedralBendConstraints.size());
		group.mVolumeEndIndex = uint(s->mVolumeConstraints.size());
		group.mSkinnedEndIndex = uint(s->mSkinnedConstraints.size());
	}

	if ((inParts & FACE) != 0)
	{
		mp.mPressure = d.F(d.OneIn(8)? 0.0f : d.OneIn(8)? -1.0f : d.Range(0.0f, 100.0f));
		for (int c = int(d.U(uint32(d.Int(1, 8)))); c > 0; --c)
		{
			uint32 a = vertex(), b = vertex(), e = vertex();
			s->mFaces.push_back({ a, b, e, 0 });
		}
	}

	if ((inParts & MOTION) != 0)
	{
		context.mGravity = d.V(d.OneIn(4)? Vec3::sZero() : d.Small(10.0f));
		Vec3 force = d.V(d.OneIn(2)? Vec3::sZero() : d.Small(100.0f));
		force.StoreFloat3(&mp.mForce);
		mp.mLinearDamping = d.F(d.OneIn(4)? 0.0f : d.OneIn(4)? 100000.0f : d.Range(0.0f, 100.0f));
	}

	inApply(mp, context);

	for (const SoftBodyVertex &v : mp.mVertices)
	{
		o(v.mPosition);
		if ((inParts & (VELOCITY | FACE)) != 0)
			o(v.mVelocity);
		if ((inParts & MOTION) != 0)
			o(v.mPreviousPosition);
	}
	for (const SoftBodyMotionProperties::RodState &r : mp.mRodStates)
		if ((inParts & MOTION) != 0)
			o(r.mRotation, r.mPreviousRotationInternal);
		else
			o(r.mRotation);
}

} // namespace

static Register sSoftBodySolver("phys.soft_body_solver", {
	{ "edge", [](In &i, Out &o) { sRun(EDGE, i, o, [](auto &mp, auto &c) { mp.ApplyEdgeConstraints(c, 0, uint(mp.mSettings->mEdgeConstraints.size())); }); } },
	{ "bend", [](In &i, Out &o) { sRun(BEND, i, o, [](auto &mp, auto &c) { mp.ApplyDihedralBendConstraints(c, 0, uint(mp.mSettings->mDihedralBendConstraints.size())); }); } },
	{ "volume", [](In &i, Out &o) { sRun(VOLUME, i, o, [](auto &mp, auto &c) { mp.ApplyVolumeConstraints(c, 0, uint(mp.mSettings->mVolumeConstraints.size())); }); } },
	{ "skin", [](In &i, Out &o) { sRun(SKIN, i, o, [](auto &mp, auto &c) { mp.ApplySkinConstraints(c, 0, uint(mp.mSettings->mSkinnedConstraints.size())); }); } },
	{ "rod_stretch_shear", [](In &i, Out &o) { sRun(ROD, i, o, [](auto &mp, auto &c) { mp.ApplyRodStretchShearConstraints(c, 0, uint(mp.mSettings->mRodStretchShearConstraints.size())); }); } },
	{ "rod_bend_twist", [](In &i, Out &o) { sRun(ROD | BEND_TWIST, i, o, [](auto &mp, auto &c) { mp.ApplyRodBendTwistConstraints(c, 0, uint(mp.mSettings->mRodBendTwistConstraints.size())); }); } },
	{ "lra", [](In &i, Out &o) { sRun(LRA, i, o, [](auto &mp, auto &) { mp.ApplyLRAConstraints(0, uint(mp.mSettings->mLRAConstraints.size())); }); } },
	{ "pressure", [](In &i, Out &o) { sRun(VELOCITY | FACE, i, o, [](auto &mp, auto &c) { mp.ApplyPressure(c); }); } },
	{ "integrate", [](In &i, Out &o) { sRun(VELOCITY | ROD | MOTION, i, o, [](auto &mp, auto &c) { mp.IntegratePositions(c); }); } },
	{ "group", [](In &i, Out &o) { sRun(GROUPS | EDGE | BEND | VOLUME | SKIN | ROD | BEND_TWIST | LRA, i, o, [](auto &mp, auto &c) {
		for (uint g = 0; g < 3; ++g)
			mp.ProcessGroup(c, g); }); } },
});
