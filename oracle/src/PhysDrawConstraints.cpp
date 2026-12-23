// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"
#include "OffsetShape.h"
#include <Jolt/Core/StreamWrapper.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Constraints/ConeConstraint.h>
#include <Jolt/Physics/Constraints/DistanceConstraint.h>
#include <Jolt/Physics/Constraints/FixedConstraint.h>
#include <Jolt/Physics/Constraints/GearConstraint.h>
#include <Jolt/Physics/Constraints/HingeConstraint.h>
#include <Jolt/Physics/Constraints/PathConstraint.h>
#include <Jolt/Physics/Constraints/PathConstraintPathHermite.h>
#include <Jolt/Physics/Constraints/PointConstraint.h>
#include <Jolt/Physics/Constraints/PulleyConstraint.h>
#include <Jolt/Physics/Constraints/RackAndPinionConstraint.h>
#include <Jolt/Physics/Constraints/SixDOFConstraint.h>
#include <Jolt/Physics/Constraints/SliderConstraint.h>
#include <Jolt/Physics/Constraints/SwingTwistConstraint.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/Renderer/DebugRendererRecorder.h>
#include <limits>
#include <sstream>

namespace { // Other files have types and functions with these names

/// A recorder, and beside its bytes what it does not record: the bounds and the LOD scale of a geometry, and the texts
class Logger : public DebugRenderer
{
public:
	Logger()												{ Initialize(); Take(); mExtra.clear(); }

	virtual void	DrawLine(RVec3Arg inFrom, RVec3Arg inTo, ColorArg inColor) override { mRecorder.DrawLine(inFrom, inTo, inColor); }
	virtual void	DrawTriangle(RVec3Arg inV1, RVec3Arg inV2, RVec3Arg inV3, ColorArg inColor, ECastShadow inCastShadow) override { mRecorder.DrawTriangle(inV1, inV2, inV3, inColor, inCastShadow); }
	virtual Batch	CreateTriangleBatch(const Triangle *inTriangles, int inTriangleCount) override { return Base().CreateTriangleBatch(inTriangles, inTriangleCount); }
	virtual Batch	CreateTriangleBatch(const Vertex *inVertices, int inVertexCount, const uint32 *inIndices, int inIndexCount) override { return Base().CreateTriangleBatch(inVertices, inVertexCount, inIndices, inIndexCount); }

	virtual void	DrawText3D(RVec3Arg inPosition, const string_view &inString, ColorArg inColor, float inHeight) override
	{
		sPush(mExtra, inPosition);
		sPush(mExtra, inColor.mU32);
		sPush(mExtra, inHeight);
		for (char c : inString)
			mExtra.push_back(uint32(uint8(c)));
	}

	virtual void	DrawGeometry(RMat44Arg inModelMatrix, const AABox &inWorldSpaceBounds, float inLODScaleSq, ColorArg inModelColor, const GeometryRef &inGeometry, ECullMode inCullMode, ECastShadow inCastShadow, EDrawMode inDrawMode) override
	{
		// The minimum and maximum of NEON order -0 before 0, those of SSE do not
		AABox &bounds = const_cast<Geometry *>(inGeometry.GetPtr())->mBounds;
		bounds.mMin += Vec3::sZero();
		bounds.mMax += Vec3::sZero();
		AABox world = inWorldSpaceBounds;
		world.mMin += Vec3::sZero();
		world.mMax += Vec3::sZero();
		sPush(mExtra, world.mMin);
		sPush(mExtra, world.mMax);
		sPush(mExtra, inLODScaleSq);
		mRecorder.DrawGeometry(inModelMatrix, inWorldSpaceBounds, inLODScaleSq, inModelColor, inGeometry, inCullMode, inCastShadow, inDrawMode);
	}

	std::string		Take()									{ std::string bytes = mData.str(); mData.str({}); return bytes; }

	/// The end of a frame and what was drawn since the last call
	void			Result(Out &o)
	{
		mRecorder.EndFrame();
		std::string bytes = Take();
		o(uint32(bytes.size()), uint64(HashBytes(bytes.data(), uint(bytes.size()))), uint64(HashBytes(mExtra.data(), uint(4 * mExtra.size()))));
		mExtra.clear();
	}

private:
	DebugRenderer &	Base()									{ return mRecorder; }

	std::ostringstream		mData;
	StreamOutWrapper		mStream { mData };
	DebugRendererRecorder	mRecorder { mStream };
	Words					mExtra;
};

struct Layers final : BroadPhaseLayerInterface
{
	uint			GetNumBroadPhaseLayers() const override						{ return 1; }
	BroadPhaseLayer	GetBroadPhaseLayer(ObjectLayer) const override				{ return BroadPhaseLayer(0); }
#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
	const char *	GetBroadPhaseLayerName(BroadPhaseLayer) const override		{ return ""; }
#endif
};

struct World
{
	Layers							mLayers;
	ObjectVsBroadPhaseLayerFilter	mObjectVsBroadPhase;
	ObjectLayerPairFilter			mObjectPairs;
	PhysicsSystem					mSystem;

					World()														{ mSystem.Init(2, 0, 1, 1, mLayers, mObjectVsBroadPhase, mObjectPairs); }
};

BodyCreationSettings sBodySettings(In &i)
{
	int kind = i.Int(0, 2);
	Vec3 half_extent = i.V3(0.5f, 1.5f);
	Vec3 position = i.V3(-2, 2);
	Quat rotation = i.Rot();
	Vec3 linear = i.V3(-3, 3);
	Vec3 angular = i.V3(-3, 3);
	BodyCreationSettings b(sOffsetShape(kind, half_extent), RVec3(position), rotation, EMotionType::Dynamic, 0);
	b.mLinearVelocity = linear;
	b.mAngularVelocity = angular;
	return b;
}

Body *sBody(In &i, World &inWorld)
{
	return inWorld.mSystem.GetBodyInterface().CreateBody(sBodySettings(i));
}

/// A point, in the space of the settings
RVec3 sPoint(In &i)
{
	return RVec3(i.V3(-1.5f, 1.5f));
}

/// An axis and a normal to it
void sAxes(In &i, Vec3 &outAxis, Vec3 &outNormal)
{
	outAxis = i.Dir();
	outNormal = outAxis.GetNormalizedPerpendicular();
}

EConstraintSpace sSpace(In &i)							{ return EConstraintSpace(i.Int(0, 1)); }
EMotorState sMotorState(In &i)							{ return EMotorState(i.Int(0, 3)); }

/// Two frames, so that the caches of the renderer are used
void sFrames(Out &o, TwoBodyConstraint &c)
{
	Logger logger;
	c.DrawConstraint(&logger);
	c.DrawConstraintLimits(&logger);
	c.DrawConstraintReferenceFrame(&logger);
	logger.Result(o);
	logger.NextFrame();
	c.DrawConstraintLimits(&logger);
	c.DrawConstraint(&logger);
	logger.Result(o);
}

/// Draws a constraint between two new bodies, or one of them and the world, after the setup of a step
template <class FillSettings, class SetUp>
void sDraw(In &i, Out &o, FillSettings inFill, SetUp inSetUp, int inMaxFixed = 4)
{
	World world;
	int fixed = i.Int(0, inMaxFixed); // A gear and a rack and pinion need two bodies that can move
	Body *b1 = fixed == 1? &Body::sFixedToWorld : sBody(i, world);
	Body *b2 = fixed == 2? &Body::sFixedToWorld : sBody(i, world);
	auto settings = inFill(i);
	settings.mDrawConstraintSize = i.Range(0.1f, 2);
	auto c = Ref(static_cast<TwoBodyConstraint *>(settings.Create(*b1, *b2)));
	inSetUp(i, *c);
	c->SetupVelocityConstraint(1.0f / 60.0f);
	sFrames(o, *c);
}
void sNothing(In &, TwoBodyConstraint &) { }

void sPointCase(In &i, Out &o)
{
	sDraw(i, o, [](In &i) {
		PointConstraintSettings s;
		s.mSpace = sSpace(i);
		s.mPoint1 = sPoint(i);
		s.mPoint2 = sPoint(i);
		return s;
	}, sNothing);
}

void sFixedCase(In &i, Out &o)
{
	sDraw(i, o, [](In &i) {
		FixedConstraintSettings s;
		s.mSpace = sSpace(i);
		s.mPoint1 = sPoint(i);
		s.mPoint2 = sPoint(i);
		sAxes(i, s.mAxisX1, s.mAxisY1);
		sAxes(i, s.mAxisX2, s.mAxisY2);
		return s;
	}, sNothing);
}

void sConeCase(In &i, Out &o)
{
	sDraw(i, o, [](In &i) {
		ConeConstraintSettings s;
		s.mSpace = sSpace(i);
		s.mPoint1 = sPoint(i);
		s.mPoint2 = sPoint(i);
		s.mTwistAxis1 = i.Dir();
		s.mTwistAxis2 = i.Dir();
		s.mHalfConeAngle = i.Range(0.05f, 3);
		return s;
	}, sNothing);
}

void sDistanceCase(In &i, Out &o)
{
	sDraw(i, o, [](In &i) {
		DistanceConstraintSettings s;
		s.mSpace = sSpace(i);
		s.mPoint1 = sPoint(i);
		s.mPoint2 = sPoint(i);
		s.mMinDistance = i.Range(0, 3);
		s.mMaxDistance = s.mMinDistance + i.Range(0, 2);
		return s;
	}, sNothing);
}

void sPulleyCase(In &i, Out &o)
{
	sDraw(i, o, [](In &i) {
		PulleyConstraintSettings s;
		s.mSpace = sSpace(i);
		s.mBodyPoint1 = sPoint(i);
		s.mBodyPoint2 = sPoint(i);
		s.mFixedPoint1 = sPoint(i);
		s.mFixedPoint2 = sPoint(i);
		s.mRatio = i.Range(0.1f, 3);
		s.mMinLength = i.Range(0, 8);
		s.mMaxLength = s.mMinLength + i.Range(0, 5);
		return s;
	}, sNothing);
}

void sGearCase(In &i, Out &o)
{
	sDraw(i, o, [](In &i) {
		GearConstraintSettings s;
		s.mSpace = sSpace(i);
		s.mHingeAxis1 = i.Dir();
		s.mHingeAxis2 = i.Dir();
		s.mRatio = i.Range(0.1f, 3);
		return s;
	}, sNothing, 0);
}

void sRackAndPinionCase(In &i, Out &o)
{
	sDraw(i, o, [](In &i) {
		RackAndPinionConstraintSettings s;
		s.mSpace = sSpace(i);
		s.mHingeAxis = i.Dir();
		s.mSliderAxis = i.Dir();
		s.mRatio = i.Range(0.1f, 3);
		return s;
	}, sNothing, 0);
}

void sHingeCase(In &i, Out &o)
{
	sDraw(i, o, [](In &i) {
		HingeConstraintSettings s;
		s.mSpace = sSpace(i);
		s.mPoint1 = sPoint(i);
		s.mPoint2 = sPoint(i);
		sAxes(i, s.mHingeAxis1, s.mNormalAxis1);
		sAxes(i, s.mHingeAxis2, s.mNormalAxis2);
		// Few values, so that the second renderer frame and other constraints find the pie in the cache
		s.mLimitsMin = -0.5f * float(i.Int(0, 6));
		s.mLimitsMax = 0.5f * float(i.Int(1, 6)); // Never equal to the minimum: that needs a spring
		return s;
	}, sNothing);
}

void sSliderCase(In &i, Out &o)
{
	sDraw(i, o, [](In &i) {
		SliderConstraintSettings s;
		s.mSpace = sSpace(i);
		s.mPoint1 = sPoint(i);
		s.mPoint2 = sPoint(i);
		sAxes(i, s.mSliderAxis1, s.mNormalAxis1);
		sAxes(i, s.mSliderAxis2, s.mNormalAxis2);
		if (i.Int(0, 1) == 0)
		{
			s.mLimitsMin = -i.Range(0, 2);
			s.mLimitsMax = i.Range(0, 2);
		}
		return s;
	}, [](In &i, TwoBodyConstraint &c) {
		SliderConstraint &slider = static_cast<SliderConstraint &>(c);
		slider.SetMotorState(sMotorState(i));
		slider.SetTargetPosition(i.Range(-2, 2));
		slider.SetTargetVelocity(i.Range(-3, 3));
	});
}

void sSwingTwistCase(In &i, Out &o)
{
	sDraw(i, o, [](In &i) {
		SwingTwistConstraintSettings s;
		s.mSpace = sSpace(i);
		s.mPosition1 = sPoint(i);
		s.mPosition2 = sPoint(i);
		sAxes(i, s.mTwistAxis1, s.mPlaneAxis1);
		sAxes(i, s.mTwistAxis2, s.mPlaneAxis2);
		s.mSwingType = ESwingType(i.Int(0, 1));
		s.mNormalHalfConeAngle = 0.5f * float(i.Int(0, 6));
		s.mPlaneHalfConeAngle = 0.5f * float(i.Int(0, 6));
		s.mTwistMinAngle = -0.5f * float(i.Int(0, 6));
		s.mTwistMaxAngle = 0.5f * float(i.Int(0, 6));
		return s;
	}, [](In &i, TwoBodyConstraint &c) {
		SwingTwistConstraint &swing_twist = static_cast<SwingTwistConstraint &>(c);
		swing_twist.SetSwingMotorState(sMotorState(i));
		swing_twist.SetTwistMotorState(sMotorState(i));
		swing_twist.SetTargetAngularVelocityCS(i.V3(-3, 3));
		swing_twist.SetTargetOrientationCS(i.Rot());
	});
}

void sSixDofCase(In &i, Out &o)
{
	using EAxis = SixDOFConstraintSettings::EAxis;
	sDraw(i, o, [](In &i) {
		SixDOFConstraintSettings s;
		s.mSpace = sSpace(i);
		s.mPosition1 = sPoint(i);
		s.mPosition2 = sPoint(i);
		sAxes(i, s.mAxisX1, s.mAxisY1);
		sAxes(i, s.mAxisX2, s.mAxisY2);
		s.mSwingType = ESwingType(i.Int(0, 1));
		for (int a = 0; a < EAxis::Num; ++a)
		{
			int kind = i.Int(0, 2);
			float min = -0.5f * float(i.Int(1, 4));
			float max = 0.5f * float(i.Int(1, 4));
			if (kind == 1)
				s.MakeFixedAxis(EAxis(a));
			else if (kind == 2)
				s.SetLimitedAxis(EAxis(a), min, max);
		}
		return s;
	}, [](In &i, TwoBodyConstraint &c) {
		SixDOFConstraint &six_dof = static_cast<SixDOFConstraint &>(c);
		for (int a = 0; a < EAxis::Num; ++a)
			six_dof.SetMotorState(EAxis(a), sMotorState(i));
		Vec3 velocity = i.V3(-3, 3);
		if (i.Int(0, 3) == 0)
			velocity = Vec3::sZero();
		six_dof.SetTargetAngularVelocityCS(velocity);
		six_dof.SetTargetOrientationCS(i.Rot());
	});
}

void sPathCase(In &i, Out &o)
{
	sDraw(i, o, [](In &i) {
		Ref<PathConstraintPathHermite> path = new PathConstraintPathHermite;
		// Paths that stay smooth: along the x axis, or around a circle
		bool looping = i.Int(0, 1) != 0;
		int num_points = looping? 4 : i.Int(2, 4);
		for (int n = 0; n < num_points; ++n)
		{
			Vec3 jitter = i.V3(-0.3f, 0.3f);
			static const Vec3 cCircle[] = { Vec3(1, 0, 0), Vec3(0, 0, 1), Vec3(-1, 0, 0), Vec3(0, 0, -1) };
			Vec3 position = looping? 2.0f * cCircle[n] : Vec3(1.5f * float(n), 0, 0);
			Vec3 tangent = looping? cCircle[(n + 1) % 4] : Vec3(1, 0, 0);
			tangent = (tangent + jitter).Normalized();
			Vec3 normal = (Vec3(0, 1, 0) - tangent.GetY() * tangent).Normalized();
			path->AddPoint(position + jitter, tangent, normal);
		}
		path->SetIsLooping(looping);
		PathConstraintSettings s;
		s.mPath = path;
		s.mPathPosition = i.V3(-1, 1);
		s.mPathRotation = i.Rot();
		s.mPathFraction = i.Range(0, 1);
		return s;
	}, [](In &i, TwoBodyConstraint &c) {
		PathConstraint &path = static_cast<PathConstraint &>(c);
		path.SetPositionMotorState(sMotorState(i));
		path.SetTargetPathFraction(i.Range(0, 1));
		path.SetTargetVelocity(i.Range(-3, 3));
	});
}

// The edges of the conditions of the drawing, which random values do not hit

/// Friction and velocity motors without a position motor, on a free and on a limited rotation
void sSixDofMotorsCase(In &i, Out &o)
{
	using EAxis = SixDOFConstraintSettings::EAxis;
	sDraw(i, o, [](In &i) {
		SixDOFConstraintSettings s;
		s.mSpace = sSpace(i);
		s.mPosition1 = sPoint(i);
		s.mPosition2 = sPoint(i);
		bool limited = i.Int(0, 1) != 0;
		for (int a = EAxis::RotationX; a <= EAxis::RotationZ; ++a)
		{
			if (limited)
				s.SetLimitedAxis(EAxis(a), -1.0f, 1.0f);
			s.mMaxFriction[a] = float(i.Int(0, 1));
		}
		return s;
	}, [](In &i, TwoBodyConstraint &c) {
		SixDOFConstraint &six_dof = static_cast<SixDOFConstraint &>(c);
		for (int a = EAxis::RotationX; a <= EAxis::RotationZ; ++a)
			six_dof.SetMotorState(EAxis(a), EMotorState(i.Int(0, 1)));
		six_dof.SetTargetAngularVelocityCS(i.V3(-3, 3));
		six_dof.SetTargetOrientationCS(i.Rot());
	});
}

/// Two equal bodies and points, so that the length is 0, the same as a limit or below it
void sDistanceEdgesCase(In &i, Out &o)
{
	World world;
	BodyCreationSettings b = sBodySettings(i);
	Body *b1 = world.mSystem.GetBodyInterface().CreateBody(b);
	Body *b2 = world.mSystem.GetBodyInterface().CreateBody(b);
	DistanceConstraintSettings s;
	s.mSpace = EConstraintSpace::LocalToBodyCOM;
	s.mMinDistance = float(i.Int(0, 1));
	s.mMaxDistance = s.mMinDistance + float(i.Int(0, 1));
	auto c = Ref(static_cast<TwoBodyConstraint *>(s.Create(*b1, *b2)));
	c->SetupVelocityConstraint(1.0f / 60.0f);
	sFrames(o, *c);
}

/// The length is the minimum or the maximum length
void sPulleyEdgesCase(In &i, Out &o)
{
	sDraw(i, o, [](In &i) {
		PulleyConstraintSettings s;
		s.mSpace = EConstraintSpace::LocalToBodyCOM;
		s.mBodyPoint1 = sPoint(i);
		s.mBodyPoint2 = sPoint(i);
		s.mFixedPoint1 = sPoint(i);
		s.mFixedPoint2 = sPoint(i);
		return s;
	}, [](In &i, TwoBodyConstraint &c) {
		PulleyConstraint &pulley = static_cast<PulleyConstraint &>(c);
		float length = pulley.GetCurrentLength();
		int kind = i.Int(0, 2);
		pulley.SetLength(kind == 2? 0.0f : length, kind == 0? length + 1.0f : length);
	});
}

/// Limits of a full turn are no limits
void sHingeEdgesCase(In &i, Out &o)
{
	sDraw(i, o, [](In &i) {
		HingeConstraintSettings s;
		s.mSpace = sSpace(i);
		s.mPoint1 = sPoint(i);
		s.mPoint2 = sPoint(i);
		sAxes(i, s.mHingeAxis1, s.mNormalAxis1);
		sAxes(i, s.mHingeAxis2, s.mNormalAxis2);
		s.mLimitsMin = i.Int(0, 1) != 0? -JPH_PI : -1.0f;
		s.mLimitsMax = i.Int(0, 1) != 0? JPH_PI : 1.0f;
		return s;
	}, sNothing);
}

/// A line along the x axis whose end is a sum of the steps of `DrawPath`, or whose closest point is not a number
class LinePath final : public PathConstraintPath
{
public:
	float			mEnd = 0.0f;
	bool			mNaN = false;

	virtual float	GetPathMaxFraction() const override									{ return mEnd; }
	virtual float	GetClosestPoint(Vec3Arg, float) const override						{ return mNaN? numeric_limits<float>::quiet_NaN() : 0.0f; }
	virtual void	GetPointOnPath(float inFraction, Vec3 &outPosition, Vec3 &outTangent, Vec3 &outNormal, Vec3 &outBinormal) const override
	{
		outPosition = Vec3(inFraction, 0, 0);
		outTangent = Vec3::sAxisX();
		outNormal = Vec3::sAxisY();
		outBinormal = Vec3::sAxisZ();
	}
};

void sPathEdgesCase(In &i, Out &o)
{
	sDraw(i, o, [](In &i) {
		Ref<LinePath> path = new LinePath;
		for (int n = i.Int(0, 5); n > 0; --n)
			path->mEnd += 0.1f;
		path->mNaN = i.Int(0, 1) != 0;
		PathConstraintSettings s;
		s.mPath = path;
		s.mPathPosition = i.V3(-1, 1);
		s.mPathRotation = i.Rot();
		return s;
	}, sNothing);
}

Register sRegister("phys.draw_constraints", {
	{ "point", sPointCase }, { "fixed", sFixedCase }, { "cone", sConeCase }, { "distance", sDistanceCase },
	{ "pulley", sPulleyCase }, { "gear", sGearCase }, { "rack_and_pinion", sRackAndPinionCase }, { "hinge", sHingeCase },
	{ "slider", sSliderCase }, { "swing_twist", sSwingTwistCase }, { "six_dof", sSixDofCase }, { "path", sPathCase },
	{ "six_dof_motors", sSixDofMotorsCase }, { "distance_edges", sDistanceEdgesCase }, { "pulley_edges", sPulleyEdgesCase },
	{ "hinge_edges", sHingeEdgesCase }, { "path_edges", sPathEdgesCase } });

} // namespace
