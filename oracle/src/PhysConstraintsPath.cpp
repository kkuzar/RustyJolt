// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "ConstraintCase.h"
#include "PathScene.h"
#include <Jolt/Core/StreamUtils.h>
#include <Jolt/Physics/Collision/Shape/OffsetCenterOfMassShape.h>

namespace {

using ConstraintCase::sHash;

/// Random points around the origin. A normal is near the Y axis, so that interpolated normals do not vanish.
Ref<PathConstraintPathHermite> sPath(In &i)
{
	Ref<PathConstraintPathHermite> path = new PathConstraintPathHermite;
	path->SetIsLooping(i.Int(0, 1) != 0);
	// With 1 point a loop has cusps, where the closest point has no tangent
	int count = i.Int(2, 5);
	Vec3 previous = Vec3::sZero();
	for (int n = 0; n < count; ++n)
	{
		Vec3 position = i.V3(-3, 3) * Vec3(1, 0.2f, 1);
		// The ends of a loop must differ
		if (!path->IsLooping() && n > 0 && i.Int(0, 7) == 0)
			position = previous;
		Vec3 tangent = i.V3(-4, 4);
		tangent.SetY(0.25f * tangent.GetY());
		Vec3 normal = Vec3(0, 1, 0) + i.V3(-0.3f, 0.3f);
		path->AddPoint(position, tangent, normal);
		previous = position;
	}
	return path;
}

void sPathPoint(const PathConstraintPath &inPath, float inFraction, Out &o)
{
	Vec3 position, tangent, normal, binormal;
	inPath.GetPointOnPath(inFraction, position, tangent, normal, binormal);
	o(position, tangent, normal, binormal);
}

/// Small integers: here the search hits the exact zeros and the limits of its tolerances, which random floats miss
void sGrid(In &i, Out &o)
{
	auto point = [&i] {
		int x = i.Int(-2, 2), y = i.Int(-1, 1), z = i.Int(-2, 2);
		return Vec3(float(x), float(y), float(z));
	};
	Ref<PathConstraintPathHermite> path = new PathConstraintPathHermite;
	int count = i.Int(2, 3);
	for (int n = 0; n < count; ++n)
	{
		Vec3 position = point();
		Vec3 tangent = 2.0f * point();
		path->AddPoint(position, tangent, Vec3::sAxisY());
	}
	for (int n = 0; n < 4; ++n)
	{
		float closest = path->GetClosestPoint(0.5f * point(), 0.0f);
		o(closest);
	}
}

void sHermite(In &i, Out &o)
{
	Ref<PathConstraintPathHermite> path = sPath(i);
	float max = path->GetPathMaxFraction();
	o(max, path->IsLooping());
	for (int n = 0; n < 4; ++n)
	{
		float fraction = i.Int(0, 3) == 0? float(i.Int(-1, int(max) + 1)) : i.Range(-2, max + 2);
		sPathPoint(*path, fraction, o);
		Vec3 position, tangent, normal, binormal;
		path->GetPointOnPath(fraction, position, tangent, normal, binormal);
		int kind = i.Int(0, 3);
		Vec3 search = kind == 0? position : kind == 1? position + i.V3(-0.1f, 0.1f) : kind == 2? i.V3(-5, 5) : i.V3(-100, 100);
		float closest = path->GetClosestPoint(search, i.Range(0, max));
		o(closest);
		sPathPoint(*path, closest, o);
	}
	std::ostringstream stream;
	StreamOutWrapper wrapper(stream);
	path->SaveBinaryState(wrapper);
	sHash(o, stream.str());

	sGrid(i, o);
}

MotorSettings sMotor(In &i)
{
	MotorSettings s = ConstraintCase::sMotorSettings(i);
	if (i.Int(0, 1) == 0)
		s.mSpringSettings.mMode = ESpringMode::MassNormalizedStiffnessAndDamping;
	return s;
}

Body *sBody(In &i, BodyInterface &inInterface, float inOffset, EMotionType inType)
{
	Vec3 half_extent = i.V3(0.5f, 1.5f);
	Ref<Shape> shape = new BoxShape(half_extent);
	if (i.Int(0, 1) == 0)
		shape = new OffsetCenterOfMassShape(shape, i.V3(-0.5f, 0.5f));
	Vec3 position = Vec3::sReplicate(inOffset) + i.V3(-1, 1);
	Quat rotation = i.Rot();
	BodyCreationSettings b(shape, RVec3(position), rotation, inType, 0);
	if (i.Int(0, 3) == 0)
		b.mAllowedDOFs = EAllowedDOFs(i.Int(1, 63));
	b.mLinearVelocity = i.V3(-3, 3);
	b.mAngularVelocity = i.V3(-3, 3);
	return inInterface.CreateBody(b);
}

void sResult(const PathConstraint &c, Out &o)
{
	Vector<2> position = c.GetTotalLambdaPosition(), hinge = c.GetTotalLambdaRotationHinge();
	o(c.GetPathFraction(), c.GetMaxFrictionForce(), c.GetTargetVelocity(), c.GetTargetPathFraction(), c.IsActive());
	o(position[0], position[1], c.GetTotalLambdaPositionLimits(), c.GetTotalLambdaMotor(), hinge[0], hinge[1], c.GetTotalLambdaRotation());
}

void sCase(In &i, Out &o, Body *b[2], float inOffset)
{
	PathConstraintSettings settings;
	settings.mEnabled = i.Int(0, 3) != 0;
	settings.mConstraintPriority = i.Bits();
	settings.mNumVelocityStepsOverride = i.Int(0, 255);
	settings.mNumPositionStepsOverride = i.Int(0, 255);
	Ref<PathConstraintPathHermite> path = sPath(i);
	settings.mPath = path;
	settings.mPathPosition = i.V3(-1, 1);
	settings.mPathRotation = i.Rot();
	settings.mPathFraction = i.Int(0, 2) == 0? 0.0f : i.Range(0, path->GetPathMaxFraction());
	settings.mMaxFrictionForce = i.Int(0, 1) == 0? 0.0f : i.Range(0, 1000);
	settings.mPositionMotorSettings = sMotor(i);
	settings.mRotationConstraintType = EPathRotationConstraintType(i.Int(0, 5));

	std::ostringstream stream;
	StreamOutWrapper wrapper(stream);
	settings.SaveBinaryState(wrapper);
	sHash(o, stream.str());

	auto create = [&] {
		Ref<PathConstraint> c = static_cast<PathConstraint *>(settings.Create(*b[0], *b[1]));
		sClearPathPadding(*c);
		return c;
	};
	Ref<PathConstraint> c = create();
	o(c->GetConstraintToBody1Matrix(), c->GetConstraintToBody2Matrix());
	sResult(*c, o);

	Out log; // The hash is enough for these
	for (int step = 0; step < 4; ++step)
	{
		int change = i.Int(0, 9);
		if (change == 0)
		{
			path = sPath(i);
			c->SetPath(path, i.Range(0, path->GetPathMaxFraction()));
		}
		else if (change == 1)
		{
			c->SetMaxFrictionForce(i.Int(0, 1) == 0? 0.0f : i.Range(0, 1000));
			c->GetPositionMotorSettings() = sMotor(i);
			sClearPathPadding(*c);
		}
		else if (change == 2 || change == 3)
		{
			// The world never changes its shape
			Vec3 delta = i.V3(-0.5f, 0.5f);
			BodyID id = b[change - 2]->GetID();
			if (!id.IsInvalid())
				c->NotifyShapeChanged(id, delta);
		}
		else if (change == 4)
			c->ResetWarmStart();
		else if (change == 5)
		{
			StateRecorderImpl state;
			c->SaveState(state);
			c = create();
			c->RestoreState(state);
			path = static_cast<PathConstraintPathHermite *>(const_cast<PathConstraintPath *>(c->GetPath()));
		}
		else if (change == 6)
		{
			// Another motion type or mass, while one body stays dynamic
			int which = i.Int(0, 1);
			Body &body = *b[which], &other = *b[1 - which];
			if (!body.GetID().IsInvalid() && !body.IsStatic())
			{
				if (body.IsDynamic() && other.IsDynamic())
					body.SetMotionType(EMotionType::Kinematic);
				else if (body.IsKinematic())
					body.SetMotionType(EMotionType::Dynamic);
				else
					body.GetMotionProperties()->SetInverseMass(i.Range(0.001f, 2));
			}
		}
		else if (change == 7)
			c->SetEnabled(!c->GetEnabled());

		// Move a body, so that the closest point changes
		if (i.Int(0, 1) == 0)
		{
			Body &body = *b[i.Int(0, 1)];
			Vec3 position = Vec3::sReplicate(inOffset) + i.V3(-4, 4);
			Quat rotation = i.Rot();
			if (!body.GetID().IsInvalid())
				body.SetPositionAndRotationInternal(RVec3(position), rotation);
		}

		float max = path->GetPathMaxFraction();
		c->SetPositionMotorState(EMotorState(i.Int(0, 3)));
		c->SetTargetVelocity(i.Range(-3, 3));
		c->SetTargetPathFraction(path->IsLooping()? i.Range(-2 * max, 2 * max) : i.Range(0, max));

		auto velocities = [&](bool inApplied) { log(inApplied, b[0]->GetLinearVelocity(), b[0]->GetAngularVelocity(), b[1]->GetLinearVelocity(), b[1]->GetAngularVelocity()); };
		float delta_time = 1.0f / float(i.Int(1, 4) * 30);
		c->SetupVelocityConstraint(delta_time);
		c->WarmStartVelocityConstraint(i.Int(0, 1) == 0? 1.0f : i.Range(0, 1));
		velocities(false);
		for (int k = 0; k < 3; ++k)
			velocities(c->SolveVelocityConstraint(delta_time));
		sResult(*c, o);
		for (int k = 0; k < 2; ++k)
		{
			bool applied = c->SolvePositionConstraint(delta_time, 0.2f);
			log(applied, b[0]->GetCenterOfMassPosition(), b[0]->GetRotation(), b[1]->GetCenterOfMassPosition(), b[1]->GetRotation());
		}
		StateRecorderImpl state;
		c->SaveState(state);
		sHash(log, sCanonicalState(state.GetData()));
	}
	o(uint32(log.mWords.size()), HashBytes(log.mWords.data(), uint(log.mWords.size() * sizeof(uint32))));
	sResult(*c, o);
}

/// Each pair of motion types. The world is one too.
void sSolve(In &i, Out &o)
{
	constexpr EMotionType S = EMotionType::Static, K = EMotionType::Kinematic, D = EMotionType::Dynamic;
	static constexpr EMotionType cPairs[][2] = { { D, D }, { D, K }, { D, S }, { K, D }, { S, D }, { S, D }, { D, S } };

	ConstraintCase::World world;
	BodyInterface &bodies = world.mSystem.GetBodyInterface();
	for (int n = 0; n < 7; ++n)
	{
		float offset = i.Int(0, 1) == 0? 0.0f : 1000.0f;
		Body *b[] = { n == 5? &Body::sFixedToWorld : sBody(i, bodies, offset, cPairs[n][0]), n == 6? &Body::sFixedToWorld : sBody(i, bodies, offset, cPairs[n][1]) };
		sCase(i, o, b, offset);
		for (const Body *body : b)
			if (body != &Body::sFixedToWorld)
				bodies.DestroyBody(body->GetID());
	}
}

Register sPathRegister("phys.path_hermite", { { "queries", sHermite } });
Register sRegister("phys.constraints_path", { { "solve", sSolve } });

} // namespace
