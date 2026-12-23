// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"
#include <Jolt/Core/StreamWrapper.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Physics/Body/Body.h>
#include <Jolt/Physics/Body/BodyManager.h>
#include <Jolt/Physics/SoftBody/SoftBodyCreationSettings.h>
#include <Jolt/Physics/SoftBody/SoftBodyMotionProperties.h>
#include <Jolt/Physics/SoftBody/SoftBodySharedSettings.h>
#include <Jolt/Physics/StateRecorderImpl.h>
#include <sstream>

namespace {

using Settings = SoftBodySharedSettings;

constexpr uint cNumJoints = 3;

class Layers final : public BroadPhaseLayerInterface
{
public:
	uint				GetNumBroadPhaseLayers() const override						{ return 1; }
	BroadPhaseLayer		GetBroadPhaseLayer(ObjectLayer) const override				{ return BroadPhaseLayer(0); }
#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
	const char *		GetBroadPhaseLayerName(BroadPhaseLayer) const override		{ return ""; }
#endif
};

/// The number of bytes, then the bytes, padded to 4
void sBytes(Words &w, std::string inBytes)
{
	w.push_back(uint32(inBytes.size()));
	inBytes.resize((inBytes.size() + 3) & ~size_t(3));
	for (size_t b = 0; b < inBytes.size(); b += 4)
	{
		uint32 word;
		memcpy(&word, inBytes.data() + b, 4);
		w.push_back(word);
	}
}

/// A small cloth with edges, and often with skinned vertices, rods and a kinematic vertex
Ref<Settings> sSettings(uint32 inSeed)
{
	In i(inSeed); // Its numbers are not recorded: the Rust test reads the bytes of the settings
	Ref<Settings> s = new Settings;

	int nx = i.Int(2, 3), nz = i.Int(1, 8) == 1? 3 : 2;
	for (int z = 0; z < nz; ++z)
		for (int x = 0; x < nx; ++x)
		{
			Vec3 p = Vec3(float(x), 0, float(z)) + i.V3(-0.2f, 0.2f), v = i.V3(-1, 1);
			Float3 position, velocity;
			p.StoreFloat3(&position);
			v.StoreFloat3(&velocity);
			s->mVertices.push_back(Settings::Vertex(position, velocity, i.Range(0.1f, 10)));
		}
	int num = nx * nz;
	if (i.Int(0, 3) == 0)
		s->mVertices[i.Int(0, num - 1)].mInvMass = 0.0f;
	for (int z = 0; z < nz - 1; ++z)
		for (int x = 0; x < nx - 1; ++x)
		{
			uint32 v = uint32(x + z * nx);
			s->AddFace(Settings::Face(v, v + nx, v + nx + 1));
			s->AddFace(Settings::Face(v, v + nx + 1, v + 1));
		}
	Settings::VertexAttributes attributes;
	attributes.mCompliance = attributes.mShearCompliance = i.Range(0, 0.01f);
	s->CreateConstraints(&attributes, 1, Settings::EBendType::None);

	if (i.Int(0, 3) != 0)
	{
		int num_inv_bind = i.Int(1, 3);
		for (int b = 0; b < num_inv_bind; ++b)
		{
			uint32 joint = uint32(i.Int(0, cNumJoints - 1));
			s->mInvBindMatrices.push_back(Settings::InvBind(joint, i.Transform(2)));
		}
		bool all = i.Int(0, 1) == 0;
		for (int v = 0; v < num; ++v)
			if (all || i.Int(0, 1) == 0)
			{
				int kind = i.Int(0, 4);
				float max_distance = kind == 0? 0.0f : kind == 1? FLT_MAX : kind == 2? -i.Range(0, 1) : i.Range(0, 1);
				Settings::Skinned k(uint32(v), max_distance, i.Range(0, 1), i.Range(0.1f, 2));
				int num_weights = i.Int(0, 8) == 0? 0 : i.Int(1, 4);
				for (int w = 0; w < 4; ++w)
				{
					k.mWeights[w].mInvBindIndex = uint32(i.Int(0, num_inv_bind - 1));
					// A weight of 0 ends the list, so weights after it are not used
					k.mWeights[w].mWeight = w < num_weights || (w > num_weights && i.Int(0, 1) == 0)? i.Range(i.Int(0, 5) == 0? -1.0f : 0.05f, 1) : 0.0f;
				}
				s->mSkinnedConstraints.push_back(k);
			}
		s->CalculateSkinnedConstraintNormals();
	}

	if (i.Int(0, 1) == 0)
	{
		int num_rods = i.Int(1, num - 1);
		for (int r = 0; r < num_rods; ++r)
			s->mRodStretchShearConstraints.push_back(Settings::RodStretchShear(uint32(r), uint32(r + 1)));
		for (int r = 0; r < num_rods - 1; ++r)
			s->mRodBendTwistConstraints.push_back(Settings::RodBendTwist(uint32(r), uint32(r + 1)));
		s->CalculateRodProperties();
	}

	s->Optimize();
	return s;
}

SoftBodyCreationSettings sCreation(In &i)
{
	Ref<Settings> settings = sSettings(i.Bits());
	std::ostringstream stream;
	StreamOutWrapper wrapper(stream);
	settings->SaveBinaryState(wrapper);
	sBytes(i.mWords, stream.str());

	double range = i.Int(0, 1) != 0? 1.0e6 : 10.0;
	double x = i.RangeD(-range, range), y = i.RangeD(-range, range), z = i.RangeD(-range, range);
	Quat rotation = i.Rot();
	SoftBodyCreationSettings creation(settings, RVec3(DVec3(x, y, z)), rotation, 0);
	creation.mMakeRotationIdentity = i.Int(0, 1) != 0;
	return creation;
}

void sPut(Out &o, const Body &inBody)
{
	const SoftBodyMotionProperties *mp = static_cast<const SoftBodyMotionProperties *>(inBody.GetMotionProperties());
	o(mp->GetInverseMassUnchecked(), mp->GetInverseInertiaDiagonal(), mp->GetInertiaRotation(), mp->GetVolume());
	o(inBody.GetWorldSpaceBounds().mMin, inBody.GetWorldSpaceBounds().mMax);
	o(mp->GetSkinnedVertexTransform());

	// The part of the state after that of a rigid body
	StateRecorderImpl all, rigid;
	mp->SaveState(all);
	mp->MotionProperties::SaveState(rigid);
	sBytes(o.mWords, all.GetData().substr(rigid.GetDataSize()));
}

void sData(In &i, Out &o)
{
	Layers layers;
	BodyManager manager;
	manager.Init(1, 1, layers);
	TempAllocatorMalloc allocator;

	SoftBodyCreationSettings creation = sCreation(i);
	Body *body = manager.AllocateSoftBody(creation);
	SoftBodyMotionProperties *mp = static_cast<SoftBodyMotionProperties *>(body->GetMotionProperties());
	sPut(o, *body);

	auto skin = [&](bool inHard)
	{
		Quat rotation = i.Rot();
		Vec3 translation = i.V3(-10, 10);
		RMat44 com = RMat44::sRotationTranslation(rotation, RVec3(translation));
		Mat44 joints[cNumJoints];
		for (Mat44 &joint : joints)
			joint = i.Transform(2);
		mp->SkinVertices(com, joints, cNumJoints, inHard, allocator);
	};
	auto set_vertex = [&]()
	{
		SoftBodyVertex &v = mp->GetVertex(uint(i.Int(0, int(mp->GetVertices().size()) - 1)));
		v.mPosition = i.V3(-2, 2);
		v.mVelocity = i.V3(-2, 2);
		return &v;
	};
	auto set_rod = [&]()
	{
		if (int num_rods = int(mp->GetSettings()->mRodStretchShearConstraints.size()); num_rods > 0)
		{
			uint rod = uint(i.Int(0, num_rods - 1));
			mp->SetRodRotation(rod, i.Rot());
			mp->SetRodAngularVelocity(rod, i.V3(-2, 2));
		}
	};

	for (int n = i.Int(1, 6); n > 0; --n)
	{
		int kind = i.Int(0, 7);
		switch (kind)
		{
		case 0:
		case 1:
		case 2:
			skin(i.Int(0, 2) == 0);
			break;

		case 3:
			mp->SetEnableSkinConstraints(i.Int(0, 1) != 0);
			skin(false); // Moves the kinematic vertices itself when the constraints are off
			break;

		case 4:
			{
				SoftBodyVertex *v = set_vertex();
				int mass = i.Int(0, 3);
				float inv_mass = i.Range(0.1f, 10);
				v->mInvMass = mass == 0? 0.0f : mass == 1? -inv_mass : mass == 2? std::numeric_limits<float>::quiet_NaN() : inv_mass;
				mp->CalculateMassAndInertia();
				break;
			}

		case 5:
			set_rod();
			break;

		case 6:
			creation = sCreation(i);
			body->ApplySoftBodyCreationSettings(creation, layers);
			break;

		default:
			{
				StateRecorderImpl saved, state;
				body->SaveState(saved);
				// Other predicted bounds, the last 6 numbers, so that they differ from the local bounds
				std::string bytes = saved.GetData();
				Vec3 predicted[2];
				predicted[0] = i.V3(-3, 0);
				predicted[1] = i.V3(0, 3);
				for (int v = 0; v < 6; ++v)
				{
					float value = predicted[v / 3][v % 3];
					memcpy(bytes.data() + bytes.size() - 24 + 4 * v, &value, 4);
				}
				state.WriteBytes(bytes.data(), bytes.size());
				set_vertex();
				set_rod();
				skin(true);
				state.Rewind();
				body->RestoreState(state);
				break;
			}
		}
		sPut(o, *body);
	}

	manager.FreeBody(body);
}

Register sRegister("phys.soft_body_data", { { "data", sData } });

} // namespace
