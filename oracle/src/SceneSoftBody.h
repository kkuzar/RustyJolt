// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#pragma once

#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Physics/Body/BodyLock.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/Physics/SoftBody/SoftBodyCreationSettings.h>
#include <Jolt/Physics/SoftBody/SoftBodyMotionProperties.h>
#include <Jolt/Physics/SoftBody/SoftBodySharedSettings.h>
#include <PerformanceTest/Layers.h>
#include <algorithm>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

/// The soft body lines of a scene, see oracle/scenes/README.md. The Rust tests do the same.
class SoftScene
{
	using Line = std::istringstream;
	using Settings = SoftBodySharedSettings;

public:
	struct Pair
	{
		BodyID			mSoftBody;
		BodyID			mOtherBody;
		int				mMode;
	};

	/// @return false when the command is not one of the soft bodies
	bool				Execute(PhysicsSystem &ioSystem, std::vector<BodyID> &ioBodies, const std::string &inCommand, Line &ioLine)
	{
		if (inCommand == "soft_attributes")
		{
			mAttributes.mCompliance = Get<float>(ioLine);
			mAttributes.mShearCompliance = Get<float>(ioLine);
			mAttributes.mBendCompliance = Get<float>(ioLine);
			std::string word = Get<std::string>(ioLine);
			mAttributes.mLRAType = word == "euclidean"? Settings::ELRAType::EuclideanDistance : word == "geodesic"? Settings::ELRAType::GeodesicDistance : Settings::ELRAType::None;
			mAttributes.mLRAMaxDistanceMultiplier = Get<float>(ioLine);
			word = Get<std::string>(ioLine);
			mBend = word == "dihedral"? Settings::EBendType::Dihedral : word == "distance"? Settings::EBendType::Distance : Settings::EBendType::None;
		}
		else if (inCommand == "soft_body")
			Add(ioSystem.GetBodyInterface(), ioBodies, ioLine);
		else if (inCommand == "soft_listener")
		{
			BodyID soft_body = GetBody(ioBodies, ioLine), other_body = GetBody(ioBodies, ioLine);
			mListener.push_back({ soft_body, other_body, Get<int>(ioLine) });
		}
		else if (inCommand == "custom_update")
			mCustomUpdates.push_back(GetBody(ioBodies, ioLine));
		else if (inCommand == "skin" || inCommand == "vertex_velocity" || inCommand == "vertex_inv_mass")
		{
			BodyLockWrite lock(ioSystem.GetBodyLockInterface(), GetBody(ioBodies, ioLine));
			Body &body = lock.GetBody();
			SoftBodyMotionProperties &motion = *static_cast<SoftBodyMotionProperties *>(body.GetMotionProperties());
			if (inCommand == "skin")
			{
				Vec3 translation = GetVec3(ioLine);
				Mat44 joint = Mat44::sRotationTranslation(GetQuat(ioLine), translation);
				bool hard = Get<int>(ioLine) != 0;
				TempAllocatorMalloc temp;
				motion.SkinVertices(body.GetCenterOfMassTransform(), &joint, 1, hard, temp);
			}
			else
			{
				SoftBodyVertex &vertex = motion.GetVertex(Get<uint>(ioLine));
				if (inCommand == "vertex_velocity")
					vertex.mVelocity = GetVec3(ioLine);
				else
					vertex.mInvMass = Get<float>(ioLine);
			}
		}
		else
			return false;
		return true;
	}

	/// The custom_update lines, once per step
	void				Update(PhysicsSystem &ioSystem, float inDeltaTime) const
	{
		for (BodyID id : mCustomUpdates)
		{
			BodyLockWrite lock(ioSystem.GetBodyLockInterface(), id);
			Body &body = lock.GetBody();
			static_cast<SoftBodyMotionProperties *>(body.GetMotionProperties())->CustomUpdate(inDeltaTime, body, ioSystem);
		}
	}

	std::vector<Pair>	mListener;													///< What the listener answers

private:
	template <class T>
	static T			Get(Line &ioLine)
	{
		T value;
		if (!(ioLine >> value))
		{
			std::cerr << "Cannot read scene line: " << ioLine.str() << std::endl;
			std::exit(1);
		}
		return value;
	}

	static Vec3			GetVec3(Line &ioLine)										{ float x = Get<float>(ioLine), y = Get<float>(ioLine), z = Get<float>(ioLine); return Vec3(x, y, z); }
	static Quat			GetQuat(Line &ioLine)										{ float x = Get<float>(ioLine), y = Get<float>(ioLine), z = Get<float>(ioLine), w = Get<float>(ioLine); return Quat(x, y, z, w); }
	static BodyID		GetBody(const std::vector<BodyID> &inBodies, Line &ioLine)	{ return inBodies.at(Get<size_t>(ioLine)); }

	static void			AddVertex(Settings &ioSettings, Vec3Arg inPosition, float inInvMass)
	{
		Settings::Vertex v;
		inPosition.StoreFloat3(&v.mPosition);
		v.mInvMass = inInvMass;
		ioSettings.mVertices.push_back(v);
	}

	Ref<Settings>		Cloth(Line &ioLine) const
	{
		uint nx = Get<uint>(ioLine), nz = Get<uint>(ioLine);
		float spacing = Get<float>(ioLine);
		std::string fixed = Get<std::string>(ioLine);
		Ref<Settings> settings = new Settings;
		const float offset_x = -0.5f * spacing * (nx - 1), offset_z = -0.5f * spacing * (nz - 1);
		for (uint z = 0; z < nz; ++z)
			for (uint x = 0; x < nx; ++x)
			{
				bool end_x = x == 0 || x == nx - 1, end_z = z == 0 || z == nz - 1;
				bool kinematic = fixed == "corners"? end_x && end_z : fixed == "first_row"? z == 0 : fixed == "ends" && end_z;
				AddVertex(*settings, Vec3(offset_x + x * spacing, 0.0f, offset_z + z * spacing), kinematic? 0.0f : 1.0f);
			}
		auto index = [nx](uint inX, uint inZ) { return inX + inZ * nx; };
		for (uint z = 0; z < nz - 1; ++z)
			for (uint x = 0; x < nx - 1; ++x)
			{
				settings->AddFace(Settings::Face(index(x, z), index(x, z + 1), index(x + 1, z + 1)));
				settings->AddFace(Settings::Face(index(x, z), index(x + 1, z + 1), index(x + 1, z)));
			}
		settings->CreateConstraints(&mAttributes, 1, mBend);
		return settings;
	}

	Ref<Settings>		Sphere(Line &ioLine) const
	{
		float radius = Get<float>(ioLine);
		uint num_theta = Get<uint>(ioLine), num_phi = Get<uint>(ioLine);
		Ref<Settings> settings = new Settings;
		AddVertex(*settings, radius * Vec3::sUnitSpherical(0, 0), 1.0f);
		AddVertex(*settings, radius * Vec3::sUnitSpherical(JPH_PI, 0), 1.0f);
		for (uint theta = 1; theta < num_theta - 1; ++theta)
			for (uint phi = 0; phi < num_phi; ++phi)
				AddVertex(*settings, radius * Vec3::sUnitSpherical(JPH_PI * theta / (num_theta - 1), 2.0f * JPH_PI * phi / num_phi), 1.0f);
		auto index = [num_theta, num_phi](uint inTheta, uint inPhi) -> uint {
			return inTheta == 0? 0 : inTheta == num_theta - 1? 1 : 2 + (inTheta - 1) * num_phi + inPhi % num_phi;
		};
		for (uint phi = 0; phi < num_phi; ++phi)
		{
			for (uint theta = 0; theta < num_theta - 2; ++theta)
			{
				settings->AddFace(Settings::Face(index(theta, phi), index(theta + 1, phi), index(theta + 1, phi + 1)));
				if (theta > 0)
					settings->AddFace(Settings::Face(index(theta, phi), index(theta + 1, phi + 1), index(theta, phi + 1)));
			}
			settings->AddFace(Settings::Face(index(num_theta - 2, phi + 1), index(num_theta - 2, phi), index(num_theta - 1, 0)));
		}
		settings->CreateConstraints(&mAttributes, 1, mBend);
		return settings;
	}

	Ref<Settings>		Rods(Line &ioLine) const
	{
		uint n = Get<uint>(ioLine);
		float length = Get<float>(ioLine);
		Ref<Settings> settings = new Settings;
		uint half = (n - 1) / 2;
		for (uint i = 0; i < n; ++i)
		{
			uint x = i > half? i - half : 0, y = min(i, half);
			AddVertex(*settings, Vec3(x * length, -(y * length), 0.0f), i == 0? 0.0f : 1.0f);
		}
		float bend = mAttributes.mBendCompliance < FLT_MAX? mAttributes.mBendCompliance : 0.0f;
		for (uint i = 0; i < n - 1; ++i)
		{
			bool last = i == n - 2;
			settings->mRodStretchShearConstraints.emplace_back(last? i + 1 : i, last? i : i + 1, mAttributes.mCompliance);
			if (i > 0)
				settings->mRodBendTwistConstraints.emplace_back(i - 1, i, bend);
		}
		settings->CalculateRodProperties();
		return settings;
	}

	void				Add(BodyInterface &ioBodies, std::vector<BodyID> &ioIDs, Line &ioLine) const
	{
		std::string kind = Get<std::string>(ioLine);
		Ref<Settings> settings;
		if (kind == "cloth")
			settings = Cloth(ioLine);
		else if (kind == "cube")
		{
			uint n = Get<uint>(ioLine);
			settings = Settings::sCreateCube(n, Get<float>(ioLine));
		}
		else if (kind == "sphere")
			settings = Sphere(ioLine);
		else
			settings = Rods(ioLine);

		Real x = Get<Real>(ioLine), y = Get<Real>(ioLine), z = Get<Real>(ioLine);
		SoftBodyCreationSettings creation(settings, RVec3(x, y, z), Quat::sIdentity(), Layers::MOVING);
		bool optimize = kind != "cube";
		for (std::string word; ioLine >> word;)
			if (word == "rotation")
				creation.mRotation = GetQuat(ioLine);
			else if (word == "keep_rotation")
				creation.mMakeRotationIdentity = false;
			else if (word == "iterations")
				creation.mNumIterations = Get<uint>(ioLine);
			else if (word == "pressure")
				creation.mPressure = Get<float>(ioLine);
			else if (word == "friction")
				creation.mFriction = Get<float>(ioLine);
			else if (word == "restitution")
				creation.mRestitution = Get<float>(ioLine);
			else if (word == "damping")
				creation.mLinearDamping = Get<float>(ioLine);
			else if (word == "gravity_factor")
				creation.mGravityFactor = Get<float>(ioLine);
			else if (word == "vertex_radius")
				creation.mVertexRadius = Get<float>(ioLine);
			else if (word == "fixed_position")
				creation.mUpdatePosition = false;
			else if (word == "no_sleep")
				creation.mAllowSleeping = false;
			else if (word == "double_sided")
				creation.mFacesDoubleSided = true;
			else if (word == "skinned")
			{
				float max_distance = Get<float>(ioLine), back_distance = Get<float>(ioLine), back_radius = Get<float>(ioLine);
				for (uint v = 0; v < (uint)settings->mVertices.size(); ++v)
				{
					Settings::Skinned skinned(v, max_distance, back_distance, back_radius);
					skinned.mWeights[0] = Settings::SkinWeight(0, 1.0f);
					settings->mSkinnedConstraints.push_back(skinned);
				}
				settings->mInvBindMatrices.push_back(Settings::InvBind(0, Mat44::sIdentity()));
				settings->CalculateSkinnedConstraintNormals();
				optimize = true;
			}
			else if (word == "skin_free")
			{
				uint k = Get<uint>(ioLine);
				auto &skinned = settings->mSkinnedConstraints;
				skinned.erase(std::remove_if(skinned.begin(), skinned.end(), [k](const Settings::Skinned &s) { return s.mVertex % k == 0; }), skinned.end());
				settings->CalculateSkinnedConstraintNormals();
			}
			else if (word == "volume_compliance")
			{
				float compliance = Get<float>(ioLine);
				for (Settings::Volume &v : settings->mVolumeConstraints)
					v.mCompliance = compliance;
			}
			else
			{
				std::cerr << "Unknown option: " << word << std::endl;
				std::exit(1);
			}
		if (optimize)
			settings->Optimize();
		creation.mUserData = ioIDs.size();
		ioIDs.push_back(ioBodies.CreateAndAddSoftBody(creation, EActivation::Activate));
	}

	Settings::VertexAttributes	mAttributes;
	Settings::EBendType			mBend = Settings::EBendType::Distance;
	std::vector<BodyID>			mCustomUpdates;
};
