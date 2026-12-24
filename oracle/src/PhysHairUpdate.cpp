// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

// 60 updates of a random hair on the CPU backend. The input is only a seed: hair_update.rs makes the same scene. A record
// has one hash of all results per step, and at the end the positions and the render positions.
//
// The damping is 0 or so large that no velocity stays. Each time step gives iterations of 1/360 s or none, or no gradient
// depends on the step. So exp and pow of the C library get only arguments with an exact result. The strands of a scene
// with a grid have the same length, because C++ adds the unused places of short strands to the grid, and does not
// initialize them.

#include "HairScene.h"
#include <cerrno>

namespace {

struct Hash
{
	void			operator () (float inV)
	{
		Words w;
		sPush(w, inV);
		mHash = (((mHash << 5) | (mHash >> 27)) ^ w[0]) * 0x9e3779b1U;
	}
	void			operator () (const Float3 &inV)								{ (*this)(inV.x); (*this)(inV.y); (*this)(inV.z); }

	uint32			mHash = 0;
};

void sUpdate(In &i, Out &o, uint32 inFeatures)
{
	static Ref<ComputeSystem> compute_system = []() {
		Ref<ComputeSystem> s = CreateComputeSystemCPU().Get();
		HairRegisterShaders(static_cast<ComputeSystemCPU *>(s.GetPtr()));
		return s;
	}();
	static Ref<HairShaders> shaders = []() {
		Ref<HairShaders> s = new HairShaders;
		s->Init(compute_system);
		return s;
	}();

	Random random(i.Bits());
	Scene scene(random, inFeatures);
	HairSettings &settings = *scene.mSettings;
	settings.InitCompute(compute_system);
	Ref<ComputeQueue> queue = compute_system->CreateComputeQueue().Get();

	RVec3 position = random() % 2 == 0? RVec3::sZero() : RVec3(1000.0f, -50.0f, 300.0f);
	Quat rotation = random.Rotation(1.0f);

	// The bodies
	Layers layers;
	PhysicsSystem system;
	system.Init(16, 0, 16, 16, layers, layers, layers);
	system.SetGravity(random.Range3(-10.0f, 10.0f));
	BodyInterface &bodies = system.GetBodyInterface();
	Array<BodyID> ids;
	RefConst<Shape> last_shape;
	RVec3 last_position = RVec3::sZero();
	Quat last_rotation = Quat::sIdentity();
	Vec3 last_velocity = Vec3::sZero();
	if ((inFeatures & Hulls) != 0)
		for (int b = 0; b < 8; ++b)
		{
			uint32 r = random();
			RefConst<Shape> shape = random.NewShape();
			RVec3 body_position = position + random.Range3(-0.5f, 0.5f);
			Quat body_rotation = random.Rotation(1.0f);
			Vec3 linear_velocity = random.Range3(-1.0f, 1.0f);
			if (b % 2 != 0 && (r >> 7) % 2 == 0)
			{
				// At the same distance, the order of the hulls decides which angular velocity counts
				shape = last_shape;
				body_position = last_position;
				body_rotation = last_rotation;
				linear_velocity = last_velocity;
			}
			last_shape = shape;
			last_position = body_position;
			last_rotation = body_rotation;
			last_velocity = linear_velocity;
			BodyCreationSettings body(shape, body_position, body_rotation, EMotionType(r % 3), ObjectLayer((r >> 2) % 4));
			body.mIsSensor = (r >> 4) % 8 == 0;
			body.mOverrideMassProperties = EOverrideMassProperties::MassAndInertiaProvided;
			body.mMassPropertiesOverride.mMass = 1.0f;
			body.mMassPropertiesOverride.mInertia = Mat44::sIdentity();
			BodyID id = bodies.CreateAndAddBody(body, EActivation::DontActivate);
			Vec3 angular_velocity = random.Range3(-3.0f, 3.0f);
			bodies.SetLinearAndAngularVelocity(id, linear_velocity, angular_velocity);
			ids.push_back(id);
		}
	if (random() % 2 != 0)
		system.OptimizeBroadPhase();

	Hair hair(&settings, position, rotation, cHairLayer);
	bool skin = (inFeatures & Skin) != 0;
	Ref<ComputeBuffer> scalp;
	if (skin && scene.mExternalScalp)
	{
		scalp = compute_system->CreateComputeBuffer(ComputeBuffer::EType::UploadBuffer, settings.mScalpVertices.size(), sizeof(Float3)).Get();
		hair.SetScalpVerticesCB(scalp);
		hair.SetScalpTrianglesCB(settings.mScalpTrianglesCB);
		hair.SetScalpToHead(random.Transform(0.1f, 0.1f));
	}
	hair.Init(compute_system);

	Mat44 joint_to_hair = random.Transform(0.2f, 0.1f);
	Array<Mat44> joints = scene.mBindPose;
	bool has_grid = false;
	static const float cEdgeTimes[] = { 3.4f / 360.0f, 3.6f / 360.0f, -0.4f / 360.0f, 0.4f / 360.0f, 0.6f / 360.0f, 5.7f / 360.0f };
	static const float cTimes[] = { 1.0f / 60.0f, 1.0f / 30.0f, 1.0f / 120.0f, 1.0f / 360.0f, 0.0f, 1.0f };
	for (int step = 0; step < 60; ++step)
	{
		uint32 r = random();
		float delta_time = (inFeatures & Times) != 0? cTimes[r % 6] : (inFeatures & Edges) != 0? cEdgeTimes[r % 6] : cTimes[0];
		if ((inFeatures & Changes) != 0 && step % 12 == 11)
			sMaterials(random, inFeatures, settings.mMaterials);
		if ((inFeatures & Moves) != 0 && (r >> 4) % 4 == 0)
		{
			position += random.Range3(-0.1f, 0.1f);
			rotation = (random.Rotation(0.2f) * rotation).Normalized();
			uint32 part = (r >> 9) % 3;
			if (part != 1)
				hair.SetPosition(position);
			if (part != 2)
				hair.SetRotation(rotation);
			if ((r >> 6) % 8 == 0)
				hair.OnTeleported();
		}
		for (Mat44 &joint : joints)
			joint = joint * random.Transform(0.02f, 0.01f);
		if (scalp != nullptr)
		{
			Float3 *vertices = scalp->Map<Float3>(ComputeBuffer::EMode::Write);
			for (size_t v = 0; v < settings.mScalpVertices.size(); ++v)
				(Vec3(settings.mScalpVertices[v]) + random.Range3(-0.02f, 0.02f)).StoreFloat3(&vertices[v]);
			scalp->Unmap();
		}
		for (BodyID id : ids)
			bodies.SetPosition(id, bodies.GetPosition(id) + bodies.GetLinearVelocity(id) / 60.0f, EActivation::DontActivate);

		// Without matrices, the last ones count
		const Mat44 *joint_matrices = joints.empty() || (step > 0 && (r >> 11) % 4 == 0)? nullptr : joints.data();
		hair.Update(delta_time, joint_to_hair, joint_matrices, system, *shaders, compute_system, queue);
		hair.ReadBackGPUState(queue);
		hair.LockReadBackBuffers();

		Hash hash;
		for (size_t v = 0; v < settings.mSimVertices.size(); ++v)
		{
			hash(hair.GetPositions()[v]);
			for (int c = 0; c < 4; ++c)
				hash(hair.GetRotations()[v].GetXYZW()[c]);
			hash(hair.GetVelocities()[int(v)]);
			hash(hair.GetAngularVelocities()[int(v)]);
		}
		for (size_t v = 0; v < settings.mRenderVertices.size(); ++v)
			hash(hair.GetRenderPositions()[v]);
		if (skin)
			for (size_t v = 0; v < settings.mScalpVertices.size(); ++v)
				hash(hair.GetScalpVertices()[v]);
		// The grid is not initialized before the first iteration
		has_grid |= (settings.mMaterials[0].NeedsGrid() || settings.mMaterials[1].NeedsGrid()) && delta_time > 0.0f
			&& !(settings.mMaterials[0].GlobalPoseOnly() && settings.mMaterials[1].GlobalPoseOnly());
		if (has_grid)
			for (size_t c = 0; c < settings.mNeutralDensity.size(); ++c)
			{
				const Float4 &cell = hair.GetGridVelocityAndDensity()[c];
				hash(Float3(cell.x, cell.y, cell.z));
				hash(cell.w);
			}
		o(hash.mHash);

		if (step == 59 && (inFeatures & Large) == 0)
		{
			for (size_t v = 0; v < settings.mSimVertices.size(); ++v)
				o(Vec3(hair.GetPositions()[v]));
			for (size_t v = 0; v < settings.mRenderVertices.size(); ++v)
				o(Vec3(hair.GetRenderPositions()[v]));
		}
		hair.UnlockReadBackBuffers();
	}

	// The exp of the damping underflows, and glibc keeps that in errno. ObjectStreamTextIn::ReadIdentifier of a later module
	// looks at errno without clearing it, and would not read its file.
	errno = 0;
}

template <uint32 Features>
void sScene(In &i, Out &o) { sUpdate(i, o, Features); }

static Register sHairUpdate("phys.hair_update", {
	{ "Falling", sScene<0> },
	{ "Moving", sScene<Moves> },
	{ "Skinned", sScene<Skin | Moves> },
	{ "PoseOnly", sScene<PoseOnly | Moves> },
	{ "PoseOnlySkinned", sScene<PoseOnly | Moves | Skin | Times> },
	{ "Grid", sScene<Grid> },
	{ "Hulls", sScene<Hulls> },
	{ "Times", sScene<Times | Moves | Skin> },
	{ "All", sScene<Times | Moves | Skin | Grid | Hulls> },
	{ "Edges", sScene<Edges | Moves | Skin | Hulls> },
	{ "Large", sScene<Large | Moves | Skin | Grid | Hulls> },
	{ "Changes", sScene<Changes | Times | Moves | Skin | Grid | Hulls> },
});

} // namespace
