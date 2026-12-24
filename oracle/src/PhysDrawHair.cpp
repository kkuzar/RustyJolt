// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

// What hair draws after some updates. The input is a seed and the switches: draw_hair.rs makes the same hair

#include "DrawLogger.h"
#include "HairScene.h"

namespace { // Other files have types and functions with these names

void sDraw(In &i, Out &o)
{
	DrawLogger renderer;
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

	Random random(uint32(i.Int(0, 1 << 30)));
	uint32 bits = uint32(i.Int(0, 4095));
	uint32 begin = uint32(i.Int(0, 2));
	int end = i.Int(0, 8);
	int color = i.Int(0, 8) % 7; // More of the first one, whose color depends on the strands before
	int steps = i.Int(1, 4);

	Scene scene(random, Skin | Moves | ((bits & 2048) != 0? Grid : 0));
	HairSettings &settings = *scene.mSettings;
	uint32 num_vertices = uint32(settings.mRenderVertices.size());
	for (HairSettings::RVertex &v : settings.mRenderVertices)
		if (v.mInfluences[0].mVertexIndex == HairSettings::cNoInfluence) // Without it C++ reads outside its map
			v.mInfluences[0].mVertexIndex = random() % uint32(settings.mSimVertices.size());
	settings.mRenderStrands.push_back(HairSettings::RStrand(0, num_vertices / 2));
	settings.mRenderStrands.push_back(HairSettings::RStrand(num_vertices / 2, num_vertices));
	settings.InitCompute(compute_system);
	Ref<ComputeQueue> queue = compute_system->CreateComputeQueue().Get();

	float x = random.Range(-10.0f, 10.0f), y = random.Range(-10.0f, 10.0f), z = random.Range(-10.0f, 10.0f);
	Quat rotation = random.Rotation(1.0f);

	Layers layers;
	PhysicsSystem system;
	system.Init(4, 0, 16, 16, layers, layers, layers);

	Hair hair(&settings, RVec3(x, y, z), rotation, cHairLayer);
	Ref<ComputeBuffer> scalp;
	if (scene.mExternalScalp)
	{
		scalp = compute_system->CreateComputeBuffer(ComputeBuffer::EType::UploadBuffer, settings.mScalpVertices.size(), sizeof(Float3)).Get();
		hair.SetScalpVerticesCB(scalp);
		hair.SetScalpTrianglesCB(settings.mScalpTrianglesCB);
		Float3 *vertices = scalp->Map<Float3>(ComputeBuffer::EMode::Write);
		for (size_t v = 0; v < settings.mScalpVertices.size(); ++v)
			(Vec3(settings.mScalpVertices[v]) + random.Range3(-0.02f, 0.02f)).StoreFloat3(&vertices[v]);
		scalp->Unmap();
	}
	hair.Init(compute_system);

	Mat44 joint_to_hair = random.Transform(0.2f, 0.1f);
	for (int step = 0; step < steps; ++step)
	{
		hair.Update(1.0f / 60.0f, joint_to_hair, scene.mBindPose.data(), system, *shaders, compute_system, queue);
		x += random.Range(-0.1f, 0.1f);
		hair.SetPosition(RVec3(x, y, z));
	}
	hair.ReadBackGPUState(queue);

	Hair::DrawSettings draw;
	draw.mSimulationStrandBegin = begin;
	draw.mSimulationStrandEnd = end == 8? UINT_MAX : uint32(end);
	draw.mDrawRods = (bits & 1) != 0;
	draw.mDrawUnloadedRods = (bits & 2) != 0;
	draw.mDrawVertexVelocity = (bits & 4) != 0;
	draw.mDrawAngularVelocity = (bits & 8) != 0;
	draw.mDrawOrientations = (bits & 16) != 0;
	// C++ swaps the grid sizes in x and z, and with more cells in x reads outside the grid. Without a grid it does not
	// initialize the current one
	UVec4 size = settings.mGridSize;
	bool in_range = size.GetX() <= size.GetZ();
	bool has_grid = in_range && (settings.mMaterials[0].NeedsGrid() || settings.mMaterials[1].NeedsGrid())
		&& !(settings.mMaterials[0].GlobalPoseOnly() && settings.mMaterials[1].GlobalPoseOnly());
	draw.mDrawNeutralDensity = (bits & 32) != 0 && in_range;
	draw.mDrawGridDensity = (bits & 64) != 0 && has_grid;
	draw.mDrawGridVelocity = (bits & 128) != 0 && has_grid;
	draw.mDrawSkinPoints = (bits & 256) != 0;
	draw.mDrawRenderStrands = (bits & 512) != 0;
	draw.mDrawInitialGravity = (bits & 1024) != 0;
	draw.mRenderStrandColor = Hair::ERenderStrandColor(color);
	hair.Draw(draw, &renderer);

	renderer.Result(o);
}

Register sRegister("phys.draw_hair", {{"draw", sDraw}});

} // namespace
