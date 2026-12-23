// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

// What CharacterVirtual draws on a floor with a step, a slope and a box, as `tests/golden/draw_character.rs`

#include "DrawLogger.h"
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Character/CharacterVirtual.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/CapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/RotatedTranslatedShape.h>
#include <Jolt/Physics/PhysicsSystem.h>

namespace { // Other files have types and functions with these names

struct Layers final : BroadPhaseLayerInterface
{
	uint			GetNumBroadPhaseLayers() const override						{ return 1; }
	BroadPhaseLayer	GetBroadPhaseLayer(ObjectLayer) const override				{ return BroadPhaseLayer(0); }
#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
	const char *	GetBroadPhaseLayerName(BroadPhaseLayer) const override		{ return ""; }
#endif
};

void sCharacter(In &i, Out &o)
{
	Layers layers;
	ObjectVsBroadPhaseLayerFilter object_vs_broad_phase;
	ObjectLayerPairFilter object_pairs;
	PhysicsSystem system;
	system.Init(8, 0, 16, 16, layers, object_vs_broad_phase, object_pairs);
	Vec3 base = i.V3(-20, 20);
	auto add = [&](Vec3 inHalfExtent, Vec3 inPosition, Quat inRotation) {
		system.GetBodyInterface().CreateAndAddBody(BodyCreationSettings(new BoxShape(inHalfExtent), RVec3(base + inPosition), inRotation, EMotionType::Static, 0), EActivation::DontActivate);
	};
	add(Vec3(10, 0.5f, 10), Vec3(0, -0.5f, 0), Quat::sIdentity());
	float height = i.Range(0.05f, 0.5f), x = i.Range(0.3f, 0.6f), depth = i.Range(0.02f, 1.0f);
	add(Vec3(depth, height, 5), Vec3(x + depth, 0, 0), Quat::sIdentity()); // A step in the direction x
	float angle = i.Range(0.2f, 1.4f), z = i.Range(0.5f, 1.5f);
	add(Vec3(5, 0.1f, 2), Vec3(0, 0, z + 1), Quat::sRotation(Vec3::sAxisX(), -angle));
	Vec3 position = i.V3(-1.5f, 1.5f);
	Quat rotation = i.Rot();
	add(Vec3(0.3f, 0.4f, 0.5f), position, rotation);

	CharacterVirtualSettings settings;
	settings.mShape = new RotatedTranslatedShape(Vec3(0, 0.8f, 0), Quat::sIdentity(), new CapsuleShape(0.5f, 0.3f));
	settings.mSupportingVolume = Plane(Vec3::sAxisY(), i.Range(-1, 0));
	float start = i.Range(0, 0.1f);
	Ref<CharacterVirtual> character = new CharacterVirtual(&settings, RVec3(base + Vec3(0, start, 0)), Quat::sIdentity(), 0, &system);
	float velocity_x = i.Range(0, 5), velocity_y = i.Range(-2, 0), velocity_z = i.Range(-1, 3);
	Vec3 velocity(velocity_x, velocity_y, velocity_z);

	CharacterVirtual::sDrawConstraints = i.Int(0, 1) != 0;
	CharacterVirtual::sDrawWalkStairs = i.Int(0, 3) != 0;
	CharacterVirtual::sDrawStickToFloor = i.Int(0, 1) != 0;
	CharacterVirtual::sDrawSupportingVolume = i.Int(0, 1) != 0;
	TempAllocatorMalloc allocator;
	DrawLogger logger;
	for (int n = i.Int(1, 12); n > 0; --n)
	{
		character->SetLinearVelocity(velocity);
		character->ExtendedUpdate(1.0f / 60.0f, Vec3(0, -9.81f, 0), { }, { }, { }, { }, { }, allocator);
	}
	CharacterVirtual::sDrawConstraints = CharacterVirtual::sDrawWalkStairs = CharacterVirtual::sDrawStickToFloor = CharacterVirtual::sDrawSupportingVolume = false;
	logger.Result(o);
	o(character->GetPosition());
}

Register sRegister("phys.draw_character", { { "character", sCharacter } });

} // namespace
