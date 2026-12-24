// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

// Public functions that no other golden vector and no trace reaches.

#include "Oracle.h"
#include <Jolt/Physics/Character/CharacterVirtual.h>
#include <Jolt/Physics/Collision/ContactListener.h>
#include <Jolt/Physics/Collision/Shape/OffsetCenterOfMassShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/SoftBody/SoftBodySharedSettings.h>

static Register sGoldenGaps("phys.golden_gaps", {
	{ "normalize_weights", [](In &i, Out &o) {
		SoftBodySharedSettings::Skinned skinned;
		for (SoftBodySharedSettings::SkinWeight &w : skinned.mWeights)
			w.mWeight = i.F();
		skinned.NormalizeWeights();
		for (const SoftBodySharedSettings::SkinWeight &w : skinned.mWeights)
			o(w.mWeight); } },
	{ "contact_points", [](In &i, Out &o) {
		ContactManifold manifold;
		manifold.mBaseOffset = RVec3(i.D3());
		manifold.mRelativeContactPointsOn1.push_back(i.V3());
		manifold.mRelativeContactPointsOn2.push_back(i.V3());
		o(manifold.GetWorldSpaceContactPointOn1(0), manifold.GetWorldSpaceContactPointOn2(0)); } },
	{ "character_transforms", [](In &i, Out &o) {
		CharacterVirtualSettings settings;
		Vec3 center_of_mass = i.V3(-1, 1);
		settings.mShape = new OffsetCenterOfMassShape(new SphereShape(0.5f), center_of_mass);
		settings.mShapeOffset = i.V3(-10, 10);
		settings.mUp = i.Dir();
		settings.mCharacterPadding = i.Range(0, 0.5f);
		RVec3 position = RVec3(i.D3());
		Quat rotation = i.Rot();
		// Without an inner body it uses no system
		Ref<CharacterVirtual> character = new CharacterVirtual(&settings, position, rotation, 0, nullptr);
		o(character->GetCenterOfMassPosition(), character->GetWorldTransform(), character->GetCenterOfMassTransform()); } },
});
