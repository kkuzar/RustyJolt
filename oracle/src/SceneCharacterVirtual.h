// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#pragma once

#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Physics/Character/CharacterVirtual.h>
#include <Jolt/Physics/StateRecorderImpl.h>
#include <cstring>

/// The scene commands of `CharacterVirtual`, as `tests/common/scene_character_virtual.rs`, which describes them.
/// SceneFile.h includes it
class SceneCharacterVirtual : public SceneGroup
{
public:
	bool				Execute(const std::string &inCommand, SceneFile &ioScene, PhysicsSystem &inSystem, std::istringstream &ioLine) override
	{
		if (inCommand == "character_virtual")
		{
			Add(inSystem, ioLine);
			return true;
		}
		if (inCommand.rfind("cv_", 0) != 0)
			return false;
		size_t index = SceneFile::Get<size_t>(ioLine);
		if (index >= mCharacters.size() || mCharacters[index] == nullptr)
			SceneFile::Fail(ioLine);
		Character &c = *mCharacters[index];
		CharacterVirtual &character = *c.mCharacter;
		if (inCommand == "cv_remove")
		{
			mOthers.Remove(&character);
			mCharacters[index] = nullptr;
		}
		else if (inCommand == "cv_velocity")
			c.mVelocity = SceneFile::GetVec3(ioLine);
		else if (inCommand == "cv_jump")
			c.mJump = SceneFile::Get<float>(ioLine);
		else if (inCommand == "cv_listener")
			c.mListener.mBits = SceneFile::Get<uint32>(ioLine);
		else if (inCommand == "cv_update")
		{
			Vec3 up = character.GetUp();
			c.mSettings.mStickToFloorStepDown = up * -SceneFile::Get<float>(ioLine);
			c.mSettings.mWalkStairsStepUp = up * SceneFile::Get<float>(ioLine);
			c.mSettings.mWalkStairsMinStepForward = SceneFile::Get<float>(ioLine);
			c.mSettings.mWalkStairsStepForwardTest = SceneFile::Get<float>(ioLine);
			c.mSettings.mWalkStairsStepDownExtra = up * -SceneFile::Get<float>(ioLine);
		}
		else if (inCommand == "cv_shape")
		{
			float max_penetration = SceneFile::Get<float>(ioLine);
			ShapeRefC shape = SceneFile::GetShape(ioLine);
			bool changed = character.SetShape(shape, max_penetration, inSystem.GetDefaultBroadPhaseLayerFilter(Layers::MOVING), inSystem.GetDefaultLayerFilter(Layers::MOVING), { }, { }, mTempAllocator);
			if (changed)
				character.SetInnerBodyShape(shape);
			c.mListener.Add(12, &character, { uint32(changed) });
		}
		else if (inCommand == "cv_position")
			character.SetPosition(SceneFile::GetRVec3(ioLine));
		else if (inCommand == "cv_rotation")
			character.SetRotation(SceneFile::GetQuat(ioLine));
		else if (inCommand == "cv_refresh")
			character.RefreshContacts(inSystem.GetDefaultBroadPhaseLayerFilter(Layers::MOVING), inSystem.GetDefaultLayerFilter(Layers::MOVING), { }, { }, mTempAllocator);
		else if (inCommand == "cv_save")
		{
			c.mState.Clear();
			character.SaveState(c.mState);
		}
		else if (inCommand == "cv_restore")
		{
			c.mState.Rewind();
			character.RestoreState(c.mState);
		}
		else
			SceneFile::Fail(ioLine);
		return true;
	}

	void				BeforeUpdate(PhysicsSystem &, TempAllocator &, float inDeltaTime) override	{ mDeltaTime = inDeltaTime; }

	void				AfterUpdate(PhysicsSystem &inSystem) override
	{
		Vec3 gravity = inSystem.GetGravity();
		for (const unique_ptr<Character> &c : mCharacters)
		{
			if (c == nullptr)
				continue;
			CharacterVirtual &character = *c->mCharacter;
			character.UpdateGroundVelocity();
			Vec3 up = character.GetUp();
			Vec3 current = character.GetLinearVelocity();
			Vec3 ground = character.GetGroundVelocity();
			Vec3 velocity = up * current.Dot(up);
			if (character.GetGroundState() == CharacterBase::EGroundState::OnGround && current.Dot(up) - ground.Dot(up) < 0.1f)
			{
				velocity = ground + up * c->mJump;
				c->mJump = 0.0f;
			}
			velocity += gravity * mDeltaTime;
			velocity += c->mVelocity;
			character.SetLinearVelocity(velocity);
			character.ExtendedUpdate(mDeltaTime, gravity, c->mSettings, inSystem.GetDefaultBroadPhaseLayerFilter(Layers::MOVING), inSystem.GetDefaultLayerFilter(Layers::MOVING), { }, { }, mTempAllocator);
		}
	}

	void				UpdateHash(uint64 &ioHash) const override
	{
		for (const unique_ptr<Character> &c : mCharacters)
		{
			if (c == nullptr)
				continue;
			const CharacterVirtual &character = *c->mCharacter;
			StateRecorderImpl state;
			character.SaveState(state);
			// What SaveState leaves out
			for (const CharacterContact &contact : character.GetActiveContacts())
			{
				contact.SaveState(state);
				state.Write(contact.mUserData);
			}
			state.Write(character.GetGroundUserData());
			string data = state.GetData();
			ioHash = HashBytes(data.data(), uint(data.size()), ioHash);
		}
		ioHash = HashBytes(mLog.data(), uint(mLog.size() * sizeof(uint32)), ioHash);
		mLog.clear();
	}

private:
	using Words = std::vector<uint32>;

	/// The words of all callbacks since the last hash, and the options of one character
	class Listener : public CharacterContactListener
	{
	public:
		void			Add(uint32 inKind, const CharacterVirtual *inCharacter, const Words &inWords) const
		{
			mLog->push_back(inKind);
			mLog->push_back(inCharacter->GetID().GetValue());
			mLog->insert(mLog->end(), inWords.begin(), inWords.end());
		}

		static void		Push(Words &ioWords, float inValue)
		{
			uint32 bits = 0x7fc00000;
			if (inValue == inValue)
				memcpy(&bits, &inValue, 4);
			ioWords.push_back(bits);
		}

		static void		Push(Words &ioWords, Vec3Arg inValue)
		{
			for (int i = 0; i < 3; ++i)
				Push(ioWords, inValue[i]);
		}

		static void		PushR(Words &ioWords, RVec3Arg inValue)
		{
			for (int i = 0; i < 3; ++i)
			{
				Real value = inValue[i];
				uint32 words[sizeof(Real) / 4];
				memcpy(words, &value, sizeof(Real));
				ioWords.insert(ioWords.end(), words, words + sizeof(Real) / 4);
			}
		}

		void			Contact(uint32 inKind, const CharacterVirtual *inCharacter, const CharacterContact &c) const
		{
			Words o = { c.mBodyB.GetIndexAndSequenceNumber(), c.mCharacterIDB.GetValue(), c.mSubShapeIDB.GetValue() };
			PushR(o, c.mPosition);
			Push(o, c.mLinearVelocity);
			Push(o, c.mContactNormal);
			Push(o, c.mSurfaceNormal);
			Push(o, c.mDistance);
			Push(o, c.mFraction);
			o.insert(o.end(), { uint32(c.mMotionTypeB), uint32(c.mIsSensorB), uint32(c.mIsBackFacingContact), uint32(c.mUserData) });
			Add(inKind, inCharacter, o);
		}

		bool			Validate(uint32 inKind, const CharacterVirtual *inCharacter, const CharacterContact &inContact) const
		{
			Contact(inKind, inCharacter, inContact);
			return !(Has(2) && inContact.mUserData % 5 == 3);
		}

		void			Added(uint32 inKind, const CharacterVirtual *inCharacter, const CharacterContact &inContact, CharacterContactSettings &ioSettings) const
		{
			if (Has(4))
			{
				ioSettings.mCanPushCharacter = inContact.mUserData % 2 == 0;
				ioSettings.mCanReceiveImpulses = inContact.mUserData % 3 != 0;
			}
			Contact(inKind, inCharacter, inContact);
		}

		void			Solve(uint32 inKind, const CharacterVirtual *inCharacter, uint32 inOther, const SubShapeID &inSubShapeID, RVec3Arg inPosition, Vec3Arg inNormal, Vec3Arg inContactVelocity, Vec3Arg inVelocity, Vec3 &ioNewVelocity) const
		{
			if (Has(8) && inVelocity.IsNearZero(1.0f) && inContactVelocity.IsNearZero() && !inCharacter->IsSlopeTooSteep(inNormal))
				ioNewVelocity = Vec3::sZero();
			Words o = { inOther, inSubShapeID.GetValue() };
			PushR(o, inPosition);
			Push(o, inNormal);
			Push(o, inContactVelocity);
			Push(o, inVelocity);
			Push(o, ioNewVelocity);
			Add(inKind, inCharacter, o);
		}

		bool			Has(uint32 inBit) const													{ return (mBits & inBit) != 0; }

		void			OnAdjustBodyVelocity(const CharacterVirtual *inCharacter, const Body &inBody2, Vec3 &ioLinearVelocity, Vec3 &ioAngularVelocity) override
		{
			if (Has(1) && inBody2.GetUserData() % 2 == 0)
				ioLinearVelocity += Vec3::sAxisZ();
			Words o = { inBody2.GetID().GetIndexAndSequenceNumber() };
			Push(o, ioLinearVelocity);
			Push(o, ioAngularVelocity);
			Add(1, inCharacter, o);
		}

		bool			OnContactValidate(const CharacterVirtual *inCharacter, const CharacterContact &inContact) override				{ return Validate(2, inCharacter, inContact); }
		bool			OnCharacterContactValidate(const CharacterVirtual *inCharacter, const CharacterContact &inContact) override	{ return Validate(3, inCharacter, inContact); }
		void			OnContactAdded(const CharacterVirtual *inCharacter, const CharacterContact &inContact, CharacterContactSettings &ioSettings) override				{ Added(4, inCharacter, inContact, ioSettings); }
		void			OnContactPersisted(const CharacterVirtual *inCharacter, const CharacterContact &inContact, CharacterContactSettings &ioSettings) override			{ Added(5, inCharacter, inContact, ioSettings); }
		void			OnContactRemoved(const CharacterVirtual *inCharacter, const BodyID &inBodyID2, const SubShapeID &inSubShapeID2) override							{ Add(6, inCharacter, { inBodyID2.GetIndexAndSequenceNumber(), inSubShapeID2.GetValue() }); }
		void			OnCharacterContactAdded(const CharacterVirtual *inCharacter, const CharacterContact &inContact, CharacterContactSettings &ioSettings) override		{ Added(7, inCharacter, inContact, ioSettings); }
		void			OnCharacterContactPersisted(const CharacterVirtual *inCharacter, const CharacterContact &inContact, CharacterContactSettings &ioSettings) override	{ Added(8, inCharacter, inContact, ioSettings); }
		void			OnCharacterContactRemoved(const CharacterVirtual *inCharacter, const CharacterID &inOtherCharacterID, const SubShapeID &inSubShapeID2) override		{ Add(9, inCharacter, { inOtherCharacterID.GetValue(), inSubShapeID2.GetValue() }); }

		void			OnContactSolve(const CharacterVirtual *inCharacter, const BodyID &inBodyID2, const SubShapeID &inSubShapeID2, RVec3Arg inContactPosition, Vec3Arg inContactNormal, Vec3Arg inContactVelocity, const PhysicsMaterial *, Vec3Arg inCharacterVelocity, Vec3 &ioNewCharacterVelocity) override
		{
			Solve(10, inCharacter, inBodyID2.GetIndexAndSequenceNumber(), inSubShapeID2, inContactPosition, inContactNormal, inContactVelocity, inCharacterVelocity, ioNewCharacterVelocity);
		}

		void			OnCharacterContactSolve(const CharacterVirtual *inCharacter, const CharacterVirtual *inOtherCharacter, const SubShapeID &inSubShapeID2, RVec3Arg inContactPosition, Vec3Arg inContactNormal, Vec3Arg inContactVelocity, const PhysicsMaterial *, Vec3Arg inCharacterVelocity, Vec3 &ioNewCharacterVelocity) override
		{
			Solve(11, inCharacter, inOtherCharacter->GetID().GetValue(), inSubShapeID2, inContactPosition, inContactNormal, inContactVelocity, inCharacterVelocity, ioNewCharacterVelocity);
		}

		Words *			mLog = nullptr;
		uint32			mBits = 0;
	};

	struct Character
	{
		Listener		mListener;
		CharacterVirtual::ExtendedUpdateSettings mSettings;
		Vec3			mVelocity = Vec3::sZero();
		float			mJump = 0.0f;
		StateRecorderImpl mState;
		Ref<CharacterVirtual> mCharacter;
	};

	void				Add(PhysicsSystem &inSystem, std::istringstream &ioLine)
	{
		CharacterVirtualSettings settings;
		settings.mID = CharacterID(SceneFile::Get<uint32>(ioLine));
		RVec3 position = SceneFile::GetRVec3(ioLine);
		ShapeRefC shape = SceneFile::GetShape(ioLine);
		settings.mShape = shape;
		Quat rotation = Quat::sIdentity();
		bool alone = false;
		for (std::string word; ioLine >> word;)
			if (word == "rotation")
				rotation = SceneFile::GetQuat(ioLine);
			else if (word == "up")
				settings.mUp = SceneFile::GetVec3(ioLine);
			else if (word == "shape_offset")
				settings.mShapeOffset = SceneFile::GetVec3(ioLine);
			else if (word == "padding")
				settings.mCharacterPadding = SceneFile::Get<float>(ioLine);
			else if (word == "mass")
				settings.mMass = SceneFile::Get<float>(ioLine);
			else if (word == "strength")
				settings.mMaxStrength = SceneFile::Get<float>(ioLine);
			else if (word == "inner")
			{
				settings.mInnerBodyShape = shape;
				settings.mInnerBodyLayer = Layers::MOVING;
			}
			else if (word == "max_hits")
				settings.mMaxNumHits = SceneFile::Get<uint>(ioLine);
			else if (word == "hit_reduction")
				settings.mHitReductionCosMaxAngle = SceneFile::Get<float>(ioLine);
			else if (word == "recovery")
				settings.mPenetrationRecoverySpeed = SceneFile::Get<float>(ioLine);
			else if (word == "max_slope")
				settings.mMaxSlopeAngle = SceneFile::Get<float>(ioLine);
			else if (word == "volume")
				settings.mSupportingVolume = Plane(settings.mUp, SceneFile::Get<float>(ioLine));
			else if (word == "ignore_back_faces")
				settings.mBackFaceMode = EBackFaceMode::IgnoreBackFaces;
			else if (word == "edge_removal")
				settings.mEnhancedInternalEdgeRemoval = true;
			else if (word == "predictive")
				settings.mPredictiveContactDistance = SceneFile::Get<float>(ioLine);
			else if (word == "tolerance")
				settings.mCollisionTolerance = SceneFile::Get<float>(ioLine);
			else if (word == "min_time")
				settings.mMinTimeRemaining = SceneFile::Get<float>(ioLine);
			else if (word == "iterations")
			{
				settings.mMaxCollisionIterations = SceneFile::Get<uint>(ioLine);
				settings.mMaxConstraintIterations = SceneFile::Get<uint>(ioLine);
			}
			else if (word == "alone")
				alone = true;
			else
				SceneFile::Fail(ioLine);

		unique_ptr<Character> c = make_unique<Character>();
		c->mCharacter = new CharacterVirtual(&settings, position, rotation, 1000 + uint64(settings.mID.GetValue()), &inSystem);
		c->mListener.mLog = &mLog;
		c->mCharacter->SetListener(&c->mListener);
		if (!alone)
		{
			mOthers.Add(c->mCharacter);
			c->mCharacter->SetCharacterVsCharacterCollision(&mOthers);
		}
		mCharacters.push_back(std::move(c));
	}

	mutable Words		mLog;
	CharacterVsCharacterCollisionSimple mOthers;
	std::vector<unique_ptr<Character>> mCharacters;												///< Null after cv_remove
	TempAllocatorMalloc	mTempAllocator;
	float				mDeltaTime = 0.0f;
};
