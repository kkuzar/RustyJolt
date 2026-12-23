// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#pragma once

#include "PathScene.h"
#include <Jolt/Core/Factory.h>
#include <Jolt/ObjectStream/ObjectStreamIn.h>
#include <Jolt/ObjectStream/ObjectStreamOut.h>
#include <Jolt/Physics/Constraints/ConeConstraint.h>
#include <Jolt/Physics/Constraints/DistanceConstraint.h>
#include <Jolt/Physics/Constraints/GearConstraint.h>
#include <Jolt/Physics/Constraints/HingeConstraint.h>
#include <Jolt/Physics/Constraints/PathConstraint.h>
#include <Jolt/Physics/Constraints/PulleyConstraint.h>
#include <Jolt/Physics/Constraints/RackAndPinionConstraint.h>
#include <Jolt/Physics/Constraints/SixDOFConstraint.h>
#include <Jolt/Physics/Constraints/SliderConstraint.h>
#include <Jolt/Physics/Constraints/SwingTwistConstraint.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/Physics/StateRecorderImpl.h>
#include <algorithm>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

/// The commands of a scene for constraints, see README.md in oracle/scenes
class SceneConstraints
{
	using Line = std::istringstream;

public:
	/// Executes the rest of a line. False when it is another command.
	bool				Execute(PhysicsSystem &ioSystem, const std::vector<BodyID> &inBodies, const std::string &inCommand, Line &ioLine)
	{
		if (inCommand == "constraint")
		{
			std::string type = Get<std::string>(ioLine);
			BodyID ids[2];
			for (BodyID &id : ids)
			{
				std::string body = Get<std::string>(ioLine);
				if (body != "world")
				{
					Line number(body);
					id = GetItem(inBodies, number);
				}
			}
			Add(ioSystem, ids[0], ids[1], *ReadSettings(type, nullptr, ioLine));
		}
		else if (inCommand == "chain")
		{
			std::string type = Get<std::string>(ioLine);
			size_t first = Get<size_t>(ioLine), count = Get<size_t>(ioLine);
			std::string attributes;
			std::getline(ioLine, attributes);
			for (size_t i = first; i < first + count; ++i)
			{
				if (i + 1 >= inBodies.size())
					Fail(ioLine);
				BodyID id1 = inBodies[i], id2 = inBodies[i + 1];
				const BodyInterface &bodies = ioSystem.GetBodyInterface();
				RVec3 middle = (bodies.GetCenterOfMassPosition(id1) + bodies.GetCenterOfMassPosition(id2)) * 0.5f;
				Line line(attributes);
				Add(ioSystem, id1, id2, *ReadSettings(type, &middle, line));
			}
		}
		else if (inCommand == "gear_references")
		{
			Constraint *c = GetConstraint(ioLine), *a = GetConstraint(ioLine), *b = GetConstraint(ioLine);
			if (c->GetSubType() == EConstraintSubType::Gear)
				static_cast<GearConstraint *>(c)->SetConstraints(a, b);
			else if (c->GetSubType() == EConstraintSubType::RackAndPinion)
				static_cast<RackAndPinionConstraint *>(c)->SetConstraints(a, b);
			else
				Fail(ioLine);
		}
		else if (inCommand == "remove_constraint")
			ioSystem.RemoveConstraint(GetConstraint(ioLine));
		else if (inCommand == "save")
		{
			mSaved.Clear();
			ioSystem.SaveState(mSaved);
		}
		else if (inCommand == "restore")
		{
			mSaved.Rewind();
			if (!ioSystem.RestoreState(mSaved))
				Fail(ioLine);
		}
		else if (inCommand == "enable")
		{
			Constraint *c = GetConstraint(ioLine);
			c->SetEnabled(Get<int>(ioLine) != 0);
		}
		else if (inCommand == "motor")
			SetMotor(ioLine);
		else if (inCommand == "orientation")
		{
			Constraint *c = GetConstraint(ioLine);
			float x = Get<float>(ioLine), y = Get<float>(ioLine), z = Get<float>(ioLine), w = Get<float>(ioLine);
			if (c->GetSubType() == EConstraintSubType::SwingTwist)
				static_cast<SwingTwistConstraint *>(c)->SetTargetOrientationCS(Quat(x, y, z, w));
			else if (c->GetSubType() == EConstraintSubType::SixDOF)
				static_cast<SixDOFConstraint *>(c)->SetTargetOrientationCS(Quat(x, y, z, w));
			else
				Fail(ioLine);
		}
		else if (inCommand == "constraint_limits")
			SetLimits(ioLine);
		else if (inCommand == "friction")
			SetFriction(ioLine);
		else if (inCommand == "spring")
			SetSpring(ioLine);
		else
			return false;
		return true;
	}

private:
	template <class T>
	static T			Get(Line &ioLine)
	{
		T value;
		if (!(ioLine >> value))
			Fail(ioLine);
		return value;
	}

	[[noreturn]] static void Fail(const Line &inLine)
	{
		std::cerr << "Error in line: " << inLine.str() << std::endl;
		exit(1);
	}

	/// The item with the next number of the line
	template <class T>
	static T			GetItem(const std::vector<T> &inItems, Line &ioLine)
	{
		size_t index = Get<size_t>(ioLine);
		if (index >= inItems.size())
			Fail(ioLine);
		return inItems[index];
	}

	Constraint *		GetConstraint(Line &ioLine)									{ return GetItem(mConstraints, ioLine); }

	void				Add(PhysicsSystem &ioSystem, const BodyID &inID1, const BodyID &inID2, const TwoBodyConstraintSettings &inSettings)
	{
		mConstraints.push_back(ioSystem.GetBodyInterface().CreateConstraint(&inSettings, inID1, inID2));
		sClearPathPadding(*mConstraints.back());
		ioSystem.AddConstraint(mConstraints.back());
	}

	/// Reads settings from an ObjectStream file with only the attributes of the line; the others keep their defaults
	static Ref<TwoBodyConstraintSettings> ReadSettings(const std::string &inType, const RVec3 *inMiddle, Line &ioLine)
	{
		RefConst<PathConstraintPath> path;
		if (inType == "Path")
			path = sReadPath(ioLine);

		std::string name = inType + "ConstraintSettings";
		const RTTI *rtti = Factory::sInstance->Find(name.c_str());
		if (rtti == nullptr)
			Fail(ioLine);
		std::ostringstream text;
		{
			Ref<TwoBodyConstraintSettings> settings = static_cast<TwoBodyConstraintSettings *>(rtti->CreateObject());
			ObjectStreamOut::sWriteObject(text, ObjectStream::EStreamType::Text, *settings);
		}

		// The version, the attributes of the class, those of the classes in it, and the object
		std::string all = text.str(), types;
		all.erase(std::remove(all.begin(), all.end(), '\r'), all.end());
		size_t begin = all.find("\n\n") + 2, end = all.find("\n\n", begin);
		std::string own = all.substr(begin, end - begin) + "\n", others = all.substr(end, all.rfind("\nobject ") - end);
		int count = 0;
		std::ostringstream values;
		values << std::setprecision(std::numeric_limits<Real>::max_digits10);
		auto add = [&](const std::string &inName) {
			size_t start = own.find("\n  " + inName + " ");
			if (start == std::string::npos)
				Fail(ioLine);
			types += own.substr(start, own.find('\n', start + 1) - start);
			++count;
		};
		if (inMiddle != nullptr)
			for (const char *number : { "1", "2" })
			{
				add((own.find(" mPoint1 ") != std::string::npos? "mPoint" : "mPosition") + std::string(number));
				values << "\n" << inMiddle->GetX() << " " << inMiddle->GetY() << " " << inMiddle->GetZ();
			}
		for (std::string word; ioLine >> word;)
			if (word[0] == 'm')
			{
				add(word);
				values << "\n";
			}
			else
				values << word << " ";

		std::istringstream file("TOS 1.00\n\ndeclare " + name + " " + std::to_string(count) + types + others + "\n\nobject " + name + " 00000001" + values.str() + "\n");
		Ref<TwoBodyConstraintSettings> settings;
		if (!ObjectStreamIn::sReadObject(file, settings))
			Fail(ioLine);
		if (path != nullptr)
			static_cast<PathConstraintSettings *>(settings.GetPtr())->mPath = path;
		return settings;
	}

	static Vec3			Changed(Vec3 inV, int inComponent, float inValue)			{ inV.SetComponent(inComponent, inValue); return inV; }

	void				SetMotor(Line &ioLine)
	{
		Constraint *constraint = GetConstraint(ioLine);
		int axis = Get<int>(ioLine);
		EMotorState state = EMotorState(Get<int>(ioLine));
		float velocity = Get<float>(ioLine), position = Get<float>(ioLine);
		static const Vec3 cAxes[] = { Vec3::sAxisX(), Vec3::sAxisY(), Vec3::sAxisZ() };
		Quat rotation = Quat::sRotation(cAxes[axis % 3], position);
		switch (constraint->GetSubType())
		{
		case EConstraintSubType::Hinge:
			{
				HingeConstraint *c = static_cast<HingeConstraint *>(constraint);
				c->SetMotorState(state);
				c->SetTargetAngularVelocity(velocity);
				c->SetTargetAngle(position);
				break;
			}

		case EConstraintSubType::Slider:
			{
				SliderConstraint *c = static_cast<SliderConstraint *>(constraint);
				c->SetMotorState(state);
				c->SetTargetVelocity(velocity);
				c->SetTargetPosition(position);
				break;
			}

		case EConstraintSubType::Path:
			{
				PathConstraint *c = static_cast<PathConstraint *>(constraint);
				c->SetPositionMotorState(state);
				c->SetTargetVelocity(velocity);
				c->SetTargetPathFraction(position);
				break;
			}

		case EConstraintSubType::SwingTwist:
			{
				SwingTwistConstraint *c = static_cast<SwingTwistConstraint *>(constraint);
				if (axis == 0)
					c->SetTwistMotorState(state);
				else
					c->SetSwingMotorState(state);
				c->SetTargetAngularVelocityCS(Changed(c->GetTargetAngularVelocityCS(), axis, velocity));
				c->SetTargetOrientationCS(rotation);
				break;
			}

		case EConstraintSubType::SixDOF:
			{
				SixDOFConstraint *c = static_cast<SixDOFConstraint *>(constraint);
				c->SetMotorState(SixDOFConstraint::EAxis(axis), state);
				if (axis < 3)
				{
					c->SetTargetVelocityCS(Changed(c->GetTargetVelocityCS(), axis, velocity));
					c->SetTargetPositionCS(Changed(c->GetTargetPositionCS(), axis, position));
				}
				else
				{
					c->SetTargetAngularVelocityCS(Changed(c->GetTargetAngularVelocityCS(), axis - 3, velocity));
					c->SetTargetOrientationCS(rotation);
				}
				break;
			}

		default:
			Fail(ioLine);
		}
	}

	void				SetLimits(Line &ioLine)
	{
		Constraint *constraint = GetConstraint(ioLine);
		int axis = Get<int>(ioLine);
		float min = Get<float>(ioLine), max = Get<float>(ioLine);
		switch (constraint->GetSubType())
		{
		case EConstraintSubType::Distance:	static_cast<DistanceConstraint *>(constraint)->SetDistance(min, max); break;
		case EConstraintSubType::Pulley:	static_cast<PulleyConstraint *>(constraint)->SetLength(min, max); break;
		case EConstraintSubType::Cone:		static_cast<ConeConstraint *>(constraint)->SetHalfConeAngle(max); break;
		case EConstraintSubType::Hinge:		static_cast<HingeConstraint *>(constraint)->SetLimits(min, max); break;
		case EConstraintSubType::Slider:	static_cast<SliderConstraint *>(constraint)->SetLimits(min, max); break;

		case EConstraintSubType::SwingTwist:
			{
				SwingTwistConstraint *c = static_cast<SwingTwistConstraint *>(constraint);
				if (axis == 0)
				{
					c->SetTwistMinAngle(min);
					c->SetTwistMaxAngle(max);
				}
				else if (axis == 1)
					c->SetNormalHalfConeAngle(max);
				else
					c->SetPlaneHalfConeAngle(max);
				break;
			}

		case EConstraintSubType::SixDOF:
			{
				SixDOFConstraint *c = static_cast<SixDOFConstraint *>(constraint);
				if (axis < 3)
					c->SetTranslationLimits(Changed(c->GetTranslationLimitsMin(), axis, min), Changed(c->GetTranslationLimitsMax(), axis, max));
				else
					c->SetRotationLimits(Changed(c->GetRotationLimitsMin(), axis - 3, min), Changed(c->GetRotationLimitsMax(), axis - 3, max));
				break;
			}

		default:
			Fail(ioLine);
		}
	}

	void				SetFriction(Line &ioLine)
	{
		Constraint *constraint = GetConstraint(ioLine);
		int axis = Get<int>(ioLine);
		float friction = Get<float>(ioLine);
		switch (constraint->GetSubType())
		{
		case EConstraintSubType::Hinge:		static_cast<HingeConstraint *>(constraint)->SetMaxFrictionTorque(friction); break;
		case EConstraintSubType::Slider:	static_cast<SliderConstraint *>(constraint)->SetMaxFrictionForce(friction); break;
		case EConstraintSubType::SwingTwist: static_cast<SwingTwistConstraint *>(constraint)->SetMaxFrictionTorque(friction); break;
		case EConstraintSubType::SixDOF:	static_cast<SixDOFConstraint *>(constraint)->SetMaxFriction(SixDOFConstraint::EAxis(axis), friction); break;
		case EConstraintSubType::Path:		static_cast<PathConstraint *>(constraint)->SetMaxFrictionForce(friction); break;
		default:							Fail(ioLine);
		}
	}

	void				SetSpring(Line &ioLine)
	{
		Constraint *constraint = GetConstraint(ioLine);
		int axis = Get<int>(ioLine);
		ESpringMode mode = ESpringMode(Get<int>(ioLine));
		float frequency = Get<float>(ioLine), damping = Get<float>(ioLine);
		SpringSettings spring(mode, frequency, damping);
		switch (constraint->GetSubType())
		{
		case EConstraintSubType::Distance:	static_cast<DistanceConstraint *>(constraint)->SetLimitsSpringSettings(spring); break;
		case EConstraintSubType::Hinge:		static_cast<HingeConstraint *>(constraint)->SetLimitsSpringSettings(spring); break;
		case EConstraintSubType::Slider:	static_cast<SliderConstraint *>(constraint)->SetLimitsSpringSettings(spring); break;
		case EConstraintSubType::SixDOF:	static_cast<SixDOFConstraint *>(constraint)->SetLimitsSpringSettings(SixDOFConstraint::EAxis(axis), spring); break;
		default:							Fail(ioLine);
		}
	}

	std::vector<Ref<Constraint>> mConstraints;										///< In order of creation
	StateRecorderImpl	mSaved;
};
