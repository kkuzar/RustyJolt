// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

// Runs one sample of C++ without a window and records what it does. See README.md

#include <Tests/Test.h>
#include <Layers.h>
#include <Application/DebugUI.h>
#include <Input/Keyboard.h>
#include <Utils/AssetStream.h>
#include <Utils/Log.h>
#include <Jolt/RegisterTypes.h>
#include <Jolt/Core/Factory.h>
#include <Jolt/Core/JobSystemThreadPool.h>
#include <Jolt/Core/StreamWrapper.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Compute/CPU/ComputeSystemCPU.h>
#include <Jolt/Physics/Hair/Hair.h>
#include <Jolt/Physics/Hair/HairShaders.h>
#include <Jolt/Shaders/HairWrapper.h>
#include <Jolt/Physics/PhysicsScene.h>
#include <Jolt/Physics/StateRecorderImpl.h>
#include <Jolt/Physics/Vehicle/VehicleConstraint.h>
#define final
#include <Jolt/Renderer/DebugRendererRecorder.h>
#undef final
#define private public
#include <Jolt/Physics/Constraints/PathConstraint.h>
#include <Tests/Hair/HairTest.h>
#include <Tests/Hair/HairCollisionTest.h>
#include <Tests/Hair/HairGravityPreloadTest.h>
#undef private
#include <sys/mman.h>
#include <sys/wait.h>
#include <unistd.h>

#define SAMPLE(Name) JPH_DECLARE_RTTI_FOR_FACTORY(JPH_NO_EXPORT, Name)
#include <Registry.inc>
#undef SAMPLE

static constexpr int cNumFrames = 600;
/// So many frames share one hash of the picture
static constexpr int cPictureFrames = 10;
static constexpr float cDeltaTime = 1.0f / 60.0f;

// What the samples need of the test framework

void FatalError(const char *inFormat, ...)
{
	va_list list;
	va_start(list, inFormat);
	vfprintf(stderr, inFormat, list);
	fprintf(stderr, "\n");
	_exit(1);
}

void Alert(const char *inFormat, ...) { }

/// The grooms of HairTest are the test files in the current folder, never the models in the assets, see TestGroom
static String sAssetPath(const String &inFileName)
{
	bool is_groom = inFileName.size() > 5 && inFileName.compare(inFileName.size() - 5, 5, ".hair") == 0;
	return is_groom? inFileName : AssetStream::sGetAssetsBasePath() + inFileName;
}

AssetStream::AssetStream(const char *inFileName, std::ios_base::openmode inOpenMode) :
	mStream(sAssetPath(inFileName).c_str(), inOpenMode)
{
	if (!mStream.is_open())
		FatalError("Cannot open asset %s", inFileName);
}

String AssetStream::sGetAssetsBasePath() { return REPOSITORY "third_party/JoltPhysics/Assets/"; }
bool AssetStream::sExists(const String &inFileName) { return std::filesystem::exists(sAssetPath(inFileName).c_str()); }

/// A small groom for HairTest, `test_groom` of `hair/groom_file.rs` makes the same bytes
static std::string TestGroom(int inGroom)
{
	static const int cRoots[8][3] = { { -22, -27, 37 }, { -1, -20, 53 }, { 17, -13, 48 }, { -40, -4, 41 }, { -19, 4, 59 }, { 23, 13, 39 }, { -24, 19, 52 }, { -22, 26, 37 } };
	static const int cWave[4] = { 0, 1, 0, -1 };
	constexpr int cNumStrands = 40;
	auto segments = [inGroom](int inStrand) { return inGroom == 0? 5 + inStrand % 4 : inGroom == 1? 12 : 4 + inStrand % 3; };
	uint32 num_points = 0;
	for (int strand = 0; strand < cNumStrands; ++strand)
		num_points += segments(strand) + 1;
	// Curly has the same number of segments for all strands, in the header
	uint32 features = inGroom == 1? 2 : 3;
	std::string data = "HAIR";
	auto append = [&data](const auto &inValue) { data.append(reinterpret_cast<const char *>(&inValue), sizeof(inValue)); };
	for (uint32 value : { uint32(cNumStrands), num_points, features, uint32(segments(0)) })
		append(value);
	data.resize(128, 0);
	if (features & 1)
		for (int strand = 0; strand < cNumStrands; ++strand)
			append(uint16(segments(strand)));
	for (int strand = 0; strand < cNumStrands; ++strand)
	{
		const int *root = cRoots[strand % 8];
		int ring = strand / 8;
		int x = root[0] + ring, y = root[1] - ring, z = root[2];
		int sign_x = x >= -8? 1 : -1, sign_y = y >= 0? 1 : -1;
		for (int point = 0; point <= segments(strand); ++point)
		{
			auto wave = [point, inGroom](int inPhase) { return cWave[(point + inPhase) % 4] * inGroom * 2; };
			append(float(x + sign_x * 3 * point + wave(0)));
			append(float(y + sign_y * 2 * point + wave(1)));
			append(float(z - 6 * point));
		}
	}
	return data;
}

static void WriteTestGrooms()
{
	const char *names[] = { "wStraight.hair", "wCurly.hair", "wWavy.hair" };
	for (int i = 0; i < 3; ++i)
	{
		std::ofstream file(names[i], std::ios::binary);
		std::string data = TestGroom(i);
		file.write(data.data(), std::streamsize(data.size()));
		file.close();
		if (file.fail())
			FatalError("Cannot write %s", names[i]);
	}
}

// Nobody opens the menus
UIElement *DebugUI::CreateMenu() { return nullptr; }
UIStaticText *DebugUI::CreateStaticText(UIElement *, const string_view &) { return nullptr; }
UITextButton *DebugUI::CreateTextButton(UIElement *, const string_view &, UITextButton::ClickAction) { return nullptr; }
UICheckBox *DebugUI::CreateCheckBox(UIElement *, const string_view &, bool, UICheckBox::ClickAction) { return nullptr; }
UISlider *DebugUI::CreateSlider(UIElement *, const string_view &, float, float, float, float, UISlider::ValueChangedAction) { return nullptr; }
UIComboBox *DebugUI::CreateComboBox(UIElement *, const string_view &, const Array<String> &, int, UIComboBox::ItemChangedAction) { return nullptr; }
void DebugUI::ShowMenu(UIElement *) { }
void UIElement::SetDisabled(bool) { }

/// Plays keys.txt
class KeyScript : public Keyboard
{
public:
	KeyScript()
	{
		static const std::pair<const char *, EKey> cNames[] = { { "Up", EKey::Up }, { "Down", EKey::Down }, { "Left", EKey::Left }, { "Right", EKey::Right }, { "RControl", EKey::RControl }, { "RShift", EKey::RShift }, { "Z", EKey::Z }, { "X", EKey::X }, { "C", EKey::C }, { "Return", EKey::Return } };
		std::ifstream file(REPOSITORY "oracle/samples/keys.txt");
		std::string line;
		while (std::getline(file, line))
		{
			if (line.empty() || line[0] == '#')
				continue;
			std::istringstream words(line);
			Entry entry { };
			std::string name;
			words >> entry.mFirst >> entry.mLast >> name;
			auto known = std::find_if(std::begin(cNames), std::end(cNames), [&name](const auto &inName) { return name == inName.first; });
			if (!words || known == std::end(cNames))
				FatalError("Bad line in keys.txt: %s", line.c_str());
			entry.mKey = known->second;
			mEntries.push_back(entry);
		}
		if (mEntries.empty())
			FatalError("Cannot read keys.txt");
	}

	virtual bool		Initialize(ApplicationWindow *) override	{ return true; }
	virtual void		Shutdown() override							{ }
	virtual void		Poll() override								{ }
	virtual EKey		GetFirstKey() override						{ return EKey::Invalid; }
	virtual EKey		GetNextKey() override						{ return EKey::Invalid; }
	virtual bool		IsKeyPressed(EKey inKey) const override
	{
		for (const Entry &entry : mEntries)
			if (entry.mKey == inKey && mFrame >= entry.mFirst && mFrame <= entry.mLast)
				return true;
		return false;
	}

	int					mFrame = 0;

private:
	struct Entry
	{
		int				mFirst;
		int				mLast;
		EKey			mKey;
	};

	std::vector<Entry>	mEntries;
};

/// All new memory gets this byte: memory that C++ does not set must not reach a golden file
static int sFill = 0;

static void InstallFillAllocator(int inFill)
{
	sFill = inFill;
	Allocate = [](size_t inSize) { void *p = malloc(inSize); memset(p, sFill, inSize); return p; };
	Reallocate = [](void *inBlock, size_t inOldSize, size_t inNewSize) {
		void *p = realloc(inBlock, inNewSize);
		if (inNewSize > inOldSize)
			memset(static_cast<char *>(p) + inOldSize, sFill, inNewSize - inOldSize);
		return p;
	};
	Free = [](void *inBlock) { free(inBlock); };
	AlignedAllocate = [](size_t inSize, size_t inAlignment) {
		void *p = nullptr;
		if (posix_memalign(&p, inAlignment < sizeof(void *)? sizeof(void *) : inAlignment, inSize) != 0)
			abort();
		memset(p, sFill, inSize);
		return p;
	};
	AlignedFree = [](void *inBlock) { free(inBlock); };
}

/// The saved contact of a wheel that never had one, see SceneVehicle.h
struct WheelAccess : Wheel
{
	static void			sZero(Wheel &ioWheel)
	{
		ioWheel.*&WheelAccess::mContactPosition = RVec3::sZero();
		ioWheel.*&WheelAccess::mContactNormal = Vec3::sZero();
		ioWheel.*&WheelAccess::mContactLateral = Vec3::sZero();
	}
};

/// Gives zero to the fields that C++ saves or draws before it sets them
static void ZeroUnsetFields(const PhysicsSystem &inSystem)
{
	for (Constraint *constraint : inSystem.GetConstraints())
		if (constraint->GetSubType() == EConstraintSubType::Vehicle)
		{
			for (Wheel *wheel : static_cast<VehicleConstraint *>(constraint)->GetWheels())
				WheelAccess::sZero(*wheel);
		}
		else if (constraint->GetSubType() == EConstraintSubType::Path)
		{
			// DrawConstraint before the first step
			PathConstraint *path = static_cast<PathConstraint *>(constraint);
			path->mR1 = path->mR2 = path->mPathTangent = path->mPathNormal = path->mPathBinormal = Vec3::sZero();

			// SaveState writes the motor settings as they are in memory, so with the 3 bytes after the 1 byte mode
			SpringSettings &spring = path->mPositionMotorSettings.mSpringSettings;
			static_assert(sizeof(spring.mMode) == 1 && offsetof(SpringSettings, mFrequency) == 4);
			memset(reinterpret_cast<uint8 *>(&spring) + 1, 0, 3);
		}
}

/// Hash of the recorded drawing, and the bytes when there is a file
class DrawStream : public StreamOut
{
public:
	virtual void		WriteBytes(const void *inData, size_t inNumBytes) override
	{
		mHash = HashBytes(inData, uint(inNumBytes), mHash);
		if (mFile.is_open())
			mFile.write(static_cast<const char *>(inData), std::streamsize(inNumBytes));
	}
	virtual bool		IsFailed() const override					{ return mFile.fail(); }

	uint64				mHash = HashBytes(nullptr, 0);
	std::ofstream		mFile;
};

/// Without the sign of zeros in the bounds of a mesh: for -0 and 0, Vec3::sMin of NEON gives -0, that of SSE the second value
class Recorder : public DebugRendererRecorder
{
public:
	using DebugRendererRecorder::DebugRendererRecorder;

	virtual void		DrawGeometry(RMat44Arg inModelMatrix, const AABox &inWorldSpaceBounds, float inLODScaleSq, ColorArg inModelColor, const GeometryRef &inGeometry, ECullMode inCullMode, ECastShadow inCastShadow, EDrawMode inDrawMode) override
	{
		{
			lock_guard lock(mBoundsMutex);
			inGeometry->mBounds.mMin += Vec3::sZero();
			inGeometry->mBounds.mMax += Vec3::sZero();
		}
		DebugRendererRecorder::DrawGeometry(inModelMatrix, inWorldSpaceBounds, inLODScaleSq, inModelColor, inGeometry, inCullMode, inCastShadow, inDrawMode);
	}

private:
	Mutex				mBoundsMutex;
};

/// What a run looks like. The state is the same for all values
struct RunSettings
{
	const char *		mName;
	int					mNumFrames = cNumFrames;
	int					mNumThreads = 1;
	int					mFill = 0;
	/// Draw the bodies and constraints too, not only what the sample draws itself
	bool				mDrawWorld = false;
	const char *		mStatePath = nullptr;
	const char *		mDrawPath = nullptr;
	/// Write snapshot.bin at the end
	bool				mSnapshot = false;
};

/// The strands of a hair sample, because the state of the world says little about them. `Simulation::record` in Rust
static void HairState(const Test &inTest, StateRecorder &inStream)
{
	Hair *hair = nullptr;
	const char *name = inTest.GetRTTI()->GetName();
	if (strcmp(name, "HairTest") == 0)
		hair = static_cast<const HairTest &>(inTest).mHair;
	else if (strcmp(name, "HairCollisionTest") == 0)
		hair = static_cast<const HairCollisionTest &>(inTest).mHair;
	else if (strcmp(name, "HairGravityPreloadTest") == 0)
		hair = static_cast<const HairGravityPreloadTest &>(inTest).mHair;
	if (hair == nullptr)
		return;

	const HairSettings &settings = *hair->GetHairSettings();
	size_t num_vertices = settings.mSimVertices.size();
	hair->LockReadBackBuffers();
	inStream.WriteBytes(hair->GetPositions(), num_vertices * sizeof(Float3));
	inStream.WriteBytes(hair->GetRotations(), num_vertices * sizeof(Quat));
	for (size_t i = 0; i < num_vertices; ++i)
	{
		inStream.WriteBytes(&hair->GetVelocities()[int(i)], sizeof(Float3));
		inStream.WriteBytes(&hair->GetAngularVelocities()[int(i)], sizeof(Float3));
	}
	inStream.WriteBytes(hair->GetRenderPositions(), settings.mRenderVertices.size() * sizeof(Float3));
	inStream.WriteBytes(hair->GetScalpVertices(), settings.mScalpVertices.size() * sizeof(Float3));
	// Without a grid its buffer is never written, and it has no defined content
	bool needs_grid = false;
	for (const HairSettings::Material &material : settings.mMaterials)
		needs_grid |= material.NeedsGrid();
	if (needs_grid)
		inStream.WriteBytes(hair->GetGridVelocityAndDensity(), settings.mNeutralDensity.size() * sizeof(Float4));
	hair->UnlockReadBackBuffers();
}

/// The same bytes as a step of `jolt-oracle trace` without callbacks, then what the sample itself saves
static std::string GetState(const Test &inTest, const PhysicsSystem &inSystem, EPhysicsUpdateError inError)
{
	BodyIDVector ids;
	inSystem.GetBodies(ids);
	uint32 num_bodies = 0;
	StateRecorderImpl bodies;
	for (BodyID id : ids)
	{
		const Body &body = *inSystem.GetBodyLockInterfaceNoLock().TryGetBody(id);
		if (body.IsInBroadPhase())
		{
			++num_bodies;
			bodies.Write(id.GetIndexAndSequenceNumber());
			bodies.Write(uint32(body.GetMotionPropertiesUnchecked() != nullptr));
			bodies.Write(body.GetWorldSpaceBounds().mMin);
			bodies.Write(body.GetWorldSpaceBounds().mMax);
		}
	}
	StateRecorderImpl recorder;
	recorder.Write(uint32(inError));
	recorder.Write(num_bodies);
	std::string body_data = bodies.GetData();
	recorder.WriteBytes(body_data.data(), body_data.size());
	recorder.Write(uint32(0)); // No callbacks
	recorder.Write(HashBytes(nullptr, 0)); // No state of a scene
	inSystem.SaveState(recorder);
	inTest.SaveInputState(recorder);
	inTest.SaveState(recorder);
	HairState(inTest, recorder);
	return recorder.GetData();
}

static void sWrite(std::ofstream &ioFile, uint32 inValue)
{
	ioFile.write(reinterpret_cast<const char *>(&inValue), 4);
}

/// Hashes of all frames
struct Record
{
	uint64				mState[cNumFrames];
	uint64				mDraw[cNumFrames];
};

/// The frame of SamplesApp. Runs once per process, because the samples have static variables
static void Run(const RunSettings &inSettings, Record &outRecord)
{
	InstallFillAllocator(inSettings.mFill);
	Factory::sInstance = new Factory;
	RegisterTypes();
	const RTTI *rtti = nullptr;
#define SAMPLE(Name) if (strcmp(inSettings.mName, #Name) == 0) rtti = JPH_RTTI(Name);
#include <Registry.inc>
#undef SAMPLE
	if (rtti == nullptr)
		FatalError("Unknown sample %s", inSettings.mName);

	// As SamplesApp::StartTest
	BPLayerInterfaceImpl broad_phase_layers;
	ObjectVsBroadPhaseLayerFilterImpl object_vs_broad_phase;
	ObjectLayerPairFilterImpl object_vs_object;
	TempAllocatorImpl temp_allocator(32 * 1024 * 1024);
	JobSystemThreadPool jobs(cMaxPhysicsJobs, cMaxPhysicsBarriers, inSettings.mNumThreads - 1);
	DrawStream stream;
	if (inSettings.mDrawPath != nullptr)
		stream.mFile.open(inSettings.mDrawPath, std::ios::binary);
	Recorder renderer(stream);
	// The application gives the samples of the menu "Hair" the CPU backend, as here
	Ref<ComputeSystem> compute_system = CreateComputeSystemCPU().Get();
	HairRegisterShaders(static_cast<ComputeSystemCPU *>(compute_system.GetPtr()));
	ComputeQueueResult compute_queue = compute_system->CreateComputeQueue();
	PhysicsSystem *system = new PhysicsSystem;
	system->Init(10240, 0, 65536, 20480, broad_phase_layers, object_vs_broad_phase, object_vs_object);
	Test *test = static_cast<Test *>(rtti->CreateObject());
	test->SetPhysicsSystem(system);
	test->SetJobSystem(&jobs);
	test->SetDebugRenderer(&renderer);
	test->SetTempAllocator(&temp_allocator);
	test->SetComputeSystem(compute_system, compute_queue.Get());
	system->SetContactListener(test->GetContactListener());
	test->Initialize();
	system->OptimizeBroadPhase();
	ZeroUnsetFields(*system);

	CameraState local;
	local.mPos = test->GetWorldScale() * RVec3(30, 10, 30);
	local.mForward = -Vec3(local.mPos).Normalized();
	test->GetInitialCamera(local);
	float heading = ATan2(local.mForward.GetZ(), local.mForward.GetX());
	float pitch = ATan2(local.mForward.GetY(), Vec3(local.mForward.GetX(), 0, local.mForward.GetZ()).Length());

	std::ofstream state_file;
	if (inSettings.mStatePath != nullptr)
	{
		state_file.open(inSettings.mStatePath, std::ios::binary);
		state_file.write("JGT2", 4);
		sWrite(state_file, sizeof(Real));
	}
	KeyScript keys;
	for (int frame = 0; frame < inSettings.mNumFrames; ++frame)
	{
		if (test->NeedsRestart())
			FatalError("%s wants to start again", inSettings.mName);

		RMat44 pivot = test->GetCameraPivot(heading, pitch);
		CameraState camera = local;
		camera.mPos = pivot * local.mPos;
		camera.mForward = pivot.Multiply3x3(local.mForward);
		camera.mUp = pivot.Multiply3x3(local.mUp);

		keys.mFrame = frame;
		Test::ProcessInputParams input;
		input.mDeltaTime = cDeltaTime;
		input.mKeyboard = &keys;
		input.mCameraState = camera;
		test->ProcessInput(input);

		if (inSettings.mDrawWorld)
		{
			system->DrawBodies(BodyManager::DrawSettings(), &renderer);
			system->DrawConstraints(&renderer);
			system->DrawConstraintLimits(&renderer);
		}
		test->DrawBodyLabels();

		SkeletonPose::DrawSettings pose_settings;
		Test::PreUpdateParams pre_update;
		pre_update.mDeltaTime = cDeltaTime;
		pre_update.mCameraState = camera;
		pre_update.mPoseDrawSettings = &pose_settings;
		test->PrePhysicsUpdate(pre_update);
		EPhysicsUpdateError error = system->Update(cDeltaTime, 1, &temp_allocator, &jobs);
		test->PostPhysicsUpdate(cDeltaTime);
		renderer.EndFrame();
		renderer.NextFrame();

		std::string state = GetState(*test, *system, error);
		if (state_file.is_open())
		{
			sWrite(state_file, uint32(state.size()));
			state_file.write(state.data(), std::streamsize(state.size()));
		}
		outRecord.mState[frame] = HashBytes(state.data(), uint(state.size()));
		outRecord.mDraw[frame] = stream.mHash;
		stream.mHash = HashBytes(nullptr, 0);
	}

	state_file.close();
	stream.mFile.close();
	if (state_file.fail() && inSettings.mStatePath != nullptr)
		FatalError("Cannot write %s", inSettings.mStatePath);
	if (stream.mFile.fail() && inSettings.mDrawPath != nullptr)
		FatalError("Cannot write %s", inSettings.mDrawPath);

	if (inSettings.mSnapshot)
	{
		Ref<PhysicsScene> scene = new PhysicsScene;
		scene->FromPhysicsSystem(system);
		std::ofstream file("snapshot.bin", std::ios::binary);
		StreamOutWrapper wrapper(file);
		scene->SaveBinaryState(wrapper, true, true);
		file.close();
		if (file.fail())
			FatalError("Cannot write snapshot.bin");
	}
}

/// Runs in a child process, so that each run starts with new static variables
static const Record &RunInChild(const RunSettings &inSettings)
{
	if (strcmp(inSettings.mName, "HairTest") == 0)
		WriteTestGrooms();
	void *memory = mmap(nullptr, sizeof(Record), PROT_READ | PROT_WRITE, MAP_SHARED | MAP_ANON, -1, 0);
	if (memory == MAP_FAILED)
		FatalError("No memory");
	Record &record = *static_cast<Record *>(memory);
	pid_t child = fork();
	if (child == 0)
	{
		Run(inSettings, record);
		_exit(0);
	}
	int status = 0;
	if (child < 0 || waitpid(child, &status, 0) != child || status != 0)
		FatalError("%s failed with status %d", inSettings.mName, status);
	return record;
}

static void CheckState(const char *inName, const char *inWhat, const Record &inFirst, const Record &inSecond)
{
	for (int frame = 0; frame < cNumFrames; ++frame)
		if (inFirst.mState[frame] != inSecond.mState[frame])
			FatalError("%s: the state of frame %d changes with %s", inName, frame, inWhat);
}

/// Writes the golden file. Each run has another fill byte, so that a golden file never depends on unset memory
static void WriteGolden(const char *inName, const std::string &inFolder)
{
	RunSettings settings;
	settings.mName = inName;
	settings.mFill = 0xcd;
	const Record &reference = RunInChild(settings);

	settings.mFill = 0x31;
	const Record &again = RunInChild(settings);
	CheckState(inName, "the content of new memory", reference, again);
	for (int frame = 0; frame < cNumFrames; ++frame)
		if (reference.mDraw[frame] != again.mDraw[frame])
			FatalError("%s: the drawing of frame %d changes with the content of new memory", inName, frame);

	// Several threads draw in any order, so only the state
	settings.mNumThreads = 4;
	CheckState(inName, "4 threads", reference, RunInChild(settings));

	settings.mNumThreads = 1;
	settings.mDrawWorld = true;
	const Record &world = RunInChild(settings);
	CheckState(inName, "drawing", reference, world);
	settings.mFill = 0xcd;
	const Record &world_again = RunInChild(settings);

	uint32 picture[cNumFrames / cPictureFrames];
	for (int i = 0; i < cNumFrames / cPictureFrames; ++i)
	{
		const uint64 *hashes = world.mDraw + i * cPictureFrames;
		if (memcmp(hashes, world_again.mDraw + i * cPictureFrames, cPictureFrames * sizeof(uint64)) != 0)
			FatalError("%s: the picture of frame %d or later changes with the content of new memory", inName, i * cPictureFrames);
		picture[i] = uint32(HashBytes(hashes, cPictureFrames * sizeof(uint64)));
	}

	std::string path = inFolder + "/" + inName + ".jsh";
	std::ofstream file(path, std::ios::binary);
	file.write("JSH1", 4);
	for (uint64 hash : reference.mState)
		sWrite(file, uint32(hash));
	for (uint64 hash : reference.mDraw)
		sWrite(file, uint32(hash));
	for (uint32 hash : picture)
		sWrite(file, hash);
	file.close();
	if (file.fail())
		FatalError("Cannot write %s", path.c_str());
}

int main(int argc, char **argv)
{
	std::string command = argc > 1? argv[1] : "";
	if (argc > 2 && strcmp(argv[2], "LoadSnapshotTest") == 0)
	{
		// It loads what SimpleTest leaves
		RunSettings settings;
		settings.mName = "SimpleTest";
		settings.mSnapshot = true;
		RunInChild(settings);
	}
	if (argc == 4 && command == "golden")
	{
		WriteGolden(argv[2], argv[3]);
		return 0;
	}
	if ((argc == 6 || argc == 7 || argc == 8) && command == "dump")
	{
		RunSettings settings;
		settings.mName = argv[2];
		settings.mNumFrames = std::min(atoi(argv[3]), cNumFrames);
		settings.mNumThreads = std::max(atoi(argv[4]), 1);
		settings.mStatePath = argv[5];
		settings.mDrawPath = argc > 6? argv[6] : nullptr;
		settings.mDrawWorld = argc > 7 && strcmp(argv[7], "world") == 0;
		RunInChild(settings);
		return 0;
	}
	fprintf(stderr, "jolt-samples golden <class> <folder>\njolt-samples dump <class> <frames> <threads> <state.jgt> [<drawing.jor> [world]]\n");
	return 1;
}
