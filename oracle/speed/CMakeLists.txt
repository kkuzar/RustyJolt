# SPDX-FileCopyrightText: 2026 kuzar
# SPDX-License-Identifier: MIT

# The C++ side of oracle/speed/run.py: Jolt's PerformanceTest, built against third_party/JoltPhysics/ as Jolt ships it (Distribution),
# deterministic. -DINTERPROCEDURAL_OPTIMIZATION=OFF builds it without link time optimization.
cmake_minimum_required(VERSION 3.23)
project(speed CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_BUILD_TYPE Distribution)
set(CMAKE_CXX_FLAGS_DISTRIBUTION "${CMAKE_CXX_FLAGS_RELEASE}")
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CROSS_PLATFORM_DETERMINISTIC ON CACHE BOOL "" FORCE)
foreach(OPTION GENERATE_DEBUG_SYMBOLS ENABLE_INSTALL JPH_USE_DX12 JPH_USE_VK JPH_USE_MTL JPH_USE_WGPU TARGET_UNIT_TESTS
		TARGET_HELLO_WORLD TARGET_PERFORMANCE_TEST TARGET_SAMPLES TARGET_VIEWER)
	set(${OPTION} OFF CACHE BOOL "" FORCE)
endforeach()

set(JOLT_SOURCE ${CMAKE_CURRENT_SOURCE_DIR}/../../third_party/JoltPhysics)
add_subdirectory(${JOLT_SOURCE}/Build jolt)

# PerformanceTest with two changes, made on copies in the build folder:
# it also runs a file of oracle/scenes (-s=<path>.scene), and LargeMesh stops at a mesh of n = 2000.
function(replace VARIABLE FROM TO)
	string(REPLACE "${FROM}" "${TO}" RESULT "${${VARIABLE}}")
	if(RESULT STREQUAL "${${VARIABLE}}")
		message(FATAL_ERROR "PerformanceTest has changed, not found: ${FROM}")
	endif()
	set(${VARIABLE} "${RESULT}" PARENT_SCOPE)
endfunction()

file(READ ${JOLT_SOURCE}/PerformanceTest/PerformanceTest.cpp MAIN)
replace(MAIN "#include \"LargeMeshScene.h\"" "#include \"LargeMeshScene.h\"\n#include <SceneFile.h>")
replace(MAIN "unique_ptr<PerformanceTestScene> scene;"
	"unique_ptr<PerformanceTestScene> scene;\n\tSceneFile *scene_file = nullptr;\n\tconst char *scene_path = nullptr;")
replace(MAIN "if (strcmp(arg + 3, \"Ragdoll\") == 0)"
	"if (strstr(arg, \".scene\") != nullptr)\n\t\t\t{\n\t\t\t\tscene_file = new SceneFile;\n\t\t\t\tscene.reset(scene_file);\n\t\t\t\tscene_path = arg + 3;\n\t\t\t}\n\t\t\telse if (strcmp(arg + 3, \"Ragdoll\") == 0)")
replace(MAIN "scene->Load(String(asset_path.string()))"
	"scene->Load(String(scene_file != nullptr? scene_path : asset_path.string().c_str()))")
replace(MAIN "physics_system.Update(cDeltaTime, 1,"
	"physics_system.Update(scene_file != nullptr? scene_file->mDeltaTime : cDeltaTime, scene_file != nullptr? scene_file->mCollisionSteps : 1,")
file(WRITE ${CMAKE_CURRENT_BINARY_DIR}/src/PerformanceTest.cpp "${MAIN}")

file(READ ${JOLT_SOURCE}/PerformanceTest/LargeMeshScene.h LARGE_MESH)
replace(LARGE_MESH "for (int i = 1; ; ++i)" "for (int i = 4; i <= 4; ++i)")
file(WRITE ${CMAKE_CURRENT_BINARY_DIR}/src/LargeMeshScene.h "${LARGE_MESH}")

set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
	${JOLT_SOURCE}/PerformanceTest/PerformanceTest.cpp ${JOLT_SOURCE}/PerformanceTest/LargeMeshScene.h)

add_executable(speed ${CMAKE_CURRENT_BINARY_DIR}/src/PerformanceTest.cpp)
target_link_libraries(speed PRIVATE Jolt)
target_compile_options(speed PRIVATE -ffp-contract=off -fno-rtti)
target_include_directories(speed PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../src ${JOLT_SOURCE} ${JOLT_SOURCE}/PerformanceTest)
if(INTERPROCEDURAL_OPTIMIZATION)
	set_property(TARGET speed PROPERTY INTERPROCEDURAL_OPTIMIZATION ON)
endif()
