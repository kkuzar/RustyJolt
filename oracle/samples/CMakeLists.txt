# Builds `jolt-samples`: the unmodified C++ samples without a window. See README.md; `oracle/samples.sh` runs it.
cmake_minimum_required(VERSION 3.23)
project(jolt-samples CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_FLAGS_DISTRIBUTION "${CMAKE_CXX_FLAGS_RELEASE}")

if(NOT CMAKE_BUILD_TYPE)
	set(CMAKE_BUILD_TYPE Distribution)
endif()
set(CROSS_PLATFORM_DETERMINISTIC ON CACHE BOOL "" FORCE)
# The hair of the samples. The goldens are those of the CPU backend
set(JPH_USE_CPU_COMPUTE ON CACHE BOOL "" FORCE)
set(DEBUG_RENDERER_IN_DISTRIBUTION ON CACHE BOOL "" FORCE)
foreach(OPTION INTERPROCEDURAL_OPTIMIZATION GENERATE_DEBUG_SYMBOLS ENABLE_INSTALL JPH_USE_DX12 JPH_USE_VK JPH_USE_MTL JPH_USE_WGPU TARGET_UNIT_TESTS TARGET_HELLO_WORLD TARGET_PERFORMANCE_TEST TARGET_SAMPLES TARGET_VIEWER)
	set(${OPTION} OFF CACHE BOOL "" FORCE)
endforeach()
get_filename_component(REPOSITORY ${CMAKE_CURRENT_SOURCE_DIR}/../.. ABSOLUTE)
set(JOLT_SOURCE ${REPOSITORY}/third_party/JoltPhysics)
add_subdirectory(${JOLT_SOURCE}/Build jolt)
# The strands that are simulated must not depend on the standard library, see the header
set_source_files_properties(${JOLT_SOURCE}/Jolt/Physics/Hair/HairSettings.cpp TARGET_DIRECTORY Jolt PROPERTIES
	COMPILE_OPTIONS "-include;${CMAKE_CURRENT_SOURCE_DIR}/LibcxxShuffle.h" SKIP_PRECOMPILE_HEADERS ON)

# Without a golden file, for the reason in README.md
set(EXCLUDED MultithreadedTest)

# The list of the samples comes from the C++ program, so that none can be missing
file(STRINGS ${JOLT_SOURCE}/Samples/SamplesApp.cpp DECLARATIONS REGEX "^JPH_DECLARE_RTTI_FOR_FACTORY")
set(REGISTRY "")
set(NAMES "")
foreach(DECLARATION ${DECLARATIONS})
	string(REGEX REPLACE ".*, ([A-Za-z0-9]+)\\).*" "\\1" NAME ${DECLARATION})
	if(NOT NAME IN_LIST EXCLUDED)
		string(APPEND REGISTRY "SAMPLE(${NAME})\n")
		string(APPEND NAMES "${NAME}\n")
	endif()
endforeach()
file(CONFIGURE OUTPUT include/Registry.inc CONTENT "${REGISTRY}")
file(CONFIGURE OUTPUT samples.txt CONTENT "${NAMES}")

file(GLOB_RECURSE SOURCES CONFIGURE_DEPENDS ${JOLT_SOURCE}/Samples/Tests/*.cpp ${JOLT_SOURCE}/Samples/Utils/*.cpp)
list(FILTER SOURCES EXCLUDE REGEX "/MultithreadedTest.cpp")
add_executable(jolt-samples Main.cpp ${SOURCES} ${JOLT_SOURCE}/TestFramework/External/Perlin.cpp ${JOLT_SOURCE}/TestFramework/Utils/ReadData.cpp)
target_link_libraries(jolt-samples PRIVATE Jolt)
# As in ../CMakeLists.txt. The samples are not free of warnings without the flags of their own build
target_compile_options(jolt-samples PRIVATE -ffp-contract=off -fno-rtti -w)
target_compile_definitions(jolt-samples PRIVATE REPOSITORY="${REPOSITORY}/")
# `include` has the replacement for TestFramework.h, so it comes first
target_include_directories(jolt-samples PRIVATE include ${CMAKE_CURRENT_BINARY_DIR}/include ${JOLT_SOURCE}/Samples ${JOLT_SOURCE}/TestFramework ${JOLT_SOURCE})
target_precompile_headers(jolt-samples PRIVATE Portable.h)
