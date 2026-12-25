# Builds `jolt-oracle`: unmodified C++ Jolt that writes reference results for the Rust tests.
# cmake -S oracle -B target/oracle-f -G Ninja [-DDOUBLE_PRECISION=ON] && cmake --build target/oracle-f
cmake_minimum_required(VERSION 3.23)
project(jolt-oracle CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_FLAGS_DISTRIBUTION "${CMAKE_CXX_FLAGS_RELEASE}")

if(NOT CMAKE_BUILD_TYPE)
	set(CMAKE_BUILD_TYPE Distribution)
endif()
set(CROSS_PLATFORM_DETERMINISTIC ON CACHE BOOL "" FORCE)
# The modules src/PhysDraw*.cpp need a library with the debug renderer, which changes the classes of Jolt. They are a
# build of their own, so that all other goldens stay those of the library without it
option(ORACLE_DRAW "Build only the modules that draw" OFF)
if(ORACLE_DRAW)
	set(DEBUG_RENDERER_IN_DISTRIBUTION ON CACHE BOOL "" FORCE)
endif()
foreach(OPTION INTERPROCEDURAL_OPTIMIZATION GENERATE_DEBUG_SYMBOLS ENABLE_INSTALL JPH_USE_DX12 JPH_USE_VK JPH_USE_MTL JPH_USE_WGPU TARGET_UNIT_TESTS TARGET_HELLO_WORLD TARGET_PERFORMANCE_TEST TARGET_SAMPLES TARGET_VIEWER)
	set(${OPTION} OFF CACHE BOOL "" FORCE)
endforeach()
add_compile_options(-include ${CMAKE_CURRENT_SOURCE_DIR}/src/ToInt.h)
add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../third_party/JoltPhysics/Build jolt)

file(GLOB ORACLE_SOURCES CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/src/*.cpp)
file(GLOB DRAW_SOURCES CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/src/PhysDraw*.cpp)
if(ORACLE_DRAW)
	set(ORACLE_SOURCES ${CMAKE_CURRENT_SOURCE_DIR}/src/Main.cpp ${DRAW_SOURCES})
else()
	list(REMOVE_ITEM ORACLE_SOURCES ${DRAW_SOURCES})
endif()
add_executable(jolt-oracle ${ORACLE_SOURCES})
if(ORACLE_DRAW)
	target_compile_definitions(jolt-oracle PRIVATE ORACLE_DRAW)
endif()
target_link_libraries(jolt-oracle PRIVATE Jolt)
# Jolt sets its flags per directory. Its math is inlined here too, so a fused multiply-add would give wrong references.
# Without RTTI as Jolt, so that a class here can derive from any class of Jolt.
target_compile_options(jolt-oracle PRIVATE -ffp-contract=off -fno-rtti)
target_include_directories(jolt-oracle PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../third_party/JoltPhysics)
# Only for Samples.cpp
set_source_files_properties(src/Samples.cpp PROPERTIES INCLUDE_DIRECTORIES "${CMAKE_CURRENT_SOURCE_DIR}/samples/include;${CMAKE_CURRENT_SOURCE_DIR}/../third_party/JoltPhysics/Samples;${CMAKE_CURRENT_SOURCE_DIR}/../third_party/JoltPhysics/TestFramework")

# The C++ side of `rustyjolt-perf --bin hair`. Only built on request: cmake --build target/oracle-f --target hair-speed
add_executable(hair-speed EXCLUDE_FROM_ALL ${CMAKE_CURRENT_SOURCE_DIR}/speed/Hair.cpp)
target_link_libraries(hair-speed PRIVATE Jolt)
target_compile_options(hair-speed PRIVATE -ffp-contract=off -fno-rtti)
target_include_directories(hair-speed PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../third_party/JoltPhysics)
