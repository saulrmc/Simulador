cmake_minimum_required(VERSION 4.0)
project(SimuladorGravitacional)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wall -Wextra -O2 -march=native -g -fno-omit-frame-pointer")
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
    set_property(CACHE CMAKE_BUILD_TYPE PROPERTY STRINGS Debug Release RelWithDebInfo MinSizeRel)
endif()

file(GLOB_RECURSE SOURCES "src/*.cpp" "src/*.h" "main.cpp")

add_executable(SimuladorGravitacional main.cpp
        src/Physics/PhysicsUtils.h
        src/Physics/CalculationManager.cpp
        src/Physics/CalculationManager.h
        src/Commons/CelestialBodies.h
        src/Commons/Vec3.h
        src/Physics/Physics.cpp
        src/Physics/Physics.h
        src/Physics/Collisions.h
        src/Physics/Collisions.cpp
        src/Physics/LeapfrogKDK.h
        src/Physics/LeapfrogKDK.cpp
        src/GUI/Interface.cpp
        src/GUI/Interface.h
        src/Physics/spatial_structures/Octree/ElementOctree.h
        src/Physics/spatial_structures/Octree/Octree.h
        src/Physics/spatial_structures/Octree/NodeOctree.h
        src/Simulation.cpp
        src/Simulation.h
        src/Creation/Creation.cpp
        src/Creation/Creation.h
        src/Physics/spatial_structures/LinearOctree/LinearOctree.h
        src/Physics/spatial_structures/LinearOctree/LinearElement.h
        src/Physics/spatial_structures/SpatialStructure.h
        src/Physics/spatial_structures/geometry.h
        src/Physics/spatial_structures/geometry.cpp
        src/Physics/spatial_structures/Octree/Octree.cpp
        src/Physics/spatial_structures/Octree/NodeOctree.cpp
        src/Physics/spatial_structures/LinearOctree/LinearOctree.cpp
        src/Physics/space_filling_curves
)


set_source_files_properties(
    src/Physics/CalculationManager.cpp
    src/Physics/spatial_structures/LinearOctree/LinearOctree.cpp
    src/Physics/spatial_structures/Octree/Octree.cpp
    PROPERTIES COMPILE_OPTIONS "-mbmi2")
find_package(OpenMP REQUIRED)
target_link_libraries(SimuladorGravitacional OpenMP::OpenMP_CXX)
target_include_directories(SimuladorGravitacional PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src/Commons)


option(USE_LINEAR_OCTREE "Usar el LinearOctree en lugar del Octree de punteros" OFF)
target_compile_definitions(SimuladorGravitacional PRIVATE
    USE_LINEAR_OCTREE=$<BOOL:${USE_LINEAR_OCTREE}>)


add_executable(SimuladorBench
    main.cpp
    src/Simulation.cpp
    src/Simulation.h
    src/Creation/Creation.cpp
    src/Creation/Creation.h
    src/Commons/CelestialBodies.h
    src/Commons/Vec3.h
    src/Physics/CalculationManager.cpp
    src/Physics/CalculationManager.h
    src/Physics/Physics.cpp
    src/Physics/Physics.h
    src/Physics/Collisions.cpp
    src/Physics/Collisions.h
    src/Physics/LeapfrogKDK.cpp
    src/Physics/LeapfrogKDK.h
    src/Physics/spatial_structures/geometry.cpp
    src/Physics/spatial_structures/geometry.h
    src/Physics/spatial_structures/SpatialStructure.h
    src/Physics/spatial_structures/config.h
    src/Physics/spatial_structures/Octree/Octree.cpp
    src/Physics/spatial_structures/Octree/Octree.h
    src/Physics/spatial_structures/Octree/NodeOctree.cpp
    src/Physics/spatial_structures/Octree/NodeOctree.h
    src/Physics/spatial_structures/Octree/ElementOctree.h
    src/Physics/spatial_structures/LinearOctree/LinearOctree.cpp
    src/Physics/spatial_structures/LinearOctree/LinearOctree.h
    src/Physics/spatial_structures/LinearOctree/LinearElement.h
)
target_link_libraries(SimuladorBench OpenMP::OpenMP_CXX)
target_include_directories(SimuladorBench PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src/Commons)
target_compile_definitions(SimuladorBench PRIVATE
    USE_LINEAR_OCTREE=$<BOOL:${USE_LINEAR_OCTREE}>)
