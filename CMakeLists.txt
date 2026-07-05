cmake_minimum_required(VERSION 3.15)
project(drone_mapper LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 20)


find_package(mp-units CONFIG REQUIRED)
find_package(TinyNPY CONFIG REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(GTest CONFIG REQUIRED)

add_library(drone_mapper
    src/DroneControlImpl.cpp
    src/MappingAlgorithmImpl.cpp
    src/MapsComparison.cpp
    src/MissionControlImpl.cpp
    src/Map3DImpl.cpp
    src/MockGPS.cpp
    src/MockLidar.cpp
    src/MockMovement.cpp
    src/ScanResultToVoxels.cpp
    src/SimulationManager.cpp
    src/SimulationRunFactoryImpl.cpp
    src/SimulationRunImpl.cpp
    src/io/YamlParser.cpp
    src/io/YamlReportWriter.cpp
    src/io/ComparisonConfigParser.cpp
    src/ErrorLogger.cpp
)

target_compile_features(drone_mapper PUBLIC cxx_std_20)
target_compile_options(drone_mapper
    PRIVATE
        -Wall
        -Wextra
        -Werror
        -pedantic
)
target_include_directories(drone_mapper
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)

target_link_libraries(drone_mapper
    PUBLIC
        mp-units::mp-units
        TinyNPY::TinyNPY
        yaml-cpp::yaml-cpp
)

add_executable(drone_mapper_simulation src/drone_mapper_simulation_main.cpp)
target_link_libraries(drone_mapper_simulation PRIVATE drone_mapper)
#Compile the maps_comparison util
add_executable(maps_comparison src/maps_comparison_main.cpp)
target_link_libraries(maps_comparison PRIVATE drone_mapper)

# Compile the yaml example file
add_executable(example_yml cpp_yaml_example/main.cpp)
target_link_libraries(example_yml PRIVATE yaml-cpp::yaml-cpp)

# Test suite: component tests under tests/components, integration tests
# under tests/integration, shared fakes/fixtures under tests/support.
add_executable(drone_mapper_simulation_test
    tests/support/SyntheticMap.cpp
    tests/support/MappingPipelineHarness.cpp
    tests/support/FakeDroneControl.cpp
    tests/support/FakeSimulationRun.cpp
    tests/support/FakeMappingAlgorithm.cpp
    tests/support/FakeMissionControl.cpp
    tests/support/MockMappingAlgorithm.cpp
    tests/components/MockLidarTest.cpp
    tests/components/MockGPSTest.cpp
    tests/components/MockMovementTest.cpp
    tests/components/ScanResultToVoxelsTest.cpp
    tests/components/Map3DImplTest.cpp
    tests/components/ErrorLoggerTest.cpp
    tests/components/YamlParserTest.cpp
    tests/components/MapsComparisonTest.cpp
    tests/components/MappingAlgorithmTest.cpp
    tests/components/DroneControlTest.cpp
    tests/components/MissionControlTest.cpp
    tests/components/SimulationRunTest.cpp
    tests/components/SimulationManagerTest.cpp
    tests/components/SimulationRunFactoryImplTest.cpp
    tests/integration/RealAlgorithmIntegrationTest.cpp
    tests/integration/MockAlgorithmIntegrationTest.cpp
    tests/integration/ErrorHandlingIntegrationTest.cpp
    tests/integration/MappingAlgorithmOffGridSpawnRegressionTest.cpp
    tests/integration/MappingAlgorithmConfigMatrixIntegrationTest.cpp
    tests/integration/FullCompositionSmokeIntegrationTest.cpp
    tests/integration/OutputMapShapeIntegrationTest.cpp
)
add_dependencies(drone_mapper_simulation_test drone_mapper_simulation)
target_include_directories(drone_mapper_simulation_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(drone_mapper_simulation_test
    PRIVATE
        drone_mapper
        GTest::gtest
        GTest::gtest_main
        GTest::gmock
)
target_compile_options(drone_mapper_simulation_test
    PRIVATE
        -Wall
        -Wextra
        -Werror
        -pedantic
)
