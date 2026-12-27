cmake_minimum_required(VERSION 3.20)
project(SkyCarrierTraining LANGUAGES CXX)

find_package(Eigen3 3.3 REQUIRED NO_MODULE)
find_package(Threads REQUIRED)

set(sky "${CMAKE_CURRENT_SOURCE_DIR}/../Source")
add_library(sky_sim STATIC
    "${sky}/SkyCarrier/Battle.cpp"
    "${sky}/SkyCarrier/Commander.cpp"
    "${sky}/SkyCarrier/FlightModel.cpp"
    "${sky}/SkyCarrier/Radar.cpp"
    "${sky}/SkyCarrier/Rocket.cpp"
    "${sky}/SkyCarrier/Tactics.cpp"
    "${sky}/SkyCarrier/TargetTracker.cpp"
    "${sky}/SkyCarrier/Team.cpp"
)
target_compile_features(sky_sim PUBLIC cxx_std_20)
set_target_properties(sky_sim PROPERTIES CXX_EXTENSIONS OFF)
target_include_directories(sky_sim SYSTEM PRIVATE "${sky}/ThirdParty/entt")
target_include_directories(sky_sim PRIVATE ../../../src/cpp)
target_link_libraries(sky_sim PRIVATE Eigen3::Eigen PUBLIC Threads::Threads)

add_executable(hierarchy Hierarchy/TrainHierarchy.cpp)
target_link_libraries(hierarchy PRIVATE sky_sim)
set_target_properties(hierarchy PROPERTIES CXX_EXTENSIONS OFF)
