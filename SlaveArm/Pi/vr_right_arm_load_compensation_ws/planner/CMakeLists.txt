cmake_minimum_required(VERSION 3.16)
project(right_arm_standalone LANGUAGES CXX)

find_package(Eigen3 REQUIRED)
find_package(urdfdom REQUIRED)
find_package(fcl REQUIRED)
find_package(assimp REQUIRED)
find_package(tinyxml2 REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(ompl REQUIRED)
find_package(ruckig REQUIRED)

add_library(right_arm_planner STATIC src/scene.cpp src/planner.cpp src/geometric_core.cpp)
set_target_properties(right_arm_planner PROPERTIES CXX_VISIBILITY_PRESET hidden VISIBILITY_INLINES_HIDDEN ON)
target_compile_features(right_arm_planner PUBLIC cxx_std_17)
target_compile_options(right_arm_planner PRIVATE -Wall -Wextra)
target_include_directories(right_arm_planner PUBLIC include)
target_include_directories(right_arm_planner SYSTEM PUBLIC ${OMPL_INCLUDE_DIRS} ${urdfdom_INCLUDE_DIRS})
target_link_libraries(right_arm_planner PUBLIC Eigen3::Eigen ${urdfdom_LIBRARIES}
    fcl assimp::assimp tinyxml2::tinyxml2 yaml-cpp ${OMPL_LIBRARIES} ruckig::ruckig)

add_executable(right_arm_plan src/main.cpp)
set_target_properties(right_arm_plan PROPERTIES INSTALL_RPATH_USE_LINK_PATH TRUE)
target_link_libraries(right_arm_plan PRIVATE right_arm_planner)
