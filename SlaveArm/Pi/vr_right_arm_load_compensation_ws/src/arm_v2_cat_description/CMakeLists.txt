cmake_minimum_required(VERSION 3.8)
project(arm_v2_cat_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config meshes urdf
  DESTINATION share/${PROJECT_NAME}
)

# Share URDF chain traversal and configuration loading without requiring a planning stack.
add_library(arm_model_headers INTERFACE)
target_include_directories(arm_model_headers INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
install(DIRECTORY include/ DESTINATION include)
install(TARGETS arm_model_headers EXPORT arm_model_headers_export)
ament_export_targets(arm_model_headers_export)

ament_package()
