
if(NOT DEFINED LOAD_OSQP_GENERATED)
  set(LOAD_OSQP_GENERATED "${CMAKE_CURRENT_LIST_DIR}/../../../dependencies/load_qp")
endif()
if(NOT EXISTS "${LOAD_OSQP_GENERATED}/load_workspace.c")
  message(FATAL_ERROR "Generate the fixed-size OSQP solver before building load control")
endif()
file(GLOB load_osqp_sources CONFIGURE_DEPENDS "${LOAD_OSQP_GENERATED}/src/*.c")
add_library(load_osqp STATIC ${load_osqp_sources} "${LOAD_OSQP_GENERATED}/load_workspace.c")
target_include_directories(load_osqp PUBLIC "${LOAD_OSQP_GENERATED}" "${LOAD_OSQP_GENERATED}/inc/public"
  PRIVATE "${LOAD_OSQP_GENERATED}/inc/private")
target_link_libraries(load_osqp PUBLIC m)
set_target_properties(load_osqp PROPERTIES POSITION_INDEPENDENT_CODE ON)

find_package(Eigen3 REQUIRED)
find_package(Threads REQUIRED)
add_library(arm_load_control STATIC "${CMAKE_CURRENT_LIST_DIR}/load_control.cpp"
  "${CMAKE_CURRENT_LIST_DIR}/../firmware/arm_cartesian_impedance.c"
  "${CMAKE_CURRENT_LIST_DIR}/../firmware/arm_dynamics_compensation.c")
target_include_directories(arm_load_control PUBLIC "${CMAKE_CURRENT_LIST_DIR}"
  PRIVATE "${CMAKE_CURRENT_LIST_DIR}/../firmware")
target_compile_features(arm_load_control PUBLIC cxx_std_17)
target_compile_definitions(arm_load_control PRIVATE EIGEN_UNROLLING_LIMIT=0)
target_link_libraries(arm_load_control PUBLIC Eigen3::Eigen PRIVATE load_osqp Threads::Threads)
set_target_properties(arm_load_control PROPERTIES POSITION_INDEPENDENT_CODE ON)
