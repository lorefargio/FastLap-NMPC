cmake_minimum_required(VERSION 3.10)
project(min_laptime_mpc)

# ==============================================================================
# Compiler Flags & Optimization
# ==============================================================================
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(
    -Wall -Wextra -Wpedantic -Wno-psabi
    -O3
    -march=native
    -mtune=native
    -fomit-frame-pointer
  )
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# ==============================================================================
# ROS 2 Dependencies
# ==============================================================================
find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(pacsim REQUIRED)
find_package(min_laptime_actuators REQUIRED)
find_package(cone_track_planner REQUIRED)
find_package(min_laptime_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenMP REQUIRED)

# ==============================================================================
# acados Installation Lookup
# ==============================================================================
if(DEFINED ENV{ACADOS_SOURCE_DIR})
  set(ACADOS_DIR $ENV{ACADOS_SOURCE_DIR})
elseif(EXISTS "/opt/acados")
  set(ACADOS_DIR "/opt/acados")
elseif(EXISTS "$ENV{HOME}/acados")
  set(ACADOS_DIR "$ENV{HOME}/acados")
else()
  message(WARNING "ACADOS_SOURCE_DIR not found. Set ACADOS_SOURCE_DIR to your acados root.")
  set(ACADOS_DIR "/opt/acados")
endif()

message(STATUS "Using ACADOS_DIR: ${ACADOS_DIR}")

# Include directories
include_directories(
  include
  ${EIGEN3_INCLUDE_DIRS}
  ${ACADOS_DIR}/include
  ${ACADOS_DIR}/include/acados
  ${ACADOS_DIR}/include/blasfeo/include
  ${ACADOS_DIR}/include/hpipm/include
  ${CMAKE_CURRENT_SOURCE_DIR}/c_generated_code
  ${CMAKE_CURRENT_SOURCE_DIR}/c_generated_code/mpcc_model
  ${CMAKE_CURRENT_SOURCE_DIR}/c_generated_code/mpcc_cost
  ${CMAKE_CURRENT_SOURCE_DIR}/c_generated_code/mpcc_constraints
)

link_directories(
  ${ACADOS_DIR}/lib
  ${CMAKE_CURRENT_SOURCE_DIR}/c_generated_code
)

# Explicit acados generated solver sources for mpcc
set(ACADOS_GENERATED_SOURCES
  "${CMAKE_CURRENT_SOURCE_DIR}/c_generated_code/acados_solver_mpcc.c"
  "${CMAKE_CURRENT_SOURCE_DIR}/c_generated_code/acados_sim_solver_mpcc.c"
)
file(GLOB ACADOS_MODEL_SOURCES
  "${CMAKE_CURRENT_SOURCE_DIR}/c_generated_code/mpcc_model/*.c"
  "${CMAKE_CURRENT_SOURCE_DIR}/c_generated_code/mpcc_cost/*.c"
  "${CMAKE_CURRENT_SOURCE_DIR}/c_generated_code/mpcc_constraints/*.c"
)
list(APPEND ACADOS_GENERATED_SOURCES ${ACADOS_MODEL_SOURCES})

if(ACADOS_GENERATED_SOURCES)
  # Suppress compiler warnings for auto-generated C code
  set_source_files_properties(${ACADOS_GENERATED_SOURCES} PROPERTIES COMPILE_FLAGS "-w")
else()
  message(WARNING "No acados C generated code found in ${CMAKE_CURRENT_SOURCE_DIR}/c_generated_code. Run 'python3 python_model/generate_mpcc.py' before building.")
endif()

# ==============================================================================
# Controller core (no ROS): shared by the node, the offline simulator and the tests
# ==============================================================================
add_library(min_laptime_mpc_core STATIC
  src/mpc_controller.cpp
  src/acados_mpc_solver.cpp
  src/frenet_track.cpp
  src/mpc_logger.cpp
  ${ACADOS_GENERATED_SOURCES}
)
target_link_libraries(min_laptime_mpc_core min_laptime_actuators::min_laptime_actuators_core Eigen3::Eigen OpenMP::OpenMP_CXX acados hpipm blasfeo m pthread)

# ==============================================================================
# Controller node
# ==============================================================================
add_executable(mpc_pacsim_node
  src/mpc_pacsim_node.cpp
  src/utils.cpp
)
ament_target_dependencies(mpc_pacsim_node
  ament_index_cpp
  rclcpp
  std_msgs
  geometry_msgs
  visualization_msgs
  tf2
  tf2_ros
  tf2_eigen
  pacsim
  min_laptime_msgs
  nav_msgs
)
target_link_libraries(mpc_pacsim_node min_laptime_mpc_core)
set(ETDV_TARGETS mpc_pacsim_node)

# ==============================================================================
# Offline closed-loop simulator: PACSim's own vehicle model, no ROS graph
# ==============================================================================
set(PACSIM_SRC "${CMAKE_CURRENT_SOURCE_DIR}/../pacsim")
if(EXISTS "${PACSIM_SRC}/src/VehicleModel/VehicleModelBicycle.cpp")
  add_executable(closed_loop_sim
    sim/closed_loop_sim.cpp
    ${PACSIM_SRC}/src/transform.cpp
    ${PACSIM_SRC}/src/quaternion.cpp
    ${PACSIM_SRC}/src/configParser.cpp
    ${PACSIM_SRC}/src/types.cpp
    ${PACSIM_SRC}/src/track/trackLoader.cpp
  )
  target_include_directories(closed_loop_sim PRIVATE ${PACSIM_SRC}/include ${PACSIM_SRC}/src)
  ament_target_dependencies(closed_loop_sim rclcpp)
  target_link_libraries(closed_loop_sim min_laptime_mpc_core min_laptime_actuators::min_laptime_actuators_core cone_track_planner::cone_track_planner_core yaml-cpp)
  target_compile_options(closed_loop_sim PRIVATE -w)
  list(APPEND ETDV_TARGETS closed_loop_sim)
endif()

set_target_properties(${ETDV_TARGETS} PROPERTIES
  BUILD_WITH_INSTALL_RPATH TRUE
  INSTALL_RPATH "${ACADOS_DIR}/lib"
)

# ==============================================================================
# Unit tests
# ==============================================================================
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_core test/test_core.cpp)
  target_link_libraries(test_core min_laptime_mpc_core)
endif()

# ==============================================================================
# Installation
# ==============================================================================
install(TARGETS
  ${ETDV_TARGETS}
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  config
  launch
  scripts
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
