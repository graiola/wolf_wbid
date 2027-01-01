cmake_minimum_required(VERSION 3.16)
project(wolf_wbid)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
find_package(ament_cmake REQUIRED)

find_package(Eigen3 REQUIRED)
find_package(assimp REQUIRED)
find_package(ament_index_cpp REQUIRED)
get_target_property(EIGEN3_INCLUDE_DIRS Eigen3::Eigen INTERFACE_INCLUDE_DIRECTORIES)
set(dependencies tf2 tf2_ros tf2_eigen wolf_msgs wolf_controller_utils
  interactive_markers realtime_tools kdl_parser rclcpp urdf std_srvs)
foreach(dependency IN LISTS dependencies)
  find_package(${dependency} REQUIRED)
endforeach()
option(WOLF_WBID_ENABLE_EIQUADPROG "Build with eiQuadProg (GPL)" OFF)
set(WOLF_WBID_EIQUADPROG_LIBRARIES "")
set(WOLF_WBID_ID_EIQUADPROG_SOURCES "")
if(WOLF_WBID_ENABLE_EIQUADPROG)
  add_subdirectory(external/eiQuadProg)
  list(APPEND WOLF_WBID_EIQUADPROG_LIBRARIES eiQuadProg)
  list(APPEND WOLF_WBID_ID_EIQUADPROG_SOURCES src/wbid/qp/eiquadprog_solver.cpp)
endif()
add_subdirectory(external/rbdl)
add_subdirectory(external/qpOASES)

add_library(quadruped_robot SHARED src/core/quadruped_robot_rbdl.cpp)
target_include_directories(quadruped_robot PRIVATE external)
target_link_libraries(quadruped_robot rbdl rbdl_urdfreader)
add_library(cartesian_trajectory SHARED src/core/cartesian_trajectory.cpp)
add_library(task_wrappers SHARED
  src/ros2/handler.cpp src/ros2/cartesian.cpp src/ros2/com.cpp
  src/ros2/momentum.cpp src/ros2/postural.cpp src/ros2/wrench.cpp)
target_link_libraries(task_wrappers cartesian_trajectory quadruped_robot)
add_library(id_problem SHARED
    src/core/id_problem.cpp
    src/core/arm_self_collision.cpp
    src/core/task_interface.cpp
    src/wbid/id_variables.cpp
    ${WOLF_WBID_ID_EIQUADPROG_SOURCES}
    src/wbid/qp/qpoases_solver.cpp
    src/wbid/qp/qp_solver_factory.cpp
    src/wbid/constraints/friction_cone_constraint.cpp
    src/wbid/constraints/friction_cones_constraint.cpp
    src/wbid/constraints/contact_force_bounds_constraint.cpp
    src/wbid/constraints/torque_limits_constraint.cpp
    src/wbid/constraints/dynamics_equality_constraint.cpp
    src/wbid/constraints/base_accel_z_constraint.cpp
    src/wbid/tasks/task_base.cpp
    src/wbid/tasks/angular_momentum_task.cpp
    src/wbid/tasks/cartesian_task.cpp
    src/wbid/tasks/com_task.cpp
    src/wbid/tasks/postural_task.cpp
    src/wbid/tasks/wrench_task.cpp
)
target_link_libraries(id_problem
    quadruped_robot
    task_wrappers
    qpOASES
    assimp::assimp
    ament_index_cpp::ament_index_cpp
    ${WOLF_WBID_EIQUADPROG_LIBRARIES})


foreach(target quadruped_robot cartesian_trajectory task_wrappers id_problem)
  target_include_directories(${target} PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/external/rbdl/include>
    $<BUILD_INTERFACE:${CMAKE_CURRENT_BINARY_DIR}/external/rbdl/include>
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/external/rbdl/addons/urdfreader>
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/external/qpOASES/include>
    $<INSTALL_INTERFACE:include>)
  target_link_libraries(${target} Eigen3::Eigen)
  ament_target_dependencies(${target} ${dependencies})
endforeach()
if(WOLF_WBID_ENABLE_EIQUADPROG)
  target_compile_definitions(id_problem PRIVATE WOLF_WBID_HAS_EIQUADPROG=1)
  target_include_directories(id_problem PRIVATE external/eiQuadProg/include)
else()
  target_compile_definitions(id_problem PRIVATE WOLF_WBID_HAS_EIQUADPROG=0)
endif()

if(BUILD_TESTING)
  enable_testing()
  foreach(test named_joint_reference_test reference_readiness_test joint_step_limits_test solver_timing_test)
    add_executable(${test} test/${test}.cpp)
    target_include_directories(${test} PRIVATE include)
    target_link_libraries(${test} Eigen3::Eigen)
    add_test(NAME ${test} COMMAND ${test})
  endforeach()
  add_executable(arm_self_collision_test test/arm_self_collision_test.cpp)
  target_include_directories(arm_self_collision_test PRIVATE src/core)
  target_link_libraries(arm_self_collision_test id_problem)
  ament_target_dependencies(arm_self_collision_test urdf)
  add_test(NAME arm_self_collision_test COMMAND arm_self_collision_test)
  add_executable(postural_telemetry_test test/postural_telemetry_test.cpp)
  target_include_directories(postural_telemetry_test PRIVATE src/ros2)
  target_link_libraries(postural_telemetry_test Eigen3::Eigen)
  ament_target_dependencies(postural_telemetry_test wolf_msgs)
  add_test(NAME postural_telemetry_test COMMAND postural_telemetry_test)
  foreach(test arm_reach_envelope_test urdf_visual_test)
    add_executable(${test} test/${test}.cpp)
    target_include_directories(${test} PRIVATE include)
    target_link_libraries(${test} Eigen3::Eigen)
    ament_target_dependencies(${test} urdf)
    add_test(NAME ${test} COMMAND ${test})
  endforeach()
endif()

install(DIRECTORY include/${PROJECT_NAME} DESTINATION include)
install(TARGETS quadruped_robot cartesian_trajectory id_problem task_wrappers
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib)
ament_export_dependencies(Eigen3 ${dependencies})
ament_export_include_directories(include)
ament_export_libraries(quadruped_robot cartesian_trajectory id_problem task_wrappers
  rbdl rbdl_urdfreader qpOASES ${WOLF_WBID_EIQUADPROG_LIBRARIES})
ament_package()
