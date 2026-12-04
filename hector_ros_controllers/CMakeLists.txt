cmake_minimum_required(VERSION 3.16)
project(hector_ros_controllers LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 20)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_CXX_COMPILER_ID MATCHES "(GNU|Clang)")
  add_compile_options(
    -Wall
    -Wextra
    -Wpedantic
    -Werror=conversion
    -Werror=unused-but-set-variable
    -Werror=return-type
    -Werror=shadow
    -Werror=format
    -Werror=range-loop-construct
    -Werror=missing-braces)
endif()

set(THIS_PACKAGE_INCLUDE_DEPENDS
    ament_cmake
    backward_ros
    control_msgs
    controller_interface
    srdfdom
    visualization_msgs
    generate_parameter_library
    hardware_interface
    hector_ros_controllers_msgs
    pluginlib
    coal
    pinocchio
    proxsuite
    rclcpp
    rclcpp_action
    rclcpp_lifecycle
    realtime_tools
    sensor_msgs
    std_msgs
    std_srvs
    fcl
    ad_kinematics)

foreach(dependency IN ITEMS ${THIS_PACKAGE_INCLUDE_DEPENDS})
  find_package(${dependency} REQUIRED)
endforeach()

set(DEFS PINOCCHIO_WITH_HPP_FCL PINOCCHIO_URDFDOM_TYPEDEF_SHARED_PTR
         PINOCCHIO_URDFDOM_USE_STD_SHARED_PTR)
# Add parameter_libraries here

generate_parameter_library(
  sync_group_velocity_to_position_controller_parameters
  params/sync_group_velocity_to_position_controller_parameters.yaml)

generate_parameter_library(
  self_collision_avoidance_controller_parameters
  params/self_collision_avoidance_controller_parameters.yaml)

generate_parameter_library(safety_forward_controller_parameters
                           params/safety_forward_controller_parameters.yaml)

generate_parameter_library(safety_position_controller_parameters
                           params/safety_position_controller_parameters.yaml)

generate_parameter_library(
  gripper_position_effort_controller_parameters
  params/gripper_position_effort_controller_parameters.yaml)

generate_parameter_library(claim_only_controller_parameters
                           params/claim_only_controller_parameters.yaml)
# Add controllers here Define Controllers as Shared Libraries

add_library(
  controllers SHARED
  src/safety_forward_controller.cpp
  src/sync_group_velocity_to_position_controller.cpp
  src/sync_group_velocity_to_position_controller_actions.cpp
  src/self_collision_avoidance_controller.cpp
  src/safety_position_controller/safety_position_controller.cpp
  src/safety_position_controller/safety_pipeline.cpp
  src/safety_position_controller/safety_qp_limiter.cpp
  src/safety_position_controller/joint_info.cpp
  src/safety_position_controller/collision_observer.cpp
  src/safety_position_controller/safety_diagnostics.cpp
  src/safety_position_controller/collision_checker.cpp
  src/safety_position_controller/collision_visualizer.cpp
  src/gripper_position_effort_controller.cpp
  src/claim_only_controller.cpp)

target_compile_features(controllers PUBLIC cxx_std_20)

target_include_directories(
  controllers PUBLIC $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
                     $<INSTALL_INTERFACE:include/controllers>)

target_link_libraries(
  controllers
  PUBLIC coal::coal
         pinocchio::pinocchio
         proxsuite::proxsuite
         sync_group_velocity_to_position_controller_parameters
         self_collision_avoidance_controller_parameters
         safety_forward_controller_parameters
         safety_position_controller_parameters
         gripper_position_effort_controller_parameters
         claim_only_controller_parameters)

target_link_libraries(controllers PUBLIC ad_kinematics::ad_kinematics)

# fcl-config.cmake only sets FCL_LIBRARIES (uppercase), so it has to be linked
# explicitly. Without ccd, dlopen() of this plugin fails with "undefined symbol:
# ccd_points_on_sphere_len".
target_link_libraries(controllers PUBLIC fcl ccd)
target_link_libraries(
  controllers
  PUBLIC ${control_msgs_TARGETS}
         controller_interface::controller_interface
         hardware_interface::hardware_interface
         ${hector_ros_controllers_msgs_TARGETS}
         pluginlib::pluginlib
         rclcpp::rclcpp
         rclcpp_action::rclcpp_action
         rclcpp_lifecycle::rclcpp_lifecycle
         realtime_tools::realtime_tools
         ${sensor_msgs_TARGETS}
         srdfdom::srdfdom
         ${std_msgs_TARGETS}
         ${std_srvs_TARGETS}
         ${visualization_msgs_TARGETS})

target_compile_definitions(controllers PUBLIC ${DEFS})

pluginlib_export_plugin_description_file(controller_interface
                                         hector_ros_controller_plugin.xml)

install(DIRECTORY include/ DESTINATION include/)
install(
  TARGETS controllers
          sync_group_velocity_to_position_controller_parameters
          self_collision_avoidance_controller_parameters
          safety_forward_controller_parameters
          safety_position_controller_parameters
          gripper_position_effort_controller_parameters
          claim_only_controller_parameters
  EXPORT export_hector_ros_controllers
  RUNTIME DESTINATION bin
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  INCLUDES
  DESTINATION include)

ament_export_targets(export_hector_ros_controllers HAS_LIBRARY_TARGET)
ament_export_dependencies(${THIS_PACKAGE_INCLUDE_DEPENDS})

if(BUILD_TESTING)
  find_package(ament_cmake_gmock REQUIRED)
  find_package(GTest CONFIG REQUIRED COMPONENTS GTest GMock)
  find_package(rtest REQUIRED)
  find_package(ament_index_cpp REQUIRED)

  install(DIRECTORY test/config DESTINATION share/${PROJECT_NAME}/test)

  test_tools_add_doubles(
    controllers
    AMENT_DEPENDENCIES
    ${std_msgs_TARGETS}
    ${std_srvs_TARGETS}
    ${sensor_msgs_TARGETS}
    ${hector_ros_controllers_msgs_TARGETS}
    ${visualization_msgs_TARGETS}
    ${control_msgs_TARGETS}
    rclcpp::rclcpp
    rclcpp_action::rclcpp_action
    rclcpp_lifecycle::rclcpp_lifecycle
    controller_interface::controller_interface
    hardware_interface::hardware_interface
    realtime_tools::realtime_tools
    pluginlib::pluginlib
    srdfdom::srdfdom
    coal::coal
    fcl
    pinocchio::pinocchio
    proxsuite::proxsuite
    ad_kinematics::ad_kinematics
    sync_group_velocity_to_position_controller_parameters
    self_collision_avoidance_controller_parameters
    safety_forward_controller_parameters
    safety_position_controller_parameters
    gripper_position_effort_controller_parameters
    claim_only_controller_parameters)

  ament_add_gmock(test_plugin_export test/test_plugin_export.cpp)
  target_link_libraries(test_plugin_export pluginlib::pluginlib
                        controller_interface::controller_interface)

  ament_add_gmock(test_collision_checker test/test_collision_checker.cpp)
  target_include_directories(
    test_collision_checker PRIVATE ${PROJECT_SOURCE_DIR}/include
                                   ${PROJECT_SOURCE_DIR}/test)
  target_link_libraries(
    test_collision_checker ${PROJECT_NAME}::controllers_test_doubles
    ament_index_cpp::ament_index_cpp)
  target_compile_definitions(test_collision_checker PRIVATE ${DEFS})

  ament_add_gmock(test_collision_visualizer test/test_collision_visualizer.cpp)
  target_include_directories(
    test_collision_visualizer PRIVATE ${PROJECT_SOURCE_DIR}/include
                                      ${PROJECT_SOURCE_DIR}/test)
  target_link_libraries(
    test_collision_visualizer ${PROJECT_NAME}::controllers_test_doubles
    ament_index_cpp::ament_index_cpp)
  target_compile_definitions(test_collision_visualizer PRIVATE ${DEFS})

  ament_add_gmock(test_safety_forward_controller
                  test/test_safety_forward_controller.cpp)
  target_include_directories(
    test_safety_forward_controller PRIVATE ${PROJECT_SOURCE_DIR}/include
                                           ${PROJECT_SOURCE_DIR}/test)
  target_link_libraries(
    test_safety_forward_controller ${PROJECT_NAME}::controllers_test_doubles
    ament_index_cpp::ament_index_cpp)
  target_compile_definitions(test_safety_forward_controller PRIVATE ${DEFS})

  ament_add_gmock(test_safety_position_controller
                  test/test_safety_position_controller.cpp)
  target_include_directories(
    test_safety_position_controller PRIVATE ${PROJECT_SOURCE_DIR}/include
                                            ${PROJECT_SOURCE_DIR}/test)
  target_link_libraries(
    test_safety_position_controller ${PROJECT_NAME}::controllers_test_doubles
    ament_index_cpp::ament_index_cpp)
  target_compile_definitions(test_safety_position_controller PRIVATE ${DEFS})

  # Pure unit test for the URDF joint-info parsing (no ROS runtime, no test
  # doubles)
  ament_add_gmock(test_joint_info test/test_joint_info.cpp
                  src/safety_position_controller/joint_info.cpp)
  target_include_directories(test_joint_info
                             PRIVATE ${PROJECT_SOURCE_DIR}/include)
  target_link_libraries(test_joint_info srdfdom::srdfdom)
  target_compile_features(test_joint_info PRIVATE cxx_std_20)

  # Pure unit test for the safety QP (no ROS runtime, no test doubles)
  ament_add_gmock(test_safety_qp_limiter test/test_safety_qp_limiter.cpp
                  src/safety_position_controller/safety_qp_limiter.cpp)
  target_include_directories(test_safety_qp_limiter
                             PRIVATE ${PROJECT_SOURCE_DIR}/include)
  target_link_libraries(test_safety_qp_limiter proxsuite::proxsuite)
  target_compile_features(test_safety_qp_limiter PRIVATE cxx_std_20)

  # Pure unit test for the safety pipeline (no ROS runtime, no test doubles)
  ament_add_gmock(
    test_safety_pipeline test/test_safety_pipeline.cpp
    src/safety_position_controller/safety_pipeline.cpp
    src/safety_position_controller/safety_qp_limiter.cpp)
  target_include_directories(test_safety_pipeline
                             PRIVATE ${PROJECT_SOURCE_DIR}/include)
  target_link_libraries(test_safety_pipeline proxsuite::proxsuite)
  target_compile_features(test_safety_pipeline PRIVATE cxx_std_20)

  find_package(ament_cmake_google_benchmark REQUIRED)
  ament_add_google_benchmark(
    benchmark_safety_qp_limiter test/benchmark_safety_qp_limiter.cpp
    src/safety_position_controller/safety_qp_limiter.cpp)
  if(TARGET benchmark_safety_qp_limiter)
    target_include_directories(benchmark_safety_qp_limiter
                               PRIVATE ${PROJECT_SOURCE_DIR}/include)
    target_link_libraries(benchmark_safety_qp_limiter proxsuite::proxsuite)
    target_compile_features(benchmark_safety_qp_limiter PRIVATE cxx_std_20)
  endif()

  ament_add_google_benchmark(benchmark_collision_checker
                             test/benchmark_collision_checker.cpp)
  if(TARGET benchmark_collision_checker)
    target_include_directories(
      benchmark_collision_checker PRIVATE ${PROJECT_SOURCE_DIR}/include
                                          ${PROJECT_SOURCE_DIR}/test)
    target_link_libraries(
      benchmark_collision_checker ${PROJECT_NAME}::controllers_test_doubles
      ament_index_cpp::ament_index_cpp)
    target_compile_definitions(benchmark_collision_checker PRIVATE ${DEFS})
  endif()

  ament_add_gmock(test_sync_group_velocity_to_position_controller
                  test/test_sync_group_velocity_to_position_controller.cpp)
  target_include_directories(
    test_sync_group_velocity_to_position_controller
    PRIVATE ${PROJECT_SOURCE_DIR}/include ${PROJECT_SOURCE_DIR}/test)
  target_link_libraries(
    test_sync_group_velocity_to_position_controller
    ${PROJECT_NAME}::controllers_test_doubles ament_index_cpp::ament_index_cpp)
  target_compile_definitions(test_sync_group_velocity_to_position_controller
                             PRIVATE ${DEFS})

  ament_add_gmock(test_self_collision_avoidance_controller
                  test/test_self_collision_avoidance_controller.cpp)
  target_include_directories(
    test_self_collision_avoidance_controller
    PRIVATE ${PROJECT_SOURCE_DIR}/include ${PROJECT_SOURCE_DIR}/test)
  target_link_libraries(
    test_self_collision_avoidance_controller
    ${PROJECT_NAME}::controllers_test_doubles ament_index_cpp::ament_index_cpp)
  target_compile_definitions(test_self_collision_avoidance_controller
                             PRIVATE ${DEFS})

  ament_add_gmock(test_claim_only_controller
                  test/test_claim_only_controller.cpp)
  target_include_directories(
    test_claim_only_controller PRIVATE ${PROJECT_SOURCE_DIR}/include
                                       ${PROJECT_SOURCE_DIR}/test)
  target_link_libraries(test_claim_only_controller
                        ${PROJECT_NAME}::controllers_test_doubles)

  ament_add_gmock(test_gripper_position_effort_controller
                  test/test_gripper_position_effort_controller.cpp)
  target_include_directories(
    test_gripper_position_effort_controller
    PRIVATE ${PROJECT_SOURCE_DIR}/include ${PROJECT_SOURCE_DIR}/test)
  target_link_libraries(
    test_gripper_position_effort_controller
    ${PROJECT_NAME}::controllers_test_doubles ament_index_cpp::ament_index_cpp)
  target_compile_definitions(test_gripper_position_effort_controller
                             PRIVATE ${DEFS})
  ament_add_gmock(
    test_sync_group_velocity_to_position_controller_actions
    test/test_sync_group_velocity_to_position_controller_actions.cpp)
  target_include_directories(
    test_sync_group_velocity_to_position_controller_actions
    PRIVATE ${PROJECT_SOURCE_DIR}/include ${PROJECT_SOURCE_DIR}/test)
  target_link_libraries(
    test_sync_group_velocity_to_position_controller_actions
    ${PROJECT_NAME}::controllers_test_doubles ament_index_cpp::ament_index_cpp)
  target_compile_definitions(
    test_sync_group_velocity_to_position_controller_actions PRIVATE ${DEFS})
endif()

ament_package()
