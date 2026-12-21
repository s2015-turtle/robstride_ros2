cmake_minimum_required(VERSION 3.10)
project(robstride_driver)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(can_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(Threads REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/can_transport.cpp
  src/control_mode.cpp
  src/control_modes/mit.cpp
  src/control_modes/position.cpp
  src/control_modes/velocity.cpp
  src/control_modes/current.cpp
  src/driver.cpp
  src/metrics.cpp
  src/motor_profile.cpp
  src/protocol.cpp
)
add_library(${PROJECT_NAME}::${PROJECT_NAME} ALIAS ${PROJECT_NAME})
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
if(COMMAND ament_target_dependencies)
  ament_target_dependencies(${PROJECT_NAME} can_msgs diagnostic_msgs rclcpp)
  target_link_libraries(${PROJECT_NAME} Threads::Threads)
else()
  target_link_libraries(${PROJECT_NAME} PUBLIC
    ${can_msgs_TARGETS}
    ${diagnostic_msgs_TARGETS}
    rclcpp::rclcpp
  )
  target_link_libraries(${PROJECT_NAME} PRIVATE Threads::Threads)
endif()

install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include)
install(FILES README.md CHANGELOG.rst LICENSE DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_driver_configuration test/test_driver_configuration.cpp)
  target_link_libraries(test_driver_configuration ${PROJECT_NAME})
  ament_add_gtest(test_protocol test/test_protocol.cpp)
  target_link_libraries(test_protocol ${PROJECT_NAME})
  ament_add_gtest(test_can_transport test/test_can_transport.cpp)
  target_link_libraries(test_can_transport ${PROJECT_NAME})
  ament_add_gtest(test_joint_data test/test_joint_data.cpp)
  target_link_libraries(test_joint_data ${PROJECT_NAME})
  foreach(mode IN ITEMS mit position velocity current)
    ament_add_gtest(test_${mode} test/test_${mode}.cpp)
    target_link_libraries(test_${mode} ${PROJECT_NAME})
    target_include_directories(test_${mode} PRIVATE src)
  endforeach()
  ament_add_gtest(test_run_modes test/test_run_modes.cpp)
  target_link_libraries(test_run_modes ${PROJECT_NAME})
  ament_add_gtest(test_command_safety test/test_command_safety.cpp)
  target_link_libraries(test_command_safety ${PROJECT_NAME})
  ament_add_gtest(test_executor_exceptions test/test_executor_exceptions.cpp TIMEOUT 90)
  target_link_libraries(test_executor_exceptions ${PROJECT_NAME})
  ament_add_gtest(test_metrics test/test_metrics.cpp)
  target_link_libraries(test_metrics ${PROJECT_NAME})
  if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    add_library(robstride_vcan_test_support STATIC
      test/support/fake_robstride_motor.cpp
      test/support/vcan_socket.cpp
    )
    target_include_directories(robstride_vcan_test_support PUBLIC test/support)
    target_link_libraries(robstride_vcan_test_support PUBLIC ${PROJECT_NAME} Threads::Threads)

    add_executable(test_vcan_transport_integration test/test_vcan_transport_integration.cpp)
    target_link_libraries(test_vcan_transport_integration robstride_vcan_test_support)
    add_executable(test_vcan_fake_motor_integration test/test_vcan_fake_motor_integration.cpp)
    target_link_libraries(test_vcan_fake_motor_integration robstride_vcan_test_support)
    # Test-only peer for the controller_manager integration runner; not installed.
    add_executable(vcan_fake_motor_peer test/support/vcan_fake_motor_peer.cpp)
    target_link_libraries(vcan_fake_motor_peer robstride_vcan_test_support)
  endif()
endif()

ament_export_include_directories(include)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET NAMESPACE ${PROJECT_NAME}::)
ament_export_dependencies(can_msgs diagnostic_msgs rclcpp)
ament_package()
