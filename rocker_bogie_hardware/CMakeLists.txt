cmake_minimum_required(VERSION 3.16)
project(rocker_bogie_hardware LANGUAGES CXX)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(yaml-cpp REQUIRED)

add_library(rocker_bogie_hardware SHARED
  src/protocol.cpp
  src/hardware_config.cpp
  src/serial_port.cpp
  src/esp32_drive_imu_hardware.cpp
  src/st3215_steering_hardware.cpp
)

target_compile_features(rocker_bogie_hardware PUBLIC cxx_std_17)

target_include_directories(rocker_bogie_hardware PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)

ament_target_dependencies(rocker_bogie_hardware PUBLIC
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
)

target_link_libraries(rocker_bogie_hardware PUBLIC ${YAML_CPP_LIBRARIES})

pluginlib_export_plugin_description_file(hardware_interface rocker_bogie_hardware.xml)

install(
  TARGETS rocker_bogie_hardware
  EXPORT export_rocker_bogie_hardware
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
  DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)

install(
  DIRECTORY config launch urdf
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_rocker_bogie_hardware
    test/test_protocol.cpp
    src/protocol.cpp
    src/hardware_config.cpp
  )
  target_compile_features(test_rocker_bogie_hardware PUBLIC cxx_std_17)
  target_include_directories(test_rocker_bogie_hardware PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  )
  target_compile_definitions(test_rocker_bogie_hardware PRIVATE
    SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
  )
  target_link_libraries(test_rocker_bogie_hardware ${YAML_CPP_LIBRARIES})

  ament_add_gtest(test_hardware_plugin
    test/test_hardware_plugin.cpp
  )
  target_compile_features(test_hardware_plugin PUBLIC cxx_std_17)
  target_link_libraries(test_hardware_plugin
    rocker_bogie_hardware
    util
  )

  ament_add_gtest(test_st3215_steering
    test/test_st3215_steering.cpp
  )
  target_compile_features(test_st3215_steering PUBLIC cxx_std_17)
  target_link_libraries(test_st3215_steering
    rocker_bogie_hardware
    util
  )
endif()

ament_export_targets(export_rocker_bogie_hardware HAS_LIBRARY_TARGET)
ament_export_dependencies(hardware_interface pluginlib rclcpp rclcpp_lifecycle yaml-cpp)
ament_package()
