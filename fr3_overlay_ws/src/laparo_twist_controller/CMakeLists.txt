cmake_minimum_required(VERSION 3.8)
project(laparo_twist_controller)

if(NOT CMAKE_CXX_STANDARD)
    set(CMAKE_CXX_STANDARD 17)
    set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(controller_interface REQUIRED)
find_package(franka_msgs REQUIRED)
find_package(franka_semantic_components REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(franka_hardware REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(Eigen3 REQUIRED)

# Both controllers live in one plugin library: they share the command structs and
# the teleop talks to whichever one is spawned, so keeping them together stops
# the two from drifting apart at the message boundary.
add_library(${PROJECT_NAME} SHARED
    src/laparo_twist_controller.cpp
    src/laparo_joint_velocity_controller.cpp
)

target_include_directories(${PROJECT_NAME} PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
    ${EIGEN3_INCLUDE_DIRS}
)

ament_target_dependencies(${PROJECT_NAME}
    controller_interface
    franka_msgs
    franka_semantic_components
    geometry_msgs
    franka_hardware
    hardware_interface
    pluginlib
    rclcpp
    rclcpp_lifecycle
    realtime_tools
    lifecycle_msgs
    std_msgs
    std_srvs
    tf2_msgs
)

pluginlib_export_plugin_description_file(controller_interface laparo_twist_controller_plugin.xml)

install(TARGETS ${PROJECT_NAME}
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(PROGRAMS
    scripts/touch_teleop_node.py
    scripts/pin_control_node.py
    scripts/jaw_touch_node.py
    scripts/park_arms.py
    scripts/latency_logger.py
    scripts/latency_excite.py
    scripts/latency_analyze.py
    scripts/latency_selftest.py
    scripts/latency_session.sh
    DESTINATION lib/${PROJECT_NAME})

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})
ament_export_dependencies(
    controller_interface
    franka_semantic_components
    franka_hardware
    hardware_interface
    pluginlib
    rclcpp
)

ament_package()
