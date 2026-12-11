cmake_minimum_required(VERSION 3.10)
project(cipri_control)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Gera compile_commands.json (IntelliSense do VS Code)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

# ---------------- Biblioteca de algoritmos (sem ROS) ----------------
add_library(cipri_control_core
  src/pid.cpp
  src/avoidance.cpp
)
target_include_directories(cipri_control_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

# ---------------- Nó: seguidor de trajetória PID ----------------
add_executable(pid_controller_node src/pid_controller_node.cpp)
target_link_libraries(pid_controller_node cipri_control_core)
ament_target_dependencies(pid_controller_node
  rclcpp geometry_msgs nav_msgs std_msgs tf2 tf2_ros
)

# ---------------- Nó: desvio de obstáculos ----------------
add_executable(obstacle_avoidance_node src/obstacle_avoidance_node.cpp)
target_link_libraries(obstacle_avoidance_node cipri_control_core)
ament_target_dependencies(obstacle_avoidance_node
  rclcpp geometry_msgs sensor_msgs std_msgs
)

# ---------------- Instalação ----------------
install(DIRECTORY include/ DESTINATION include)

install(TARGETS cipri_control_core
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS pid_controller_node obstacle_avoidance_node
  DESTINATION lib/${PROJECT_NAME}
)

# ---------------- Testes ----------------
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_pid test/test_pid.cpp)
  target_link_libraries(test_pid cipri_control_core)

  ament_add_gtest(test_avoidance test/test_avoidance.cpp)
  target_link_libraries(test_avoidance cipri_control_core)
endif()

ament_export_include_directories(include)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_package()
