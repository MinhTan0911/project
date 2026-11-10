cmake_minimum_required(VERSION 3.8)
project(ar4_custom_ik_plugin)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(pluginlib REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(Eigen3 REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/ar4_custom_ik_solver.cpp
  src/ar4_kinematics_plugin.cpp
)

target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)

target_include_directories(${PROJECT_NAME}
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

target_link_libraries(${PROJECT_NAME}
  Eigen3::Eigen
)

ament_target_dependencies(${PROJECT_NAME}
  rclcpp
  pluginlib
  moveit_core
  moveit_msgs
  geometry_msgs
)

pluginlib_export_plugin_description_file(moveit_core ar4_custom_ik_plugin.xml)

# mk3-era URDF-frame FK/cartesian demo tools moved to _backup/mk3_urdf_tools/
# (dead: plugin core never used them; mk3 chain = wrong FK for the mk4 rig).
# Solver self-check stays at test/test_ik_roundtrip.cpp — standalone Eigen, build by hand:
#   g++ -std=c++17 -I include -I /usr/include/eigen3 test/test_ik_roundtrip.cpp src/ar4_custom_ik_solver.cpp -o /tmp/ik_check

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
  FILES ar4_custom_ik_plugin.xml
  DESTINATION share/${PROJECT_NAME}
)

install(
  DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
  OPTIONAL
)

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(
  rclcpp
  pluginlib
  moveit_core
  moveit_msgs
  geometry_msgs
  Eigen3
)

ament_package()
