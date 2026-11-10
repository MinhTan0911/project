cmake_minimum_required(VERSION 3.8)
project(annin_ar4_moveit_config)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch rviz srdf
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ar4_custom_ik_plugin REQUIRED)
  find_package(ament_index_cpp REQUIRED)
  find_package(urdf REQUIRED)
  find_package(yaml-cpp REQUIRED)
  # Reads the INSTALLED kinematics.yaml/xacro, so run after `colcon build` of this package.
  ament_add_gtest(test_urdf_consistency test/test_urdf_consistency.cpp)
  target_link_libraries(test_urdf_consistency ar4_custom_ik_plugin::ar4_custom_ik_plugin yaml-cpp)
  ament_target_dependencies(test_urdf_consistency ament_index_cpp urdf)
endif()

ament_package()
