cmake_minimum_required(VERSION 3.16)
project(ar4_perception)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(NOT MSVC)
  add_compile_options(-Wall -Wextra -Wpedantic)
else()
  add_compile_options(/EHsc /W3)
  add_compile_definitions(NOMINMAX)
endif()

find_package(OpenCV REQUIRED)
find_package(PCL REQUIRED COMPONENTS common filters io features kdtree search segmentation sample_consensus registration)

add_library(ar4_core STATIC
  core/src/input_validator.cpp
  core/src/preprocessor.cpp
  core/src/sift_detector.cpp
  core/src/sample_io.cpp
  core/src/depth_cloud.cpp
  core/src/model_prep.cpp
  core/src/scene_crop.cpp
  core/src/init_pose.cpp
  core/src/icp_refine.cpp
  core/src/depth_pose.cpp
  core/src/pick_select.cpp
  core/src/pipeline.cpp
  core/src/ppf_pose.cpp
)
target_include_directories(ar4_core PUBLIC
  core/include
  ${OpenCV_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
)
target_link_libraries(ar4_core PUBLIC
  ${OpenCV_LIBS}
  ${PCL_LIBRARIES}
)

# SIFT face templates; default = workspace models/milk (captured by scripts/capture_template.py).
# Windows without captured templates: -DAR4_TEMPLATE_DIR=<repo>/models/milk_synth (made from the model textures).
set(AR4_TEMPLATE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../models/milk" CACHE PATH "SIFT template directory")
set(AR4_SAMPLE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../data/clouds/bin_2026-11-12/sample_000" CACHE PATH "Sample directory for depth cloud test")
set(AR4_MODEL_PLY "${CMAKE_CURRENT_SOURCE_DIR}/../../models/milk_box_180_color/milk_box_180_color.ply" CACHE PATH "Milk box model PLY")

find_package(ament_cmake QUIET)

if(ament_cmake_FOUND)
  find_package(rclcpp REQUIRED)
  find_package(sensor_msgs REQUIRED)
  find_package(std_msgs REQUIRED)
  find_package(pcl_conversions REQUIRED)
  find_package(cv_bridge REQUIRED)
  find_package(vision_msgs REQUIRED)

  add_library(ros_cloud STATIC
    ros/src/ros_cloud.cpp
  )
  target_include_directories(ros_cloud PUBLIC
    ros/include
    core/include
    ${PCL_INCLUDE_DIRS}
  )
  target_link_libraries(ros_cloud PUBLIC
    ar4_core
    ${PCL_LIBRARIES}
  )
  ament_target_dependencies(ros_cloud PUBLIC
    sensor_msgs
    std_msgs
    pcl_conversions
  )

  add_executable(sift_detector_node ros/src/sift_detector_node.cpp)
  target_link_libraries(sift_detector_node ar4_core)
  ament_target_dependencies(sift_detector_node rclcpp sensor_msgs cv_bridge vision_msgs)

  find_package(geometry_msgs REQUIRED)
  find_package(std_srvs REQUIRED)
  find_package(message_filters REQUIRED)
  find_package(tf2_ros REQUIRED)
  add_executable(pipeline_node ros/src/pipeline_node.cpp)
  target_link_libraries(pipeline_node ar4_core)
  ament_target_dependencies(pipeline_node rclcpp sensor_msgs geometry_msgs cv_bridge message_filters std_srvs tf2_ros)

  install(TARGETS sift_detector_node pipeline_node DESTINATION lib/${PROJECT_NAME})
  install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

  if(BUILD_TESTING)
    find_package(ament_cmake_gtest REQUIRED)
    macro(ar4_add_test name src)
      ament_add_gtest(${name} ${src})
      target_link_libraries(${name} ar4_core)
    endmacro()

    ar4_add_test(test_sift_detector test/test_sift_detector.cpp)
    target_compile_definitions(test_sift_detector PRIVATE
      AR4_TEMPLATE_DIR="${AR4_TEMPLATE_DIR}")

    ar4_add_test(test_input_validator test/test_input_validator.cpp)
    ar4_add_test(test_preprocessor test/test_preprocessor.cpp)
    ar4_add_test(test_depth_cloud test/test_depth_cloud.cpp)
    target_compile_definitions(test_depth_cloud PRIVATE
      AR4_SAMPLE_DIR="${AR4_SAMPLE_DIR}")

    ar4_add_test(test_model_prep test/test_model_prep.cpp)
    target_compile_definitions(test_model_prep PRIVATE
      AR4_MODEL_PLY="${AR4_MODEL_PLY}")

    ar4_add_test(test_scene_crop test/test_scene_crop.cpp)
    target_compile_definitions(test_scene_crop PRIVATE
      AR4_SAMPLE_DIR="${AR4_SAMPLE_DIR}")

    ar4_add_test(test_init_pose test/test_init_pose.cpp)
    target_compile_definitions(test_init_pose PRIVATE
      AR4_SAMPLE_DIR="${AR4_SAMPLE_DIR}" AR4_MODEL_PLY="${AR4_MODEL_PLY}" AR4_TEMPLATE_DIR="${AR4_TEMPLATE_DIR}")

    ar4_add_test(test_icp_refine test/test_icp_refine.cpp)
    target_compile_definitions(test_icp_refine PRIVATE
      AR4_SAMPLE_DIR="${AR4_SAMPLE_DIR}" AR4_MODEL_PLY="${AR4_MODEL_PLY}")

    ar4_add_test(test_depth_pose test/test_depth_pose.cpp)
    target_compile_definitions(test_depth_pose PRIVATE
      AR4_SAMPLE_DIR="${AR4_SAMPLE_DIR}" AR4_MODEL_PLY="${AR4_MODEL_PLY}")
    ar4_add_test(test_pick_select test/test_pick_select.cpp)
    target_compile_definitions(test_pick_select PRIVATE
      AR4_SAMPLE_DIR="${AR4_SAMPLE_DIR}" AR4_MODEL_PLY="${AR4_MODEL_PLY}")

    ar4_add_test(test_pipeline test/test_pipeline.cpp)
    target_compile_definitions(test_pipeline PRIVATE
      AR4_MODEL_PLY="${AR4_MODEL_PLY}" AR4_TEMPLATE_DIR="${AR4_TEMPLATE_DIR}")
    ar4_add_test(test_ppf_pose test/test_ppf_pose.cpp)
    target_compile_definitions(test_ppf_pose PRIVATE AR4_MODEL_PLY="${AR4_MODEL_PLY}")

    ament_add_gtest(test_ros_cloud test/test_ros_cloud.cpp)
    target_link_libraries(test_ros_cloud ros_cloud)
    ament_target_dependencies(test_ros_cloud sensor_msgs std_msgs)
  endif()
  ament_package()
else()
  enable_testing()
  find_package(GTest REQUIRED)

  macro(ar4_add_test name src)
    add_executable(${name} ${src})
    target_link_libraries(${name} PRIVATE ar4_core GTest::gtest_main)
    add_test(NAME ${name} COMMAND ${name})
  endmacro()

  ar4_add_test(test_sift_detector test/test_sift_detector.cpp)
  target_compile_definitions(test_sift_detector PRIVATE
    AR4_TEMPLATE_DIR="${AR4_TEMPLATE_DIR}")

  ar4_add_test(test_input_validator test/test_input_validator.cpp)
  ar4_add_test(test_preprocessor test/test_preprocessor.cpp)
  ar4_add_test(test_depth_cloud test/test_depth_cloud.cpp)
  target_compile_definitions(test_depth_cloud PRIVATE
    AR4_SAMPLE_DIR="${AR4_SAMPLE_DIR}")

  ar4_add_test(test_model_prep test/test_model_prep.cpp)
  target_compile_definitions(test_model_prep PRIVATE
    AR4_MODEL_PLY="${AR4_MODEL_PLY}")

  ar4_add_test(test_scene_crop test/test_scene_crop.cpp)
  target_compile_definitions(test_scene_crop PRIVATE
    AR4_SAMPLE_DIR="${AR4_SAMPLE_DIR}")

  ar4_add_test(test_init_pose test/test_init_pose.cpp)
  target_compile_definitions(test_init_pose PRIVATE
    AR4_SAMPLE_DIR="${AR4_SAMPLE_DIR}" AR4_MODEL_PLY="${AR4_MODEL_PLY}" AR4_TEMPLATE_DIR="${AR4_TEMPLATE_DIR}")

  ar4_add_test(test_icp_refine test/test_icp_refine.cpp)
  target_compile_definitions(test_icp_refine PRIVATE
    AR4_SAMPLE_DIR="${AR4_SAMPLE_DIR}" AR4_MODEL_PLY="${AR4_MODEL_PLY}")

  ar4_add_test(test_depth_pose test/test_depth_pose.cpp)
  target_compile_definitions(test_depth_pose PRIVATE
    AR4_SAMPLE_DIR="${AR4_SAMPLE_DIR}" AR4_MODEL_PLY="${AR4_MODEL_PLY}")
  ar4_add_test(test_pick_select test/test_pick_select.cpp)
  target_compile_definitions(test_pick_select PRIVATE
    AR4_SAMPLE_DIR="${AR4_SAMPLE_DIR}" AR4_MODEL_PLY="${AR4_MODEL_PLY}")

  ar4_add_test(test_pipeline test/test_pipeline.cpp)
  target_compile_definitions(test_pipeline PRIVATE
    AR4_MODEL_PLY="${AR4_MODEL_PLY}" AR4_TEMPLATE_DIR="${AR4_TEMPLATE_DIR}")
  ar4_add_test(test_ppf_pose test/test_ppf_pose.cpp)
  target_compile_definitions(test_ppf_pose PRIVATE AR4_MODEL_PLY="${AR4_MODEL_PLY}")

  add_executable(ar4_sample_stats tools/sample_stats.cpp)
  target_link_libraries(ar4_sample_stats PRIVATE ar4_core)
  add_executable(ar4_offline tools/ar4_offline.cpp)
  target_link_libraries(ar4_offline PRIVATE ar4_core)
  target_compile_definitions(ar4_offline PRIVATE AR4_TEMPLATE_DIR="${AR4_TEMPLATE_DIR}")
  add_executable(ar4_gen_synth tools/ar4_gen_synth.cpp)
  target_link_libraries(ar4_gen_synth PRIVATE ar4_core)
  target_include_directories(ar4_gen_synth PRIVATE test)
  target_compile_definitions(ar4_gen_synth PRIVATE AR4_TEMPLATE_DIR="${AR4_TEMPLATE_DIR}")
  add_executable(ar4_eval tools/ar4_eval.cpp)
  target_link_libraries(ar4_eval PRIVATE ar4_core)
  target_compile_definitions(ar4_eval PRIVATE AR4_TEMPLATE_DIR="${AR4_TEMPLATE_DIR}")
  add_executable(ar4_replay tools/ar4_replay.cpp)
  target_link_libraries(ar4_replay PRIVATE ar4_core)
endif()
