cmake_minimum_required(VERSION 3.8)
project(go2_mapping_analysis)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(octomap REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosbag2_cpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

add_executable(go2_stability_observation_extractor
  src/stability_observation_extractor.cpp
)
target_include_directories(go2_stability_observation_extractor PRIVATE
  ${OCTOMAP_INCLUDE_DIRS}
)
ament_target_dependencies(go2_stability_observation_extractor
  rclcpp
  rosbag2_cpp
  sensor_msgs
  std_msgs
)
target_link_libraries(go2_stability_observation_extractor
  Eigen3::Eigen
  nlohmann_json::nlohmann_json
  ${OCTOMAP_LIBRARIES}
)

install(TARGETS go2_stability_observation_extractor
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
