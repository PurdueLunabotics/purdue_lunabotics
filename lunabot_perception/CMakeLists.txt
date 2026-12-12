cmake_minimum_required(VERSION 3.14.4)
project(lunabot_perception)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)
find_package(image_proc REQUIRED)
find_package(rtabmap_util REQUIRED)
find_package(tf2_ros REQUIRED)

find_package(rclcpp REQUIRED)
find_package(realsense2_camera_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(message_filters REQUIRED)
find_package(nlohmann_json REQUIRED)

add_executable(realsense_filter src/realsense_filter_node.cpp)
ament_target_dependencies(realsense_filter rclcpp realsense2_camera_msgs sensor_msgs message_filters)
target_link_libraries(realsense_filter nlohmann_json::nlohmann_json)

# Install launch files
install(DIRECTORY
        launch
        DESTINATION share/${PROJECT_NAME}/)

install(PROGRAMS
  src/crater_generation.py
  src/hough.py
  src/hough_transform.py
  DESTINATION lib/${PROJECT_NAME}
)

# Install C++ files
install(TARGETS
  realsense_filter
  DESTINATION lib/${PROJECT_NAME})

install(PROGRAMS
  scripts/apriltag_combine.py
  scripts/fallback_pointcloud_node.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
