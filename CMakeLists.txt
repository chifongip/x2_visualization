cmake_minimum_required(VERSION 3.22)
project(x2_visualization)

find_package(ament_cmake REQUIRED)
find_package(PCL REQUIRED COMPONENTS common filters io)
find_package(nav_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

add_executable(static_pcd_publisher src/static_pcd_publisher.cpp)
target_compile_features(static_pcd_publisher PUBLIC cxx_std_17)
target_compile_options(static_pcd_publisher PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(static_pcd_publisher SYSTEM PRIVATE ${PCL_INCLUDE_DIRS})
target_link_libraries(static_pcd_publisher ${PCL_LIBRARIES})
ament_target_dependencies(static_pcd_publisher
  pcl_conversions
  rclcpp
  sensor_msgs
)

add_executable(occupancy_grid_z_offset src/occupancy_grid_z_offset.cpp)
target_compile_features(occupancy_grid_z_offset PUBLIC cxx_std_17)
target_compile_options(occupancy_grid_z_offset PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(occupancy_grid_z_offset
  nav_msgs
  rclcpp
)

install(TARGETS
  occupancy_grid_z_offset
  static_pcd_publisher
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY launch rviz DESTINATION share/${PROJECT_NAME})
install(FILES README.md DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)

  ament_add_pytest_test(test_remote_visualization_config test/test_remote_visualization_config.py)
  add_launch_test(test/test_occupancy_grid_z_offset.launch.py TIMEOUT 30)
  add_launch_test(test/test_static_pcd_publisher.launch.py TIMEOUT 30)
endif()

ament_package()
