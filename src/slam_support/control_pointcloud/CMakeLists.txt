cmake_minimum_required(VERSION 3.5)

project(control_pointcloud)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclpy REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(pcl_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_sensor_msgs REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(tf2_ros REQUIRED)

find_package(ament_cmake_python REQUIRED)
find_package(rclpy REQUIRED)

include_directories(
  include/control_pointcloud
  ${PCL_INCLUDE_DIRS}
)

add_executable(publishPCD_node src/publishPCD.cpp)
ament_target_dependencies(publishPCD_node rclcpp rclpy sensor_msgs pcl_conversions tf2 tf2_ros tf2_eigen tf2_sensor_msgs tf2_geometry_msgs)
target_link_libraries(publishPCD_node ${PCL_LIBRARIES})

add_executable(convert_pc_node src/convert_pc.cpp)
ament_target_dependencies(convert_pc_node rclcpp rclpy sensor_msgs pcl_conversions tf2 tf2_ros tf2_eigen tf2_sensor_msgs tf2_geometry_msgs)
target_link_libraries(convert_pc_node ${PCL_LIBRARIES})

add_executable(voxel_grid_filter_node src/voxel_grid_filter.cpp)
ament_target_dependencies(voxel_grid_filter_node rclcpp rclpy sensor_msgs pcl_conversions)
target_link_libraries(voxel_grid_filter_node ${PCL_LIBRARIES})
#-- for Python
ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS
${PROJECT_NAME}/__init__.py
${PROJECT_NAME}/pc2map.py
  ${PROJECT_NAME}/utils.py
  DESTINATION lib/${PROJECT_NAME}
)
#--- end Python

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}/
)

install(TARGETS
  publishPCD_node
  convert_pc_node
  voxel_grid_filter_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_export_include_directories(include)

ament_package()

