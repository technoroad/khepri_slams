cmake_minimum_required(VERSION 3.8)
project(khepri_driver)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
# find dependencies
find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

ament_auto_add_library(khepri_driver SHARED 
  src/khepri_driver.cpp src/khepri_driver_send_cmds.cpp src/serial.cpp
)

# Causes the visibility macros to use dllexport rather than dllimport,
# which is appropriate when building the dll but not consuming it.
target_compile_definitions(khepri_driver PRIVATE "khepri_DRIVER_BUILDING_LIBRARY")

ament_auto_add_executable(khepri_driver_node src/khepri_driver_node.cpp)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}/
)

ament_auto_package(USE_SCOPED_HEADER_INSTALL_DIR)
