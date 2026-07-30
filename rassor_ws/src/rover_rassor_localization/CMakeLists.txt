cmake_minimum_required(VERSION 3.8)
project(rover_rassor_localization)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 1. Group dependencies cleanly
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclpy REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

# 2. Install Python package source files
ament_python_install_package(${PROJECT_NAME})

# 3. Install executable scripts (make sure these have a shebang: #!/usr/bin/env python3)
install(PROGRAMS
  ${PROJECT_NAME}/kalman_filter.py
  DESTINATION lib/${PROJECT_NAME}
)

# 4. Install launch folder (Your part is correct, but adding a trailing slash is best practice)
install(
  DIRECTORY launch/ rviz/
  DESTINATION share/${PROJECT_NAME}/launch
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

# 5. CRITICAL: Register the Python package hooks before closing out
ament_package()