cmake_minimum_required(VERSION 3.8)
project(rover_rassor_firmware)

# 1. Standard Compiler Flags (Keep these if you plan to add C++ later)
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 2. Find Build Tools
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
# Removed find_package(rclpy) - it's not a CMake package

# 3. Install the Python module
# This allows you to 'import unipolitov4_firmware' in your scripts
ament_python_install_package(${PROJECT_NAME})

# 4. Install the Scripts as Executables
install(PROGRAMS
  ${PROJECT_NAME}/rassor_bridge.py
  DESTINATION lib/${PROJECT_NAME}
)

# 5. Testing Logic
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

# 6. Ament Package (This MUST be last)
ament_package()