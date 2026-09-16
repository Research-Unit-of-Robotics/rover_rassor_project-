cmake_minimum_required(VERSION 3.8)
project(livekit_client)

# -----------------------------------------------------------------------------
# 1. Compiler Flags & Standards
# -----------------------------------------------------------------------------
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17) # LiveKit and ROS 2 Jazzy/Humble heavily utilize C++17/20
endif()

if(COMPILER_WARNINGS)
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# -----------------------------------------------------------------------------
# 2. Find ROS 2 Dependencies
# -----------------------------------------------------------------------------
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(rassor_interfaces REQUIRED)

# -----------------------------------------------------------------------------
# 3. Find LiveKit SDK 
# -----------------------------------------------------------------------------
# Allows passing via: colcon build --cmake-args -DLIVEKIT_SDK_ROOT=/path/to/sdk
set(LIVEKIT_SDK_ROOT "" CACHE PATH "Path to the LiveKit SDK root directory")

find_path(LIVEKIT_INCLUDE_DIR
  NAMES livekit/room.h
  HINTS ${LIVEKIT_SDK_ROOT}/include
  PATHS /usr/include /usr/local/include /opt/include
  REQUIRED
)

find_library(LIVEKIT_LIBRARY
  NAMES livekit
  HINTS ${LIVEKIT_SDK_ROOT}/lib ${LIVEKIT_SDK_ROOT}/build/lib
  PATHS /usr/lib /usr/local/lib /opt/lib
  REQUIRED
)

# -----------------------------------------------------------------------------
# 4. Declare Your ROS 2 Node Executable & Component
# -----------------------------------------------------------------------------
add_executable(livekit_node 
  src/latency_manager.cpp
  src/command_dispatcher.cpp
  src/room_delegate.cpp
  src/livekit_twist.cpp
  src/main.cpp
)

# -----------------------------------------------------------------------------
# 5. Link Dependencies
# -----------------------------------------------------------------------------
# Include local headers and LiveKit headers explicitly for this target
target_include_directories(livekit_node PRIVATE 
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  ${LIVEKIT_INCLUDE_DIR}
)

ament_target_dependencies(livekit_node
  rclcpp
  rclcpp_components
  std_msgs
  geometry_msgs
  sensor_msgs
  rassor_interfaces
)

target_link_libraries(livekit_node
  ${LIVEKIT_LIBRARY}
)

# -----------------------------------------------------------------------------
# 6. Install Layout (Crucial for ROS 2 to locate your binary)
# -----------------------------------------------------------------------------
install(TARGETS livekit_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}/
  OPTIONAL
)

# -----------------------------------------------------------------------------
# 7. Ament Package Exporting
# -----------------------------------------------------------------------------
ament_package()