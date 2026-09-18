cmake_minimum_required(VERSION 3.8)
project(livekit_client)

# -----------------------------------------------------------------------------
# 1. Compiler Flags & Standards
# -----------------------------------------------------------------------------
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17) 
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
# 4. Declare Your ROS 2 Component (Shared Library)
# -----------------------------------------------------------------------------
# Notice: add_library with SHARED, and src/main.cpp is REMOVED
add_library(livekit_component SHARED 
  src/latency_manager.cpp
  src/command_dispatcher.cpp
  src/room_delegate.cpp
  src/livekit_twist.cpp
)

# -----------------------------------------------------------------------------
# 5. Link Dependencies
# -----------------------------------------------------------------------------
target_include_directories(livekit_component PRIVATE 
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  ${LIVEKIT_INCLUDE_DIR}
)

ament_target_dependencies(livekit_component
  rclcpp
  rclcpp_components
  std_msgs
  geometry_msgs
  sensor_msgs
  rassor_interfaces
)

target_link_libraries(livekit_component
  ${LIVEKIT_LIBRARY}
)

# -----------------------------------------------------------------------------
# 6. Register Component & Install
# -----------------------------------------------------------------------------
# This registers the plugin in the ament index and auto-generates the executable
rclcpp_components_register_node(livekit_component
  PLUGIN "LivekitTwist"      
  EXECUTABLE livekit_node    
)

# Install the shared library
install(TARGETS livekit_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}/
  OPTIONAL
)

install(PROGRAMS
  scripts/depth_publisher_pi.py
  DESTINATION lib/${PROJECT_NAME}  
)

# -----------------------------------------------------------------------------
# 7. Ament Package Exporting
# -----------------------------------------------------------------------------
ament_package()