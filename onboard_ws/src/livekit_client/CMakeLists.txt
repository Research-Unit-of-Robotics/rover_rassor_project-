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

# -----------------------------------------------------------------------------
# 3. Find LiveKit SDK, Protobuf & LZ4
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

# Include the local protobuf build script you just created
include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/protobuf.cmake)

# Find LZ4 and optional Zstandard
find_package(PkgConfig REQUIRED)
pkg_check_modules(LZ4 REQUIRED liblz4)
pkg_check_modules(ZSTD QUIET libzstd)

# -----------------------------------------------------------------------------
# Protobuf Code Generation
# -----------------------------------------------------------------------------
set(PROTO_GEN_DIR ${CMAKE_CURRENT_BINARY_DIR}/proto_gen)
file(MAKE_DIRECTORY ${PROTO_GEN_DIR})

set(ROVER_PROTO ${CMAKE_CURRENT_SOURCE_DIR}/proto/rover_payload.proto)
set(ROVER_PROTO_HDR ${PROTO_GEN_DIR}/rover_payload.pb.h)
set(ROVER_PROTO_SRC ${PROTO_GEN_DIR}/rover_payload.pb.cc)

add_custom_command(
  OUTPUT ${ROVER_PROTO_SRC} ${ROVER_PROTO_HDR}
  COMMAND ${Protobuf_PROTOC_EXECUTABLE}
    --proto_path=${CMAKE_CURRENT_SOURCE_DIR}/proto
    --cpp_out=${PROTO_GEN_DIR}
    ${ROVER_PROTO}
  DEPENDS ${ROVER_PROTO}
  COMMENT "Generating C++ files for rover_payload.proto"
)

add_custom_target(generate_rover_proto DEPENDS ${ROVER_PROTO_SRC} ${ROVER_PROTO_HDR})
if(TARGET protobuf::protoc)
  add_dependencies(generate_rover_proto protobuf::protoc)
endif()

# -----------------------------------------------------------------------------
# 4. Declare Your ROS 2 Component (Shared Library)
# -----------------------------------------------------------------------------
add_library(livekit_component SHARED 
  src/command_dispatcher.cpp
  src/room_delegate.cpp
  src/livekit_twist.cpp
  ${ROVER_PROTO_SRC}
)
add_dependencies(livekit_component generate_rover_proto)

# -----------------------------------------------------------------------------
# 5. Link Dependencies
# -----------------------------------------------------------------------------
target_include_directories(livekit_component PRIVATE 
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${PROTO_GEN_DIR}>
  ${LIVEKIT_INCLUDE_DIR}
  ${Protobuf_INCLUDE_DIRS}
  ${LZ4_INCLUDE_DIRS}
  ${ZSTD_INCLUDE_DIRS}
)

ament_target_dependencies(livekit_component
  rclcpp
  rclcpp_components
  std_msgs
  geometry_msgs
  sensor_msgs
)

target_link_libraries(livekit_component
  ${LIVEKIT_LIBRARY}
  protobuf::libprotobuf    
  ${LZ4_LIBRARIES}
)

if(ZSTD_FOUND)
  target_compile_definitions(livekit_component PRIVATE LIVEKIT_CLIENT_HAS_ZSTD=1)
  target_link_libraries(livekit_component ${ZSTD_LIBRARIES})
endif()

# -----------------------------------------------------------------------------
# 6. Register Component & Install
# -----------------------------------------------------------------------------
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
  DESTINATION lib/${PROJECT_NAME}  
)

# -----------------------------------------------------------------------------
# 7. Ament Package Exporting
# -----------------------------------------------------------------------------
ament_package()