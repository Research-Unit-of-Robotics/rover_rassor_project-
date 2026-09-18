cmake_minimum_required(VERSION 3.8)
project(rover_rassor_livekit)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)

add_executable(lk_bridge_node src/lk_bridge_node.cpp)

# 1. Point to your specific SDK folders
target_include_directories(lk_bridge_node PRIVATE 
    "$ENV{LIVEKIT_SDK_PATH}/include"
    "$ENV{DOTENV_PATH}/include"
)

# 2. Point to the folder containing liblivekit.so
target_link_directories(lk_bridge_node PRIVATE "$ENV{LIVEKIT_BUILD_PATH}/lib")

# 3. Standard ROS 2 dependencies
ament_target_dependencies(lk_bridge_node rclcpp geometry_msgs)

# 4. Link the external binaries
target_link_libraries(lk_bridge_node 
  livekit 
  pthread
)

install(TARGETS lk_bridge_node DESTINATION lib/${PROJECT_NAME})

install(PROGRAMS
  scripts/depth_receiver_pc.py
  DESTINATION lib/${PROJECT_NAME}
)
ament_package()