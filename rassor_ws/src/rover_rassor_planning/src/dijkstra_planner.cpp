#include <algorithm>
#include <chrono>
#include <limits>
#include <memory>
#include <queue>
#include <string>
#include <vector>

#include "rover_rassor_planning/dijkstra_planner.hpp"
#include "rmw/qos_profiles.h"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace rover_rassor_planning
{

void DijkstraPlanner::configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, 
    std::string name, 
    std::shared_ptr<tf2_ros::Buffer> tf, 
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
    node_ = parent.lock(); 
    name_ = name; 
    tf_ = tf; 
    costmap_ = costmap_ros->getCostmap(); 
    global_frame_ = costmap_ros->getGlobalFrameID(); 

    // Corrected action type namespace spelling
    smooth_client_ = rclcpp_action::create_client<nav2_msgs::action::SmoothPath>(node_, "smooth_path");
    
    if(!smooth_client_->wait_for_action_server(std::chrono::seconds(3))){
        // Added missing trailing semicolon
        RCLCPP_ERROR(node_->get_logger(), "Action server not available after waiting");
    }
}

void DijkstraPlanner::cleanup()
{
    RCLCPP_INFO(node_->get_logger(), "Cleaning up plugin %s of type DijkstraPlanner", name_.c_str());
    smooth_client_.reset();
}

void DijkstraPlanner::activate()
{
    RCLCPP_INFO(node_->get_logger(), "Activating plugin %s of type DijkstraPlanner", name_.c_str());
} 

void DijkstraPlanner::deactivate()
{
    RCLCPP_INFO(node_->get_logger(), "Deactivating plugin %s of type DijkstraPlanner", name_.c_str());
} 

nav_msgs::msg::Path DijkstraPlanner::createPlan(
    const geometry_msgs::msg::PoseStamped & start, 
    const geometry_msgs::msg::PoseStamped & goal,
    std::function<bool()> cancel_checker)
{
    nav_msgs::msg::Path path;
    path.header.frame_id = global_frame_;
    path.header.stamp = node_->now();

    // Directions: Left, Right, Down, Up
    std::vector<std::pair<int, int>> explore_directions = {
        {-1, 0}, {1, 0}, {0, -1}, {0, 1}
    };

    GraphNode start_node = worldToGrid(start.pose);
    GraphNode goal_node = worldToGrid(goal.pose);

    // Sanity bounds check
    if (!poseOnMap(start_node) || !poseOnMap(goal_node)) {
        RCLCPP_WARN(node_->get_logger(), "Start or Goal pose is outside the costmap bounds.");
        return path;
    }

    std::priority_queue<GraphNode, std::vector<GraphNode>, std::greater<GraphNode>> pending_nodes;
    
    // O(1) visited tracking via 1D cell index
    unsigned int total_cells = costmap_->getSizeInCellsX() * costmap_->getSizeInCellsY();
    std::vector<bool> visited(total_cells, false);

    pending_nodes.push(start_node);
    visited[poseToCell(start_node)] = true;

    GraphNode active_node;
    bool goal_reached = false;

    while (!pending_nodes.empty() && rclcpp::ok()) {
        // Check for navigation preemption/cancellation requests
        if (cancel_checker && cancel_checker()) {
            RCLCPP_INFO(node_->get_logger(), "Path planning cancelled.");
            return path;
        }

        active_node = pending_nodes.top();
        pending_nodes.pop();

        // Goal reached check
        if (active_node.x == goal_node.x && active_node.y == goal_node.y) {
            goal_reached = true;
            break;
        }

        // Explore neighbors
        for (const auto & dir : explore_directions) {
            GraphNode new_node = active_node + dir;

            if (poseOnMap(new_node)) {
                unsigned int cell_idx = poseToCell(new_node);
                
                // Allow traversal if not visited and cell cost is below lethal threshold
                if (!visited[cell_idx] && costmap_->getCost(new_node.x, new_node.y) < nav2_costmap_2d::LETHAL_OBSTACLE) {
                    visited[cell_idx] = true;
                    new_node.cost = active_node.cost + 1 + costmap_->getCost(new_node.x, new_node.y);
                    new_node.prev = std::make_shared<GraphNode>(active_node);
                    pending_nodes.push(new_node);
                }
            }
        }
    }

    if (!goal_reached) {
        RCLCPP_WARN(node_->get_logger(), "Failed to find a valid path to goal.");
        return path;
    }

    // Backtrack path nodes from goal to start
    while (active_node.prev && rclcpp::ok()) {
        geometry_msgs::msg::PoseStamped pose_stamped;
        pose_stamped.header.frame_id = global_frame_;
        pose_stamped.header.stamp = node_->now();
        pose_stamped.pose = gridToWorld(active_node);
        path.poses.push_back(pose_stamped);
        
        active_node = *active_node.prev;
    }

    // Include the original start pose
    geometry_msgs::msg::PoseStamped start_stamped;
    start_stamped.header.frame_id = global_frame_;
    start_stamped.header.stamp = node_->now();
    start_stamped.pose = gridToWorld(active_node);
    path.poses.push_back(start_stamped);

    // Reverse path back to start -> goal order
    std::reverse(path.poses.begin(), path.poses.end());

    // Optional Path Smoothing Request
    if (smooth_client_ && smooth_client_->action_server_is_ready()) {
        nav2_msgs::action::SmoothPath::Goal path_smooth;
        path_smooth.path = path;
        path_smooth.check_for_collisions = false; 
        path_smooth.smoother_id = "simple_smoother";
        path_smooth.max_smoothing_duration = rclcpp::Duration::from_seconds(3.0);

        auto future = smooth_client_->async_send_goal(path_smooth); 
        if (future.wait_for(std::chrono::seconds(3)) == std::future_status::ready) {
            auto goal_handle = future.get();
            if (goal_handle) {
                auto result_future = smooth_client_->async_get_result(goal_handle); 
                if (result_future.wait_for(std::chrono::seconds(3)) == std::future_status::ready) {
                    auto result_path = result_future.get();
                    if (result_path.code == rclcpp_action::ResultCode::SUCCEEDED) {
                        path = result_path.result->path; 
                    }
                }
            }
        }
    }

    return path;
}

bool DijkstraPlanner::poseOnMap(const GraphNode & node)
{
    return node.x >= 0 && node.x < static_cast<int>(costmap_->getSizeInCellsX()) &&
           node.y >= 0 && node.y < static_cast<int>(costmap_->getSizeInCellsY());
}

GraphNode DijkstraPlanner::worldToGrid(const geometry_msgs::msg::Pose & pose)
{
    int grid_x = static_cast<int>((pose.position.x - costmap_->getOriginX()) / costmap_->getResolution());
    int grid_y = static_cast<int>((pose.position.y - costmap_->getOriginY()) / costmap_->getResolution());
    return GraphNode(grid_x, grid_y);
}

geometry_msgs::msg::Pose DijkstraPlanner::gridToWorld(const GraphNode & node)
{
    geometry_msgs::msg::Pose pose;
    pose.position.x = node.x * costmap_->getResolution() + costmap_->getOriginX();
    pose.position.y = node.y * costmap_->getResolution() + costmap_->getOriginY();
    pose.orientation.w = 1.0; // Default identity orientation
    return pose;
}

unsigned int DijkstraPlanner::poseToCell(const GraphNode & node)
{
    return static_cast<unsigned int>(costmap_->getSizeInCellsX() * node.y + node.x);
}

}  // namespace rover_rassor_planning

PLUGINLIB_EXPORT_CLASS(rover_rassor_planning::DijkstraPlanner, nav2_core::GlobalPlanner)