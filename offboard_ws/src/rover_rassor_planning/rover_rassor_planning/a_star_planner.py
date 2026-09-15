#!/usr/bin/env python3 
import rclpy 
from rclpy.qos import QoSProfile, DurabilityPolicy
from rclpy.node import Node 
from nav_msgs.msg import OccupancyGrid, Path 
from geometry_msgs.msg import PoseStamped, Pose 
from tf2_ros import Buffer, TransformListener, LookupException 

from queue import PriorityQueue

class GraphNode:
    def __init__(self, x, y, cost=0, heuristic=0, prev=None):
        self.x = x 
        self.y = y
        self.cost = cost 
        self.heuristic = heuristic 
        self.prev = prev 

    def __lt__(self, other):
        return (self.cost + self.heuristic) < (other.cost + self.heuristic)

    def __eq__(self, other): 
        return self.x == other.x and self.y == other.y 

    def __hash__(self): 
        return hash((self.x, self.y))

    def __add__(self, other): 
        return GraphNode(self.x + other[0], self.y + other[1])
        


class AStarPlanner(Node): 
    def __init__(self):
        super().__init__("a_star_node")

        #Configure the durability policy to ensure correct map readings 
        map_qos = QoSProfile(depth=10)
        map_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL 

        #Subscriber to the map topic 
        self.map_sub = self.create_subscription(OccupancyGrid, "/costmap", self.map_callback, map_qos)
        self.pose_sub = self.create_subscription(PoseStamped, "/goal_pose", self.goal_callback, 10)

        #publish the path calculated with dijkstra algorithm 
        self.path_pub = self.create_publisher(Path, "/a_star/path", 10)
        self.map_pub = self.create_publisher(OccupancyGrid, "/a_star/visited_map", 10)

        self.map_ = None 
        self.visited_map_ = OccupancyGrid()

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

    def map_callback(self, map_msg: OccupancyGrid):
        self.map_ = map_msg
        self.visited_map_.header.frame_id = map_msg.header.frame_id
        self.visited_map_.info = map_msg.info
        self.visited_map_.data = [-1] * (map_msg.info.height * map_msg.info.width)

    def goal_callback(self, pose: PoseStamped):
        if self.map_ is None: 
            self.get_logger().error("No map received!")
            return 

        self.visited_map_.data = [-1] * (self.map_.info.height * self.map_.info.width)
        try:
            map_to_base_tf = self.tf_buffer.lookup_transform(self.map_.header.frame_id, "base_footprint", rclpy.time.Time())
        except LookupException:
            self.get_logger().error("Could not transform from map to base_footprint")
            return 
        
        map_to_base_pose = Pose()
        map_to_base_pose.position.x = map_to_base_tf.transform.translation.x 
        map_to_base_pose.position.y = map_to_base_tf.transform.translation.y
        map_to_base_pose.orientation = map_to_base_tf.transform.rotation

        path = self.plan(map_to_base_pose, pose.pose)

        if path.poses:
            self.get_logger().info("Shortest path found")
            self.path_pub.publish(path)
        else:
            self.get_logger().warn("No path found to the goal")

    def plan(self, start, goal):
        explore_directions = [(-1, 0), (1,0), (0,1), (0, -1)]
        pending_nodes = PriorityQueue()
        visited_nodes = set()
        start_node = self.world_to_grid(start)
        goal_node = self.world_to_grid(goal)
        start_node.heuristic = self.manhattan_distance(start_node, goal_node)

        pending_nodes.put(start_node)

        while not pending_nodes.empty() and rclpy.ok():
            active_node = pending_nodes.get()

            if active_node == self.world_to_grid(goal):
                break 

            for dir_x, dir_y in explore_directions:
                new_node: GraphNode =active_node + (dir_x, dir_y)
                if self.pose_on_map(new_node) and new_node not in visited_nodes:
                    cell_idx = self.pose_to_cell(new_node)
                    # Allow free (0) and unexplored (-1) space, but avoid obstacles (> 50)
                    if self.map_.data[cell_idx] != -1 and self.map_.data[cell_idx] < 99:
                        new_node.cost = active_node.cost + self.map_.data[cell_idx]
                        new_node.heuristic = self.manhattan_distance(new_node, goal_node)
                        new_node.prev = active_node
                        pending_nodes.put(new_node)
                        visited_nodes.add(new_node)

            self.visited_map_.data[self.pose_to_cell(active_node)] = -106
            self.map_pub.publish(self.visited_map_)

        path = Path()
        path.header.frame_id = self.map_.header.frame_id
        while active_node and active_node.prev and rclpy.ok():
            last_pose: Pose = self.grid_to_world(active_node)
            last_pose_stamped = PoseStamped()
            last_pose_stamped.header.frame_id = self.map_.header.frame_id
            last_pose_stamped.pose = last_pose 
            path.poses.append(last_pose_stamped)
            active_node = active_node.prev 

        path.poses.reverse()
        return path 

    def grid_to_world(self, node: GraphNode) -> Pose:
        pose = Pose()
        pose.position.x = node.x * self.map_.info.resolution + self.map_.info.origin.position.x 
        pose.position.y = node.y * self.map_.info.resolution + self.map_.info.origin.position.y 
        return pose 

    def world_to_grid(self, pose: Pose) -> GraphNode:
        grid_x = int((pose.position.x - self.map_.info.origin.position.x) / self.map_.info.resolution)
        grid_y = int((pose.position.y - self.map_.info.origin.position.y) / self.map_.info.resolution)
        return GraphNode(grid_x, grid_y)

    def pose_on_map(self, node: GraphNode):
        return 0 <= node.x < self.map_.info.width and 0 <= node.y < self.map_.info.height

    def pose_to_cell(self, node: GraphNode):
        return node.y * self.map_.info.width + node.x

    def manhattan_distance(self, node: GraphNode, goal_node: GraphNode):
        return abs(node.x - goal_node.x) + abs(node.y - goal_node.y)

def main():
    rclpy.init()
    node = AStarPlanner()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == "__main__":
    main()
