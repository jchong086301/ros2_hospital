#!/usr/bin/env python3

# ==================================================
# Description:
# ROS 2 node that subscribes to '/slam_toolbox/graph_visualization'
# (MarkerArray), extracts the ordered pose-graph node spheres, and
# republishes them as a 'nav_msgs/msg/Path' on '/mapping_path' for
# RViz2 visualization and CSV logging via save_path.py.
#
# Usage:
# ros2 run hospital_robot graph_to_path --ros-args -p use_sim_time:=true
# ==================================================

import rclpy
from rclpy.node import Node
# Imports the MarkerArray message type used by RViz to render collections of 3D shapes
from visualization_msgs.msg import MarkerArray

# Imports the Path message type, which holds an ordered list of poses representing a trajectory
from nav_msgs.msg import Path

# Imports PoseStamped, which pairs a 3D position/orientation with a timestamp and coordinate frame
from geometry_msgs.msg import PoseStamped

# ==================================================
# ROS 2 Node to Convert SLAM Pose-Graph Markers into a Path
# ==================================================
class GraphToPath(Node):

    # Constructor method that runs once when the node is initialized
    def __init__(self):

        # Registers this node on the ROS graph as 'graph_to_path'
        super().__init__('graph_to_path')
        
        # Subscribe to slam_toolbox's pose graph visualization
        self.sub = self.create_subscription(
            MarkerArray,                            # Message type
            '/slam_toolbox/graph_visualization',    # Topic name published by slam_toolbox
            self.callback,                          # Registers the method to execute automatically whenever a new MarkerArray arrives
            10                                      # sets the QoS (Quality of Service) queue depth to buffer up to 10 incoming messages
        )

        # Publishes Path messages to '/mapping_path' for RViz2 and save_path.py
        # Creates a publisher that sends Path messages to '/mapping_path' with a queue depth of 10
        self.pub = self.create_publisher(Path, '/mapping_path', 10)

        # Prints an informational startup message to the console and /rosout log
        self.get_logger().info('graph_to_path started')

    # Callback function triggered on every incoming MarkerArray message ('msg')
    def callback(self, msg: MarkerArray):

        self.get_logger().info(f'got {len(msg.markers)} markers')

        # Instantiates an empty nav_msgs/msg/Path message to populate with graph points
        path = Path()

        # Sets the reference coordinate frame to 'map' so RViz anchors the path to the SLAM map
        path.header.frame_id = 'map'

        # Stamps the Path message with the current ROS clock time
        path.header.stamp = self.get_clock().now().to_msg()

        # Converts each sorted pose-graph sphere into a PoseStamped waypoint
        spheres = [m for m in msg.markers if m.type == m.SPHERE and not m.points]
        spheres.sort(key=lambda m: m.id)

        for m in spheres:
            pose = PoseStamped()
            pose.header = path.header
            pose.pose.position = m.pose.position
            pose.pose.orientation = m.pose.orientation
            path.poses.append(pose)

        # Publishes the populated Path message only if at least one pose was extracted
        if path.poses:
            self.pub.publish(path)


# ==================================================
# Main Entry Point
# ==================================================
def main(args=None):
    rclpy.init(args=args)
    node = GraphToPath()
    try:
        # Keeps the node alive until interrupted (SIGINT / SIGTERM)
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass  # Exits cleanly without printing a traceback on shutdown
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

# Standard Python idiom ensuring main() runs only when executed directly (not when imported)
if __name__ == '__main__':

    # Calls the main() function to start the node
    main()