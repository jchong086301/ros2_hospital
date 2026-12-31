#!/usr/bin/env python3
# ==================================================
# Description:
# ROS 2 node that subscribes to '/mapping_path' (published by graph_to_path)
# during SLAM mapping runs and saves the latest loop-closed (x, y) robot
# trajectory into a CSV file (mapping_path.csv).
#
# Usage:
# ros2 run hospital_robot save_path \
#   --ros-args -p use_sim_time:=true \
#   -p out_file:=/ros2_ws_2/experiments/Mapping/M1/mapping_path.csv
# ==================================================

# Imports ROS 2 Python client library, Node base class, Path message type, and CSV/OS utilities
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Path
import csv, os

class SavePath(Node):
    def __init__(self):
        # Initializes the ROS 2 node named 'save_path'
        super().__init__('save_path')

        # Declares the 'out_file' ROS parameter (overridden by -p out_file:=... in run_mapping.py)
        self.declare_parameter('out_file', '/tmp/mapping_path.csv')
        self.out_file = self.get_parameter('out_file').value

        # Subscribes to '/mapping_path' and triggers cb() every time a new Path message arrives
        self.create_subscription(Path, '/mapping_path', self.cb, 10)
        self.get_logger().info(f'Saving /mapping_path to {self.out_file}')

    # Callback triggered whenever '/mapping_path' publishes an updated trajectory
    def cb(self, msg: Path):
        # Ensures the target output directory exists
        os.makedirs(os.path.dirname(self.out_file), exist_ok=True)

        # Overwrites ('w') the entire CSV on each update because SLAM loop closure retroactively refines past poses
        with open(self.out_file, 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['x', 'y'])  # Writes CSV column headers
            for p in msg.poses:     # Writes every (x, y) pose in the updated SLAM graph
                w.writerow([p.pose.position.x, p.pose.position.y])

# ==================================================
# Main Entry Point
# ==================================================
def main():
    rclpy.init()
    node = SavePath()
    try:
        # Keeps the node listening until run_mapping.py sends SIGINT (Ctrl+C)
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass  # Exits cleanly without printing a traceback when stopped by SIGINT
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()