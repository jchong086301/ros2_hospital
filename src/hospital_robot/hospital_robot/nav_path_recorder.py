#!/usr/bin/env python3

# ==================================================
# Description:
# ROS 2 node that tracks the robot's real-time pose in the 'map' frame
# (via TF2: map -> base_footprint) during navigation runs, publishes the
# live trajectory to '/nav_path' for RViz2 visualization, and logs (x, y)
# waypoints to a CSV file whenever the robot moves >= 5 cm.
#
# Usage:
# ros2 run hospital_robot nav_path_recorder \
#   --ros-args -p use_sim_time:=true \
#   -p out_file:=/ros2_ws_2/experiments/Navigation_Baseline/N1_M1/nav_path.csv
# ==================================================

# Imports ROS 2 Python client library and Node base class
import rclpy
from rclpy.node import Node

# Imports ROS 2 message types for publishing a 2D path in RViz (/nav_path)
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped

# Imports TF2 transform listener (to read map -> base_footprint) and standard math/CSV/OS libraries
import tf2_ros, math, csv, os

# ==================================================
# ROS 2 Node to Record & Publish Robot Navigation Trajectory
# ==================================================
class NavPathRecorder(Node):
    def __init__(self):
        # Initializes the ROS 2 node named 'nav_path_recorder'
        super().__init__('nav_path_recorder')

        # ------------------------------------------
        # A. Parameters & CSV File Setup
        # ------------------------------------------
        # Declares the 'out_file' ROS parameter (overridden via -p out_file:=... in send_mission.py)
        self.declare_parameter('out_file', '/tmp/nav_path.csv')
        self.out_file = self.get_parameter('out_file').value

        # Creates the parent output directory if missing and initializes the CSV with column headers
        os.makedirs(os.path.dirname(self.out_file), exist_ok=True)
        with open(self.out_file, 'w', newline='') as f:
            csv.writer(f).writerow(['x', 'y'])

        # ------------------------------------------
        # B. Publisher, TF2 Listener & Path State
        # ------------------------------------------
        # Creates a publisher on '/nav_path' so to visualize the live trajectory in RViz2
        self.pub = self.create_publisher(Path, '/nav_path', 10)

        # Initializes TF2 buffer and listener to query the robot's position in the 'map' frame
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # Initializes an empty nav_msgs/Path message anchored to the 'map' frame
        self.path = Path()
        self.path.header.frame_id = 'map'

        # Tracks the last recorded (x, y) coordinates so duplicate stationary points aren't logged
        self.last_x = None
        self.last_y = None

        # Runs the tick() callback every 0.5 seconds (2 Hz)
        self.create_timer(0.5, self.tick)

    # ----------------------------------------------
    # C. Periodic Transform Lookup & Logging Callback
    # ----------------------------------------------
    def tick(self):
        # Queries the latest transform from 'map' to 'base_footprint' (returns early if TF isn't ready yet)
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_footprint', rclpy.time.Time())
        except Exception:
            return

        # Extracts the robot's current X and Y position in meters
        x, y = t.transform.translation.x, t.transform.translation.y

         # Filters out noise/stationary jitter: skips recording unless the robot moved at least 5 cm (0.05 m)
        if self.last_x is not None and math.hypot(x-self.last_x, y-self.last_y) < 0.05:
            return

        # Builds a PoseStamped from the current TF transform and appends it to the Path message
        pose = PoseStamped()
        pose.header = t.header
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.orientation = t.transform.rotation
        self.path.poses.append(pose)

        # Updates the Path timestamp and publishes it to '/nav_path' (for RViz and rosbag)
        self.path.header.stamp = t.header.stamp
        self.pub.publish(self.path)

        # Updates last recorded position
        self.last_x, self.last_y = x, y

        # Appends only the newest (x, y) row to the CSV file (fast and safe against mid-write interrupts)
        with open(self.out_file, 'a', newline='') as f:
            csv.writer(f).writerow([x, y])

# ==================================================
# Main Entry Point
# ==================================================
def main():
    rclpy.init()
    node = NavPathRecorder()
    try:
        # Keeps the node spinning until send_mission.py sends SIGINT (Ctrl+C)
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass  # Exits cleanly without printing a traceback when stopped by SIGINT

    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()