#!/usr/bin/env python3
# ==================================================
# Description:
# ROS 2 LiDAR obstacle detector for RViz2 visualization.
# 1. Subscribes to /map to ignore known map layout (walls, furnitures, carts,etc)
# 2. Converts 2D LiDAR (/scan) points within 3.5 m into the fixed 'map' frame via TF2
#    and keeps only points sitting on confirmed known free area.
# 3. Groups adjacent points on known free area (< 0.20 m apart) into contiguous clusters
#    (requiring >= 3 rays to filter out single-ray noise while detecting obstacles early).
# 4. Publishes a orange marker and "OBSTACLE" text label
#    for the closest obstacle on '/obstacle_marker'.
#
# Usage:
# python3 /ros2_ws_2/src/hospital_robot/hospital_robot/lidar_tracker.py --ros-args -p use_sim_time:=true
# ==================================================

# Imports ROS 2 Python client, Node base class, clean shutdown exception, QoS policies, and math utilities
import rclpy, math
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy

# Imports ROS 2 message types for LiDAR scans, 2D occupancy map grids, and RViz 3D visualization markers
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import OccupancyGrid
from visualization_msgs.msg import MarkerArray, Marker

# Imports TF2 transform buffer and listener to convert local LiDAR rays into fixed 'map' coordinates
import tf2_ros

# ==================================================
# ROS 2 Node for LiDAR Obstacle Detection
# ==================================================
class LidarTracker(Node):

    def __init__(self):
        # Registers node on as 'lidar_tracker'
        super().__init__('lidar_tracker')

        # ------------------------------------------
        # A. Subscribers, Publishers & TF2 Setup
        # ------------------------------------------
        # Configures Transient Local QoS so /map is received immediately even if published before startup
        map_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE
        )

        # Subscribes to the saved hospital occupancy map (/map) to filter out known layouts (walls, beds, furtinutes, etc)
        # executes the function map_db() anytime a message arrives
        self.sub_map = self.create_subscription(OccupancyGrid, '/map', self.map_cb, map_qos)

        # Subscribes to the TurtleBot3's 360-degree LaserScan topic
        self.sub_scan = self.create_subscription(LaserScan, '/scan', self.scan_cb, 10)

        # Publishes the green cylinder marker and "OBSTACLE" text label to RViz2 (/obstacle_marker)
        self.pub_markers = self.create_publisher(MarkerArray, '/obstacle_marker', 10)

        # Initializes TF2 buffer and listener to look up 'map' -> 'base_scan' transforms
        # Lidar scans are in robot local frame (base_scan), must convert into map coordinates from tf
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # Stores the received OccupancyGrid message
        self.map_msg = None
        self.get_logger().info('LidarTracker active on /obstacle_marker')

    # ----------------------------------------------
    # B. Occupancy Map Callback & Free Area Filter
    # ----------------------------------------------
    # Saves the static occupancy map once received
    def map_cb(self, msg: OccupancyGrid):
        self.map_msg = msg

    # Filter the map-frame lidar hit coordinates (mx, my) received by comparing with saved map value
    # Only keep points that hits on free area that are not from saved map, points on known layout are ignored
    # Checks whether the area around the lidar points (about 25 cm) are free
    # If only single cell is checked, edges might be misclassfied as free
    def is_known_free_area(self, mx, my):
        if self.map_msg is None:
            return False  # Cannot filter until /map has been received

        # Extracts map resolution, origin, dimensions, and occupancy array
        # Convert world coordinates into map grid index for checking
        res = self.map_msg.info.resolution  # 0.05m per cell
        gx = int((mx - self.map_msg.info.origin.position.x) / res)
        gy = int((my - self.map_msg.info.origin.position.y) / res)
        w, h = self.map_msg.info.width, self.map_msg.info.height

        # Border check: Ignores points that are on the outer border of the map image
        if not (5 <= gx < w - 5 and 5 <= gy < h - 5):
            return False

        # Occupancy value check, integer represents probability
        # values under 0 = unknown grey areas, values more than 25 = occupied/high-cost/inflated
        # dx, dy forms 11 x 11 grid (-5 to 5) for checking
        for dx in range(-5, 6):
            for dy in range(-5, 6):
                val = self.map_msg.data[(gy + dy) * w + (gx + dx)]  # Get value of the grid
                if val < 0 or val > 25:
                    return False  # Point belongs to non-free area
        return True # only returns true if all 121 cells are free (value = 0 to 25)

    # ----------------------------------------------
    # C. Main LiDAR Scan Processing Callback (~10 Hz)
    # ----------------------------------------------
    # This fucntion executes every time a LaserScan message is received
    def scan_cb(self, msg: LaserScan):
        # 1. Look up the robot's live pose in the fixed 'map' frame via TF2
        try:
            # get tf which contains robot position and orientation in map frame
            tf = self.tf_buffer.lookup_transform('map', msg.header.frame_id, rclpy.time.Time())
        except Exception:
            return  # Skips scan if TF tree is not ready yet

        # Extracts robot's current x, y position, quaternion orientation to 2D yaw angle (map frame)
        rx, ry = tf.transform.translation.x, tf.transform.translation.y
        q = tf.transform.rotation   # (x, y, z, w)
        ryaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))   # rotation of z axis
        cos_y, sin_y = math.cos(ryaw), math.sin(ryaw)

        # 2. Project LiDAR hits within 3.5 m into 'map' coordinates and keep ONLY points that lies on known free area
        pts = []    # store points and their map coordinates (mx, my, r)
        angle = msg.angle_min   # starts at first angle

        # loop through array of distances, one per LiDAR ray (360 degree scans)
        for r in msg.ranges:
            # Only consider ranges between 0.25 m to 3.5m
            # 0.25 m (robot body hits), 3.5 m is waffle_pi maximum LiDAR range
            if 0.25 < r < 3.5:
                # Converts polar (range, angle) to local Cartesian coordinates in 'base_scan'
                # Coordinates of lidar point w.r.t robot
                lx, ly = r * math.cos(angle), r * math.sin(angle)

                # Rotates and translates lidar point coordinates from robot frame to map frame coordinates
                mx = rx + (lx * cos_y - ly * sin_y)
                my = ry + (lx * sin_y + ly * cos_y)

                # Keeps only points that lies on known free area
                if self.is_known_free_area(mx, my):
                    pts.append((mx, my, r))
            angle += msg.angle_increment    # keep increasing angle until all angles are inspected

        # 3. Euclidean Clustering: groups adjacent points (< 0.20 m apart) on known free area into objects
        clusters = []   # list to store clusters, each cluster is a list of points belonging to one object

        # Loop through all stored points
        for p in pts:
            assigned = False    # to check whether a point has been assigned to a cluster

            # Loop through each cluster
            for c in clusters:

                # Checks whether the distance between 2 subsequent points are less than 0.20 m using pythagoras theorem
                # If true, they are from the same cluster/object, add the points into the cluster list
                if math.hypot(p[0] - c[-1][0], p[1] - c[-1][1]) < 0.20:
                    c.append(p)
                    assigned = True
                    break

            # If point does not belong to existing cluster, start a new cluster and add the point 
            if not assigned:
                clusters.append([p])

        # 4. Select the closest cluster with >= 3 rays
        obstacle_point = None   # store centroid (x,y) of cluster/obstacle
        min_dist = 3.5          # Starts from the furthest cluster 3.5m away and keep reducing

        # Loops over all cluster
        for c in clusters:

            # Small clusters are ignored (less than 3 LiDAR rays in cluster)
            if len(c) < 3:
                continue  # Ignores isolated 1-2 ray noise

            # Computes average range from robot to this obstacle cluster
            # p[2] is the distance from robot to lidar point, sum all of the distance in the cluster then divide by the number of points in that cluster
            avg_r = sum(p[2] for p in c) / len(c)

            # Get the closest cluster
            if avg_r < min_dist:
                min_dist = avg_r
                # compute centroid of the cluster, get x and y coordinates
                obstacle_point = (sum(p[0] for p in c) / len(c), sum(p[1] for p in c) / len(c))

        # 5. Publish MarkerArray to RViz2 ('/obstacle_marker')
        ma = MarkerArray()

        # Clears previous frame's markers so old detections disappear immediately once clear
        # prevents accumulation of markers on screen even when obstacles disappear
        ma.markers.append(Marker(action=Marker.DELETEALL))

        # Only add marker if an obstacle exist
        if obstacle_point is not None:
            cx, cy = obstacle_point # centroid of marker

            # --- A. Orange Marker ---
            dot = Marker(type=Marker.CYLINDER, action=Marker.ADD, id=1)
            dot.header.frame_id = 'map'
            dot.header.stamp = msg.header.stamp
            dot.pose.position.x, dot.pose.position.y, dot.pose.position.z = cx, cy, 0.02
            dot.scale.x = dot.scale.y = 0.22
            dot.scale.z = 0.22
            dot.color.r, dot.color.g, dot.color.b, dot.color.a = 1.0, 0.6 , 0.11, 1.0
            ma.markers.append(dot)

            # --- B. "OBSTACLE" Text Label ---
            txt = Marker(type=Marker.TEXT_VIEW_FACING, action=Marker.ADD, id=2)
            txt.header.frame_id = 'map'
            txt.header.stamp = msg.header.stamp
            txt.pose.position.x, txt.pose.position.y, txt.pose.position.z = cx, cy+ 0.35, 1.6
            txt.scale.z = 0.40
            txt.color.r, txt.color.g,  txt.color.b,  txt.color.a = 0.0, 0.0, 0.0, 1.0
            txt.text = "OBSTACLE"
            ma.markers.append(txt)

        # Publishes the marker array to '/obstacle_marker'
        self.pub_markers.publish(ma)

# ==================================================
# Main Entry Point
# ==================================================
def main():
    rclpy.init()
    node = LidarTracker()
    try:
        # Keeps the node spinning until send_mission.py sends SIGINT
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass  # Exits cleanly without printing a traceback on shutdown
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
