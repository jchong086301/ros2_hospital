#!/usr/bin/env python3  # Tells Linux to execute this node using the Python 3 interpreter

# ==================================================
# Description:
# ROS 2 camera + LiDAR visual-servoing node triggered in Scenario 'LC' once Nav2
# arrives at the ward waypoint (13.0, -5.5).
# 1. Activates RGB camera (/camera/image_raw) subscription on arrival at the ward.
# 2. Rotates slowly in place to locate the bright pink medical staff cylinder using
#    OpenCV HSV color segmentation.
# 3. Steers proportionally toward the pink cylinder (medical staff) while monitoring front LiDAR
#    rays (/scan) for collision prevention.
# 4. Publishes TwistStamped velocity commands
#    and stops safely at <= 0.65 m so send_mission.py can start the 5s delivery dwell.
#
# Usage:
# python3 /ros2_ws_2/src/hospital_robot/hospital_robot/supply_delivery.py --ros-args -p use_sim_time:=true
# ==================================================

# Imports ROS 2 Python client, math utilities, wall-clock timing, OpenCV, and NumPy
import rclpy, math, time
import cv2
import numpy as np

# Imports ROS 2 Node base class, clean shutdown exception, sensor/velocity messages, and CvBridge
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from sensor_msgs.msg import Image, LaserScan
from geometry_msgs.msg import TwistStamped
from cv_bridge import CvBridge

# ==================================================
# ROS 2 Node for Camera-Guided Supply Delivery Approach
# ==================================================
class SupplyDelivery(Node):

    def __init__(self):
        # Registers this node on the ROS graph as 'supply_delivery'
        super().__init__('supply_delivery')

        # Initializes CvBridge to convert ROS Image messages into OpenCV BGR arrays
        self.bridge = CvBridge()

        # ------------------------------------------
        # A. Subscribers & Velocity Publisher
        # ------------------------------------------
        # Subscribes to the TurtleBot3 Waffle Pi's front RGB camera on arrival at the ward
        self.sub_img = self.create_subscription(Image, '/camera/image_raw', self.img_cb, 10)

        # Subscribes to the 2D LiDAR scan for close-range safe stopping distance
        self.sub_scan = self.create_subscription(LaserScan, '/scan', self.scan_cb, 10)

        # Publishes TwistStamped commands to '/cmd_vel'
        self.pub_cmd = self.create_publisher(TwistStamped, '/cmd_vel', 10)

        # ------------------------------------------
        # B. Visual Servoing & Safety State
        # ------------------------------------------
        self.front_dist = 99.0          # Closest obstacle distance (m) within +/- 15 deg front cone, start at a high value
        self.target_err_x = None        # Normalized horizontal error (-1.0 right to +1.0 left; None = not seen)
        self.img_received = False       # Flag to log once when the first camera frame arrives
        self.done = False               # Flag set to True once medical staff is reached (or timeout occurs)
        self.start_wall_time = time.time()

        # Prints startup confirmation to the terminal
        self.get_logger().info('[LC_CAMERA] Camera active: searching for medical staff...')

    # ----------------------------------------------
    # C. Velocity Helper (TwistStamped for Jazzy)
    # ----------------------------------------------
    def send_vel(self, lin_x=0.0, ang_z=0.0):
        # Builds a timestamped TwistStamped message in 'base_link' and publishes it to '/cmd_vel'
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'   # reference frame of robot's body
        msg.twist.linear.x = float(lin_x)   # forward/backward speed
        msg.twist.angular.z = float(ang_z)  # left/right turning speed
        self.pub_cmd.publish(msg)           # sends command to /cmd_vel

    # ----------------------------------------------
    # D. Front LiDAR Range Callback (Collision Guard)
    # ----------------------------------------------
    # Function executes every time a LaserScan message is received
    def scan_cb(self, msg: LaserScan):
        # Collects valid LiDAR distances inside a +/- 15 degree cone directly ahead of the robot
        front_ranges = []   # List to store valid front ray distances for each scan
        angle = msg.angle_min   # first LiDAR ray angle

        # Loop through all LiDAR rays
        for r in msg.ranges:
            # Normalizes ray angle to [-pi, pi] so 0 rad points straight ahead
            norm_ang = math.atan2(math.sin(angle), math.cos(angle))

            # Angle must be +/- 15 degrees cone from front facing direction
            # Ray distance must be within valid distance, not infinity, too close
            if abs(norm_ang) <= math.radians(15.0) and msg.range_min < r < msg.range_max:
                front_ranges.append(r)      # Valid rays are added into list
            angle += msg.angle_increment    # Move to next ray angle

        # Updates closest front obstacle distance (m)
        if front_ranges:
            self.front_dist = min(front_ranges)

    # ----------------------------------------------
    # E. RGB Camera HSV Pink Detection Callback
    # ----------------------------------------------
    # Function executes everytime a camera image arrives
    def img_cb(self, msg: Image):
        # Logs once when the first RGB image frame is received from Gazebo
        if not self.img_received:
            self.img_received = True
            self.get_logger().info('[LC_CAMERA] Receiving /camera/image_raw frames!')

        # Converts incoming ROS Image message into an OpenCV BGR array
        try:
            # Converts ROS image into NumPy RGB image array pixel grid (h x w x 3) with BGR channels
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception:
            return

        h, w, _ = frame.shape # image width in pixels, for normalizing
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)    # convert to HSV from BGR

        # Creates a binary mask isolating the bright pink medical staff cylinder
        # (Pink/magenta wraps around Hue 145-180 and 0-10 in OpenCV's 0-180 Hue scale)
        # if pixel is in bright pink range -> paints white, others get black
        mask1 = cv2.inRange(hsv, np.array([145, 80, 70]), np.array([180, 255, 255]))
        mask2 = cv2.inRange(hsv, np.array([0,   80, 70]), np.array([10,  255, 255]))
        mask = cv2.bitwise_or(mask1, mask2) # combine both hue ranges into one mask

        # Finds external contours of all pink regions in the frame
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        # If pink is not detected, no outline
        if not contours:
            self.target_err_x = None
            return

        # Selects the largest pink contour and ignores tiny noise speckles (< 250 pixels)
        largest = max(contours, key=cv2.contourArea)

        # if largest contour is less than 250 pixels, ignore it as noise
        if cv2.contourArea(largest) < 250:
            self.target_err_x = None
            return

        # Computes the horizontal centroid (cx) of the cylinder using image moments
        M = cv2.moments(largest)
        # M['m00'] : counts total number of pixels at x position, M['m10']: adds up all x position
        if M['m00'] > 0:
            cx = M['m10'] / M['m00']
            # Normalized horizontal error: positive if cylinder is left of center (+ang_z turns left)
            # divide by 2 to get center
            self.target_err_x = ((w / 2.0) - cx) / (w / 2.0)

    # ----------------------------------------------
    # F. Visual-Servoing Control Step (~20 Hz)
    # ----------------------------------------------
    def drive_robot(self):
        if self.done:
            return

        # Safety timeout (25 s wall time): prevents infinite spinning if the pink cylinder is blocked
        if (time.time() - self.start_wall_time) > 25.0:
            self.get_logger().warn('[LC_CAMERA] Timeout reached; stopping approach.')
            self.send_vel(0.0, 0.0)     # stops the robot
            self.done = True
            return

        # State 1 (Search): Pink cylinder not in camera view -> rotate slowly in place to scan the ward
        if self.target_err_x is None:
            self.send_vel(0.0, 0.35)
            return

        # State 2 (Arrived): Cylinder roughly centered AND front LiDAR confirms <= 0.65 m -> stop safely!
        if self.front_dist <= 0.65 and abs(self.target_err_x) < 0.25:
            self.send_vel(0.0, 0.0)
            self.get_logger().info(
                f'[LC_CAMERA] Medical staff reached at {self.front_dist:.2f} m! Starting 5s supply delivery.'
            )
            self.done = True
            return

        # State 3 (Approach): Proportional steering toward pink cylinder + gentle forward velocity
        # Adjust turning speed accordingly, cylinder not centered = faster turn speed
        # cylinder almost centered, slowdown turning speed
        # caps turning speed between +/- 0.5 rad/s
        ang_z = max(-0.5, min(0.5, 0.8 * self.target_err_x))

        # robot drives forward at 0.14 m/s if cylinder is roughly centered, otherwise drive slowly at 0.05 m/s
        lin_x = 0.14 if abs(self.target_err_x) < 0.35 else 0.05 
        self.send_vel(lin_x, ang_z)

# ==================================================
# Main Entry Point
# ==================================================
def main():
    rclpy.init()
    node = SupplyDelivery()
    try:
        # Processes incoming sensor callbacks and runs visual-servoing steps until arrival or timeout
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.05)
            node.drive_robot()  # use updated camera and lidar values to calculate and publish next wheel speed
            time.sleep(0.05)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass  # Exits cleanly if interrupted
    finally:
        # Always publishes zero velocity before exiting so the robot comes to a complete halt
        node.send_vel(0.0, 0.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
