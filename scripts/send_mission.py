#!/usr/bin/env python3
# ======================
# Usage:
# TRIAL=N1_M1 MAP=M1 SCENARIO=B \
#   python3 /ros2_ws_2/scripts/send_mission.py
# ======================

# Imports ROS 2 Python client, timing, subprocess management, OS signals, file operations, and exit utilities
import rclpy, time, subprocess, signal, os, shutil, sys, math

# Imports the standard ROS 2 message type used to represent a 2D/3D position + orientation with a timestamp
from geometry_msgs.msg import PoseStamped

# High-level Python helper for sending Nav2 navigation goals
from nav2_simple_commander.robot_navigator import BasicNavigator

# ==================================================
# Helper function to build a 2D map goal pose at (x, y)
# ==================================================
def pose(nav, x, y, yaw=0.0):
    p = PoseStamped()   # Create an empty PoseStamped message
    p.header.frame_id = 'map'   # Interpret coordinates relative to the static 'map' frame
    p.header.stamp = nav.get_clock().now().to_msg() # Timestamp the pose using the navigator's clock
    p.pose.position.x = float(x) # Set X coordinate in meters
    p.pose.position.y = float(y) # Set Y coordinate in meters
    p.pose.orientation.z = math.sin(yaw / 2.0)
    p.pose.orientation.w = math.cos(yaw / 2.0)
    return p    # Return the constructed PoseStamped

# ==================================================
# Main function
# ==================================================
def main():
    # ----------------------------------------------
    # A. Environmental Variables
    # ----------------------------------------------
    # Require all configuration variables to be passed by run_navigation.py
    required_vars = ['TRIAL', 'MAP', 'SCENARIO']

    # Check if any required environment variable is missing or empty
    missing = [v for v in required_vars if not os.environ.get(v)]

    # Notify if any environmental variables are missing
    if missing:
        print(f"[ERROR] Missing required environment variables: {', '.join(missing)}")
        print("Run this script via run_navigation.py, or export the variables manually first.")
        sys.exit(1)

    # Read Configuration via environment variables (set before running)
    trial = os.environ.get('TRIAL')  # Trial name
    map_name = os.environ.get('MAP')  # M1, M2, M3, Etc.
    scenario = os.environ.get('SCENARIO')  # B / S / D /LC

    # ----------------------------------------------
    # B. Folder Directories
    # ----------------------------------------------
    # Dictionary mapping short scenario codes to experiment folder names
    category_map = {
        'B': 'Navigation_Baseline',
        'S': 'Navigation_Static',
        'D': 'Navigation_Dynamic',
        'LC': 'LiDAR_Camera'
    }
    
    category = category_map[scenario]   # Looks up the full folder name based on the chosen scenario
    out_dir = f'/ros2_ws_2/experiments/{category}/{trial}'   # Sets the target directory path where experiment results will be stored
    map_dir = f'/ros2_ws_2/experiments/Mapping/{map_name}'  # Directory containing the source map files
    map_yaml = f'{map_dir}/map_{map_name}.yaml' # Path to the map metadata YAML file
    map_pgm = f'{map_dir}/map_{map_name}.pgm'   # Path to the occupancy grid PGM image
    bag_dir = os.path.join(out_dir, 'bag') # Output path for the recorded rosbag2 directory
    csv_file = os.path.join(out_dir, 'nav_path.csv')   # Output CSV path for the recorded navigation path
    plot_robot_path = '/ros2_ws_2/scripts/plot_robot_path.py'   # Path to the post-run plotting script
    
    # Create the trial output folder (and parents) if it doesn't already exist
    os.makedirs(out_dir, exist_ok=True)    

    # ----------------------------------------------
    # C. Initialize Nav2 & Set Initial Entrance Pose
    # ----------------------------------------------
    rclpy.init()    # Initialize the ROS 2 Python client library

    # Start LiDAR obstacle tracker in background during LC scenario
    lidar_proc = None
    if scenario == 'LC':
        lidar_cmd = ['python3', '/ros2_ws_2/src/hospital_robot/hospital_robot/lidar_tracker.py',
             '--ros-args', '-p', 'use_sim_time:=true']
        lidar_proc = subprocess.Popen(lidar_cmd)
        time.sleep(1.0)

    nav = BasicNavigator()  # Instantiate the Nav2 commander node
    nav.set_parameters([rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, True)]) # Force navigator nde to use sim time before reading clock

    # Define starting pose (match world launch file coordinates) and ward pose
    start = pose(nav, 0.0, 0.0, yaw = 1.5708) 
    destination = pose(nav, 13.0, -5.5, yaw = 1.5708 )

    # Publishes the initial entrance pose to AMCL so localization knows where the robot starts
    nav.setInitialPose(start)

    # Pauses briefly so AMCL initializes its particle cloud before Nav2 activates
    time.sleep(2.0)

    # Block until Nav2 lifecycle nodes are active and ready to accept goals
    nav.waitUntilNav2Active()

    # Helper function to read the current simulation time in seconds
    def sim_now():
        return nav.get_clock().now().nanoseconds / 1e9

    # Records the exact simulation timestamp when the mission starts
    t_start = sim_now()    

    # ----------------------------------------------
    # D. Start Data Recorders (Path CSV & Rosbag)
    # ----------------------------------------------
    # 1. Launch custom path-recording node
    rec_cmd = ['ros2', 'run', 'hospital_robot', 'nav_path_recorder',    # Launch the custom path-recording node from hospital_robot
               '--ros-args', '-p', 'use_sim_time:=true',    # Enable simulation clock (/clock) for the recorder
               '-p', f'out_file:={csv_file}']   # Pass the destination CSV path as a ROS parameter

    # Starts nav_path_recorder in the background
    rec_proc = subprocess.Popen(rec_cmd)    # Spawn the recorder in the background (non-blocking)
    time.sleep(2.0) # Brief pause to let the node start up and subscribe to topics

    # 2. Start rosbag to record topics
    topics = ['/odom','/scan','/tf','/tf_static','/map','/clock',   # Core state, sensor, transform, map, and time topics
              '/cmd_vel','/nav_path','/behavior_tree_log','/rosout']    # Control, planned path, BT status, and log topics
    bag_cmd = ['ros2','bag','record','--use-sim-time','-o', bag_dir] + topics   # Build ros2 bag record command using sim time
    bag_proc = subprocess.Popen(bag_cmd)    # Spawn rosbag recording in the background
    time.sleep(2.0) # Brief pause to ensure bag recording is active before moving

    # ----------------------------------------------
    # E. Execute Mission (Entrance -> Ward -> Entrance)
    # ----------------------------------------------
    
    # Wraps navigation in try...finally so recorders always shut down cleanly even if a goal fros2ails
    try:
        # 1. Send Nav2 goal to drive from current position to destination
        print("Navigating to destination...")
        nav.goToPose(destination)

        # Poll until Nav2 finishes (succeeds, fails, or is canceled)
        while not nav.isTaskComplete():
            # Sleep 1s between status checks to avoid busy-waiting
            time.sleep(1)

        # 1.5 In LC scenario, run supply_delivery to locate & approach the pink medical staff
        if scenario == 'LC':
            print("Ward reached; launching supply_delivery camera approach...")
            subprocess.run([
                'python3', '/ros2_ws_2/src/hospital_robot/hospital_robot/supply_delivery.py',
                '--ros-args', '-p', 'use_sim_time:=true'
            ], check=True)

        # 2. Records the simulation timestamp upon arriving at the ward
        t_dest_arrived = sim_now()
        print("Ward leg result:", nav.getResult())

        # 3. Pauses 5 seconds at the ward bed to simulate delivery/check-in
        time.sleep(5)

        # 4. Records the simulation timestamp when the return trip begins
        t_return_start = sim_now()

        # Send Nav2 goal to return to the start pose
        nav.goToPose(start)

        # Poll until the return trip finishes
        while not nav.isTaskComplete():
            # Sleep 1s between status checks
            time.sleep(1)

        # Records the simulation timestamp when the full round-trip finishes
        t_end = sim_now()

        # Retrieve final Nav2 task result enum (succeeded, canceled, failed, etc.)
        result = nav.getResult()
        print("Mission complete:", result)  # Log the mission outcome to stdout

    # ----------------------------------------------
    # F. Stop Recorders Cleanly (Guaranteed Cleanup)
    # ----------------------------------------------
    finally:
        # Sends Ctrl+C (SIGINT) to both background recorders so CSV and rosbag files flush cleanly
        for p in (rec_proc, bag_proc, lidar_proc):
            if p and p.poll() is None:
                p.send_signal(signal.SIGINT)

        # Waits up to 10 seconds for graceful exit; force-kills if either process hangs
        for p in (rec_proc, bag_proc, lidar_proc):
            if p:
                try:
                    p.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    p.kill()

    # ----------------------------------------------
    # G. Save Timestamps, Archive Map, Compute Metrics & Plot
    # ----------------------------------------------
    # 1. Writes the four mission phase timestamps to split_times.txt for outbound vs. return analysis
    with open(os.path.join(out_dir, 'split_times.txt'), 'w') as f:
        f.write(f"t_start={t_start}\n")
        f.write(f"t_dest_arrived={t_dest_arrived}\n")
        f.write(f"t_return_start={t_return_start}\n")
        f.write(f"t_end={t_end}\n")    

    # 2. # Copies the map YAML and PGM image into the trial folder so the trial record is self-contained
    # Copy map YAML next to trial outputs
    shutil.copy(map_yaml, os.path.join(out_dir, os.path.basename(map_yaml)))   
    # Copy map PGM image next to trial outputs
    shutil.copy(map_pgm, os.path.join(out_dir, os.path.basename(map_pgm)))

    # 3. Compute metrics
    subprocess.run(['python3', '/ros2_ws_2/scripts/metrics_all.py', out_dir], check=True)

    # 4. Plot robot path/trajectory over map
    subprocess.run(['python3', plot_robot_path, # Run the plotting script
                    out_dir,   # Arg 1: trial folder containing outputs and copied map files
                    os.path.basename(map_yaml), # Arg 2: map YAML filename
                    'nav_path.csv', # Arg 3: recorded trajectory CSV filename
                    scenario    # Arg 4: Scenario: B = Baseline, S = Static, D = Dynamic
                    ], check = True)    

    # 5. Cleanly shut down the rclpy context and destroy the navigator node
    rclpy.shutdown()

# Standard Python entry-point guard
if __name__ == '__main__':

    # Execute main() only when run directly (not when imported)
    main()