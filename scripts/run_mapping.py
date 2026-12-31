#!/usr/bin/env python3

# ======================
# Usage: type following in terminal, number(integer) is the map number
# python3 /ros2_ws_2/scripts/run_mapping.py 1
# Output under /ros2_ws_2/experiments/Mapping/M{index}
# ======================
# Imports standard libraries for file paths, CLI args, delays, OS signals, and subprocess management
import os, sys, time, signal, subprocess

# Imports ROS 2 Python client, Empty message type, QoS settings, and package path lookup
import rclpy
from std_msgs.msg import Empty

from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from ament_index_python.packages import get_package_share_directory

# ==================================================
# Helper function to print and run terminal commands
# ==================================================
# Background set to False so python script is paused until task is finished before moving onto next step
def run(cmd, background=False):

    # Prints the exact command being executed in the terminal
    print("[RUN]", " ".join(cmd))

    # If True, launches the process in the background without pausing the script
    if background:
        # Starts the background process and returns its handle
        return subprocess.Popen(cmd)

    # If False, runs the command in the foreground and waits until it finishes
    else:
        # Runs the command and raises an exception if it exits with an error
        subprocess.run(cmd, check=True)

# ==================================================
# Main function to run navigation experiment
# ==================================================
def main():
    # ----------------------------------------------
    # A. Arguments & Output Directory
    # ----------------------------------------------
    # Checks that the user provided a map index number (e.g., 1 -> M1)
    if len(sys.argv) < 2:
        print("Usage: run_mapping.py <index>   e.g. 1 -> M1")
        sys.exit(1)

    idx = sys.argv[1]   # Reads map index number from CLI
    trial = f"M{idx}"   # Formats trial folder name (e.g., "M1")
    out_dir = f"/ros2_ws_2/experiments/Mapping/{trial}" # Target output folder for map, bag, metrics & plot
    os.makedirs(out_dir, exist_ok=True) # Creates output folder safely if missing

    # ----------------------------------------------
    # B. Clean Leftover Processes Before Starting
    # ----------------------------------------------
    # Force-kills any lingering Gazebo, RViz, SLAM, Nav2, or helper nodes from previous runs
    subprocess.run(
        "pkill -9 -f 'gz sim|gzserver|gzclient|rviz2|slam_toolbox|nav2|component_container|"
        "robot_state_publisher|ros_gz_bridge|ros_gz_image|parameter_bridge|send_mission|"
        "nav_path_recorder|save_path|graph_to_path|frontier'",
        shell=True
    )
    time.sleep(3)

    # Initializes process handles to None so finally: can safely check them even if startup fails early
    p_save = None
    p_bag = None
    p_frontier = None
    node = None

    try: 
        # ------------------------------------------
        # C. Launch Simulation, SLAM, Nav2 & RViz
        # ------------------------------------------

        # 1. Launches Gazebo Harmonic with the baseline hospital world and Waffle Pi
        run(["ros2", "launch", "hospital_robot", "hospital_world.launch.py"], background=True)
        time.sleep(3)

        # 2. Launches slam_toolbox in online async mode to build the 2D occupancy grid map
        run([
            "ros2", "launch", "slam_toolbox", "online_async_launch.py",
            "use_sim_time:=true",
            "slam_params_file:=/ros2_ws_2/src/hospital_robot/config/slam_params.yaml"
        ], background=True)
        time.sleep(3)

        # 3. Launches Nav2 navigation-only stack (planners & costmaps, without AMCL/map_server)
        run([
            "ros2", "launch", "nav2_bringup", "navigation_launch.py",
            "use_sim_time:=true",
            "params_file:=/ros2_ws_2/src/hospital_robot/config/nav2_params.yaml"
        ], background=True)
        time.sleep(5)

        # 4. Launches RViz2 using custom layout
        rviz_config = "/ros2_ws_2/src/hospital_robot/config/hospital_nav.rviz"

        run([
            "ros2", "run", "rviz2", "rviz2",
            "-d", rviz_config,
            "--ros-args", "-p", "use_sim_time:=true"
        ], background=True)
        time.sleep(3)

        # ------------------------------------------
        # D. Start Path Nodes & Rosbag Recorder
        # ------------------------------------------
        # Starts graph_to_path to convert SLAM pose-graph updates into /mapping_path
        run(["ros2", "run", "hospital_robot", "graph_to_path",
                    "--ros-args", "-p", "use_sim_time:=true"], background=True)

        # Starts save_path to log /mapping_path coordinates into mapping_path.csv
        p_save = run(["ros2", "run", "hospital_robot", "save_path",
                    "--ros-args", "-p", "use_sim_time:=true",
                    "-p", f"out_file:={out_dir}/mapping_path.csv"], background=True)
        time.sleep(2)

        # Starts ros2 bag record in the background synced to simulation clock
        bag_dir = f"{out_dir}/bag"
        topics = ["/odom","/scan","/tf","/tf_static","/map","/clock","/cmd_vel",
                "/mapping_path","/behavior_tree_log","/rosout"]
        p_bag = run(["ros2","bag","record","--use-sim-time","-o",bag_dir] + topics,
                    background=True)
        time.sleep(2)

        # ------------------------------------------
        # E. Listen for Completion & Run Frontier Exploration
        # ------------------------------------------
        # Initializes ROS 2 listener node BEFORE starting frontier explorer so completion signal is never missed
        rclpy.init()
        node = rclpy.create_node('mapping_completion_listener')
        received = False

        # Callback triggered when frontier explorer publishes to /exploration_complete
        def on_complete(msg):
            nonlocal received
            received = True
            node.get_logger().info("Received exploration_complete event")

        # Configures Transient Local QoS so late subscribers still catch latched completion messages
        qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE
        )
        node.create_subscription(Empty, '/exploration_complete', on_complete, qos)

        # Launches frontier exploration in its own process group and logs output to frontier.log
        frontier_cmd = (
            "ros2 launch frontier_exploration_ros2 frontier_explorer.launch.py "
            "use_sim_time:=true "
            "params_file:=/ros2_ws_2/src/hospital_robot/config/frontier_params.yaml "
            f"2>&1 | tee {out_dir}/frontier.log"
        )
        p_frontier = subprocess.Popen(
            frontier_cmd, shell=True, executable="/bin/bash",start_new_session=True
            )

        print("\nMapping running. Waiting for exploration completion...")

        # Waits up to 1200 seconds (20 minutes) for frontier exploration to finish
        completion_timeout = 1200
        start_time = time.time()
        while rclpy.ok() and not received and (time.time() - start_time) < completion_timeout:
            rclpy.spin_once(node, timeout_sec=1.0)

        if not received:
            node.get_logger().warn("Exploration completion event not received before timeout")
        else:
            node.get_logger().info("Exploration completed; shutting down.")
            time.sleep(3.0)  # Gives slam_toolbox time to fuse the final LiDAR scans into /map before saving

        # ------------------------------------------
        # F. Save Map Immediately While SLAM Is Active
        # ------------------------------------------
        save_ok = False
        try:
            # Primary save: calls slam_toolbox's native SaveMap service
            run([
                "ros2", "service", "call", "/slam_toolbox/save_map",
                "slam_toolbox/srv/SaveMap",
                f"{{name: {{data: '{out_dir}/map_{trial}'}}}}"
            ])
            save_ok = os.path.exists(f"{out_dir}/map_{trial}.yaml")
        except subprocess.CalledProcessError:
            save_ok = False

        if not save_ok:
            # Backup save: uses Nav2's map_saver_cli if slam_toolbox service fails
            run([
                "ros2","run","nav2_map_server","map_saver_cli",
                "-t","/map","-f",f"{out_dir}/map_{trial}",
                "--ros-args","-p","use_sim_time:=true",
                "-p","map_subscribe_transient_local:=true"
            ])

    except KeyboardInterrupt:
        print("\n[INTERRUPTED] Mapping stopped by user. Cleaning up processes...")

    # ----------------------------------------------
    # G. Guaranteed Cleanup of Recorders & Simulation Nodes
    # ----------------------------------------------
    finally:
        # Shuts down the temporary rclpy listener node if active
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

        # Sends SIGINT to save_path and rosbag so CSV and MCAP files flush cleanly
        for p in (p_save, p_bag):
            if p and p.poll() is None:
                try:
                    p.send_signal(signal.SIGINT)
                except Exception:
                    pass

        # Sends SIGINT to the entire frontier_explorer process group
        if p_frontier and p_frontier.poll() is None:
            try:
                os.killpg(p_frontier.pid, signal.SIGINT)
            except Exception:
                pass

        time.sleep(3)

        # Ensures all three processes exited; force-kills if any hung
        for p in (p_save, p_bag, p_frontier):
            if p:
                try:
                    p.wait(timeout=10)
                except Exception:
                    p.kill()

        # Gracefully closes Gazebo, RViz2, SLAM, Nav2, and bridge processes
        subprocess.run(
            "pkill -f 'gz sim|gzserver|gzclient|rviz2|slam_toolbox|nav2|frontier|"
            "component_container|robot_state_publisher|ros_gz_bridge|parameter_bridge|graph_to_path'",
            shell=True
        )
        time.sleep(2)

    # ----------------------------------------------
    # H. Post-Processing: Path Fallback, Metrics & Plot
    # ----------------------------------------------
    # Computes map area, timing, odometry, and frontier metrics into metrics.txt
    run(["python3","/ros2_ws_2/scripts/metrics_all.py", out_dir])

    # Plots the mapping trajectory overlaid on the newly generated hospital map
    run(["python3","/ros2_ws_2/scripts/plot_robot_path.py",
         out_dir, f"map_{trial}.yaml", "mapping_path.csv"])

    print(f"Mapping {trial} complete. Outputs in {out_dir}")

# Standard Python entry-point guard
if __name__ == "__main__":
    main()