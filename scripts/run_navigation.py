#!/usr/bin/env python3

# ======================
# Usage: type following in terminal, scenario is world type (baseline, static obstacle, dynamic obstacle, lidar+camera), map is saved map number, index is trial number
# python3 /ros2_ws_2/scripts/run_navigation.py --scenario B --map M1 --index 1
# python3 /ros2_ws_2/scripts/run_navigation.py --scenario S --map M1 --index 2
# python3 /ros2_ws_2/scripts/run_navigation.py --scenario D --map M2 --index 1
# python3 /ros2_ws_2/scripts/run_navigation.py --scenario LC --map M1 --index 1
# Output under /ros2_ws_2/experiments/{Navigation_Scenario_Type}/{index_map}
# ======================

# Imports standard Python modules for file checks, exit codes, delays, CLI flag parsing, and running shell commands
import os, sys, time, argparse, subprocess
# ROS 2 utility to locate the installed 'share' directory of any ROS package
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
    # A. Arguments
    # ----------------------------------------------
    # Creates a command-line argument parser to read flags like --scenario
    parser = argparse.ArgumentParser()

    # Scenario argument:  B (Baseline), S (Static), D (Dynamic), or LC (LiDAR+Camera)
    parser.add_argument('--scenario', required=True, choices=['B','S','D','LC'])

    # Map argument: previously saved maps (M1, M2, or M3)
    parser.add_argument('--map', required=True)

    # Index argument: Trial number to name the output folder
    parser.add_argument('--index', required=True)

    # Parses the user's terminal arguments into the 'args' object
    args = parser.parse_args()

    # ----------------------------------------------
    # B. Output Folders
    # ----------------------------------------------
    # Dictionary mapping short scenario codes to experiment folder names
    category_map = {
        'B': 'Navigation_Baseline',
        'S': 'Navigation_Static',
        'D': 'Navigation_Dynamic',
        'LC': 'LiDAR_Camera'
    }

    # Looks up the full folder name based on the chosen --scenario
    category = category_map[args.scenario]

    # Builds unique trial name (e.g., "N1_M1" for Trial 1 on Map 1)
    trial = f"N{args.index}_{args.map}"

    # Sets the target directory path where experiment results will be stored
    out_dir = f"/ros2_ws_2/experiments/{category}/{trial}"

    # Creates the output directory
    os.makedirs(out_dir, exist_ok=True)

    # ----------------------------------------------
    # C. Input Folders
    # ----------------------------------------------
    # Points to the folder where chosen map (e.g., M1) was saved during mapping
    map_dir = f"/ros2_ws_2/experiments/Mapping/{args.map}"

    # Constructs the full path to the map's .yaml metadata file (e.g., map_M1.yaml)
    map_yaml = f"{map_dir}/map_{args.map}.yaml"

    # Checks if that saved map .yaml file is available
    if not os.path.exists(map_yaml):

        # Prints an error and exits immediately if the map is missing
        print("Map yaml not found:", map_yaml); sys.exit(1)

    # ----------------------------------------------
    # D. World SDF Input Folders
    # ----------------------------------------------
    # Sets the default Gazebo world file path to the Baseline ('B') hospital world
    world = "/ros2_ws_2/src/hospital_robot/worlds/hospital_world.sdf"

    # Switches the world file to the static obstacle (S) hospital world
    if args.scenario == 'S':
        world = "/ros2_ws_2/src/hospital_robot/worlds/hospital_world_static.sdf"

    # Switches the world file to the dynamic obstacle (D) hospital world
    elif args.scenario == 'D':
        world = "/ros2_ws_2/src/hospital_robot/worlds/hospital_world_dynamic.sdf"

    # Switches the world file to the lidar_camera (LD) hospital world
    elif args.scenario == 'LC':
        world = "/ros2_ws_2/src/hospital_robot/worlds/hospital_world_lidar_camera.sdf"

    # Check if selected world file exists
    if not os.path.exists(world):
        print(f"World file for scenario '{args.scenario}' not found:", world)
        sys.exit(1)

    # ----------------------------------------------
    # E. Start Simulation - using try...finally
    # ----------------------------------------------
    # Force kill leftovers process from previous runs and wait in between launching
    subprocess.run(
                "pkill -9 -f 'gz sim|gzserver|gzclient|rviz2|slam_toolbox|nav2|component_container|"
                "robot_state_publisher|ros_gz_bridge|ros_gz_image|parameter_bridge|send_mission|"
                "nav_path_recorder|save_path|graph_to_path|lidar_tracker|supply_delivery'",
                shell=True
            )

    try: 
        # 1. Launch Gazebo Harmonic using custom launch file
        run(["ros2","launch","hospital_robot","hospital_world.launch.py",
            f"world:={world}"], background=True)
        time.sleep(3)

        # 2. Launch Nav2 bringup AMCL + selected map YAML file with custom parameter file
        run(["ros2","launch","nav2_bringup","bringup_launch.py",
            "use_sim_time:=true", f"map:={map_yaml}",
            "params_file:=/ros2_ws_2/src/hospital_robot/config/nav2_params.yaml"],
            background=True)
        time.sleep(8)

        # 3. Launch RViz
        # Find the exact folder path for rviz config file
        rviz_config = "/ros2_ws_2/src/hospital_robot/config/hospital_nav.rviz"

        run([
            "ros2", "run", "rviz2", "rviz2",
            "-d", rviz_config,
            "--ros-args", "-p", "use_sim_time:=true"
        ], background=True)

        time.sleep(3)

        # 4. Run mission automation script
        # Copies all current terminal environment variables (like ROS_DOMAIN_ID and PATH)
        env = os.environ.copy()

        # Passes the trial name (e.g., "N1_M1") to send_mission.py via an environment variable
        env['TRIAL'] = trial

        # Passes the map name (e.g., "M1") to send_mission.py via an environment variable
        env['MAP'] = args.map

        # Passes the experiment category (e.g., "Baseline") to send_mission.py
        env['SCENARIO'] = args.scenario

        # Runs send_mission.py in the foreground with the custom env variables and waits until the mission finishes
        subprocess.run(
            ["python3", "/ros2_ws_2/scripts/send_mission.py"],
            env=env, check=True)

        # Prints a final confirmation message showing where the trial outputs are saved
        print(f"Navigation {category}/{trial} complete. Outputs in {out_dir}")

    # Handles specific failure if send_mission.py exits with a non-zero error code
    except subprocess.CalledProcessError as e:
        print(f"\n[ERROR] Mission script failed with exit code {e.returncode}. Cleaning up processes...")

    # Handles manual interruption if you press Ctrl+C in the terminal
    except KeyboardInterrupt:
        print("\n[INTERRUPTED] Stopped by user. Cleaning up processes...")

    # Guaranteed cleanup block: ALWAYS runs whether try succeeded, failed, or was interrupted
    finally:
        # Shuts down Gazebo, RViz2, Nav2, and bridge nodes cleanly
        subprocess.run(
            "pkill -9 -f 'gz sim|gzserver|gzclient|rviz2|slam_toolbox|nav2|component_container|"
            "robot_state_publisher|ros_gz_bridge|ros_gz_image|parameter_bridge|send_mission|"
            "nav_path_recorder|save_path|graph_to_path|lidar_tracker|supply_delivery'",
            shell=True
        )
        time.sleep(2)

# Standard Python check ensuring main() only runs when executed directly as a script
if __name__ == "__main__":

    # Calls main() to start the navigation trial
    main()