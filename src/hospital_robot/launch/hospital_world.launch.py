#!/usr/bin/env python3
#
# Copyright 2019 ROBOTIS CO., LTD.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
#
# Authors: Joep Tool, Hyungyu Kim

import os

from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument

# ROS 2 utility to locate the installed 'share' directory of any ROS package
from ament_index_python.packages import get_package_share_directory

# Core ROS 2 Launch class that holds and executes all launch actions
from launch import LaunchDescription

# Launch action used to run another launch file inside this one
from launch.actions import IncludeLaunchDescription

# Wrapper that tells ROS 2 that the included launch file is written in Python
from launch.launch_description_sources import PythonLaunchDescriptionSource

# Substitution object that reads command-line launch arguments (or uses defaults)
from launch.substitutions import LaunchConfiguration

#----------------------------------------------------------------------------------
# Entry point function that ROS 2 always looks for when running a Python launch file
# ----------------------------------------------------------------------------------
def generate_launch_description():
    # 1. Launch file directory (Get package name and launch folder with launch.py)
    # turtlebot3_gazebo = package name, inside with folder named launch that contains launch file
    # Find the path to 'turtlebot3_gazebo/launch' so we can include its sub-launch files
    launch_file_dir = os.path.join(get_package_share_directory('turtlebot3_gazebo'), 'launch')
    
    # 2. Find the path to the 'ros_gz_sim' package (the ROS 2 bridge/wrapper for Gazebo)
    ros_gz_sim = get_package_share_directory('ros_gz_sim')

    # 2.5 Get path to package
    pkg_hospital_robot = get_package_share_directory('hospital_robot')

    # 3. Declare 'use_sim_time' parameter (defaults to 'true' so nodes sync with Gazebo's clock)
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    
    # ----------------------------------------------------------------------------------------
    # 4. Robot initial spawn coordinates and orientation
    # Declare 'x_pose', 'y_pose' parameter for the robot's initial X and Y coordinates
    # ----------------------------------------------------------------------------------------
    x_pose = LaunchConfiguration('x_pose', default='0.0')
    y_pose = LaunchConfiguration('y_pose', default='0.0')
    yaw = LaunchConfiguration('yaw', default='1.5708')

    # ----------------------------------------------------------------------------------------
    # 5. Path to 3D World model file (.sdf file format) Change this to Hostpital 3D world sdf
    # Build the full file path to the 3D environment file ('turtlebot3_world.world')
    # ----------------------------------------------------------------------------------------
    default_world = os.path.join(
        pkg_hospital_robot,
        'worlds',
        'hospital_world.sdf'
    )
    
    world_arg = DeclareLaunchArgument(
        'world',
        default_value=default_world,
        description='Path to world SDF file'
    )

    world = LaunchConfiguration('world')

    # 6. Launch gazebo server (gazebo simulator)
    # Define the action to start the Gazebo physics server (headless backend)
    gzserver_cmd = IncludeLaunchDescription(

        # Point to 'ros_gz_sim/launch/gz_sim.launch.py
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim, 'launch', 'gz_sim.launch.py')
        ),

        # Pass flags: '-r' (run simulation immediately), '-s' (server only), '-v2' (verbosity level 2),
        # plus the world path
        # 'on_exit_shutdown': 'true' kills the whole ROS launch if Gazebo server crashes or closes
        launch_arguments={'gz_args': ['-r -s -v2 ', world], 'on_exit_shutdown': 'true'}.items()
    )

    # 7. Gazebo GUI client
    # Define the action to start the Gazebo GUI client (the visual 3D window)
    gzclient_cmd = IncludeLaunchDescription(
        
        # Point to the same 'gz_sim.launch.py' file
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim, 'launch', 'gz_sim.launch.py')
        ),

        # Pass flags: '-g' (GUI client only) and '-v2' (verbosity level 2)
        launch_arguments={'gz_args': '-g -v2 ', 'on_exit_shutdown': 'true'}.items()
    )

    # 8. 
    # Define the action to launch 'robot_state_publisher' (publishes TF coordinate frames from URDF)
    robot_state_publisher_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_file_dir, 'robot_state_publisher.launch.py')
        ),
        launch_arguments={'use_sim_time': use_sim_time}.items()
    )

    # ----------------------------------------------------------------------------------------
    #9. Clone original Folder to workspace, get path of new "spawn_turtlebot3.launch.py"
    # Define the action to spawn the TurtleBot3 3D model into the Gazebo world
    # ----------------------------------------------------------------------------
    spawn_turtlebot_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_hospital_robot,'launch', 'spawn_hospital_bot.launch.py')
        ),
        launch_arguments={
            'x_pose': x_pose,
            'y_pose': y_pose,
            'yaw': yaw
        }.items()
    )

    # ----------------------------------------------------------------------------------------
    # 10. Gazebo Library Path, contains all models (change this, place all models here)
    # Append 'turtlebot3_gazebo/models' to GZ_SIM_RESOURCE_PATH 
    # so Gazebo knows where to find 3D meshes/textures
    # ----------------------------------------------------------------------------------------
    set_env_vars_resources = AppendEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH',
        os.path.join(pkg_hospital_robot, 'models') + os.pathsep +
        os.environ.get('GZ_SIM_RESOURCE_PATH', '') + os.pathsep +
        os.path.join(get_package_share_directory('turtlebot3_gazebo'), 'models')
    )

    # 11. Create an empty LaunchDescription container
    ld = LaunchDescription()


    # 12. Register all defined actions into the LaunchDescription container
    # Add the commands to the launch description
    ld.add_action(set_env_vars_resources)
    ld.add_action(world_arg)
    ld.add_action(gzserver_cmd)
    ld.add_action(gzclient_cmd)
    ld.add_action(spawn_turtlebot_cmd)
    ld.add_action(robot_state_publisher_cmd)
    

    # 13.
    # Return the populated LaunchDescription so ROS 2 can execute it
    return ld
