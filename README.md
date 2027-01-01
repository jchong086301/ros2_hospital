# ros2_hospital
# ROS 2 Jazzy Mapping & Navigation

Automated SLAM mapping and autonomous navigation experiments in ROS 2 Jazzy and Gazebo Harmonic.

## 1. Setup & Build
In the workspace root (`ros2_hospital`), (any workspace folder) build and source the workspace:

```bash
colcon build --symlink-install
source install/setup.bash
```

## 2. Run Mapping
Mapping using SLAM Toolbox and frontier exploration ros2 (https://github.com/mertgulerx/frontier_exploration_ros2)


Run the mapping script with a map number (integer):


```bash
python3 /ros2_hospital/scripts/run_mapping.py 1
```

* **Output:** Saved under `/ros2_hospital/experiments/Mapping/M{index}`

Note: To run under the same integer again, delete the entire folder first, otherwise it will show error. Automatically produces the map with robot path and metrics in respective folders.

Change world map:
1. Place SDF file in ros2_hospital/src/hospital_robot/worlds
2. Go to ros2_hospital/src/hospital_robot/launch/hospital_world.launch.py
3. Go to section 5, replace 'hospital_word.sdf' with other sdf



## 3. Run Navigation
Run the navigation script by specifying the **scenario**, **saved map**, and **trial index**:

```bash
python3 /ros2_hospital/scripts/run_navigation.py --scenario B --map M1 --index 1
```

### Arguments
* `--scenario`: World type
  * `B` — Baseline
  * `S` — Static obstacle
  * `D` — Dynamic obstacle
  * `LC` — LiDAR + Camera
* `--map`: Saved map name (e.g., `M1`, `M2`)
* `--index`: Trial number (e.g., `1`, `2`)

### Examples
```bash
# Static obstacle scenario on Map M1, Trial 2
python3 /ros2_hospital/scripts/run_navigation.py --scenario S --map M1 --index 2

# Dynamic obstacle scenario on Map M2, Trial 1
python3 /ros2_hospital/scripts/run_navigation.py --scenario D --map M2 --index 1

# LiDAR + Camera scenario on Map M1, Trial 1
python3 /ros2_hospital/scripts/run_navigation.py --scenario LC --map M1 --index 1
```

* **Output:** Saved under `/ros2_hospital/experiments/{Navigation_Scenario_Type}/{index_map}`

Note: To run under the same scenario/map/integer combination again, delete the entire folder first, otherwise it will show error. Automatically produces the map with robot path and metrics in respective folders.

Scenario Types
1. Baseline: Default
2. Static: Relocated obstacles on corridors
3. Dynamic: Moving cylinders patrolling, crosses with robot path
4. LiDAR Camera: Moving cylinders patrolling, crosses with robot path, relocated obstacles on corridors, added pink cylinder as medical personnel for robot to detect by color using camera image, LiDAR tracker shows closest obstacle to robot in RViz

Change world map:
1. Place SDF file in ros2_hospital/src/hospital_robot/worlds
2. Go to ros2_hospital/scripts/run_navigation.py
3. Go to section D, replace 'hospital_word.sdf' with other sdf accordingly for different scenarios