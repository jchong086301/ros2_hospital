# ros2_hospital
# ROS 2 Jazzy Mapping & Navigation

Automated SLAM mapping and autonomous navigation experiments in ROS 2 Jazzy and Gazebo Harmonic.

## 1. Setup & Build
In the workspace root (`ros2_ws_2`), build and source the workspace:

```bash
colcon build --symlink-install
source install/setup.bash
```

## 2. Run Mapping
Run the mapping script with a map number (integer):


```bash
python3 /ros2_ws_2/scripts/run_mapping.py 1
```

* **Output:** Saved under `/ros2_ws_2/experiments/Mapping/M{index}`

## 3. Run Navigation
Run the navigation script by specifying the **scenario**, **saved map**, and **trial index**:

```bash
python3 /ros2_ws_2/scripts/run_navigation.py --scenario B --map M1 --index 1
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
python3 /ros2_ws_2/scripts/run_navigation.py --scenario S --map M1 --index 2

# Dynamic obstacle scenario on Map M2, Trial 1
python3 /ros2_ws_2/scripts/run_navigation.py --scenario D --map M2 --index 1

# LiDAR + Camera scenario on Map M1, Trial 1
python3 /ros2_ws_2/scripts/run_navigation.py --scenario LC --map M1 --index 1
```

* **Output:** Saved under `/ros2_ws_2/experiments/{Navigation_Scenario_Type}/{index_map}`
