#!/usr/bin/env python3
# ======================
# Usage:
# python3 /ros2_ws_2/scripts/metrics_all.py /ros2_ws_2/experiments/Navigation_Baseline/N1_M1
# ======================

import sys, os, math, csv, yaml
# sys: read command-line arguments
# os: file paths, directory listings
# math: distance calculations (hypot)
# csv: read trajectory CSV files
# yaml: read map metadata (resolution, origin)

import numpy as np
# Used for fast array counting on the occupancy map image.

import rosbag2_py
# ROS 2 Python API to read rosbag2 (mcap) files offline.

from rclpy.serialization import deserialize_message
# Converts raw bytes from the bag back into ROS 2 message objects.

from rosidl_runtime_py.utilities import get_message
# Looks up the message class by type name (e.g., nav_msgs/msg/Odometry).

import matplotlib.image as mpimg
# Reads the .pgm map image as a NumPy array of pixel intensities.

# ==================================================
# Main analysis function to compute metrics for a single trial folder
# ==================================================
def analyze_trial(trial_dir):
    # ----------------------------------------------
    # A. Locate Input Files & Initialize Default Metrics
    # ----------------------------------------------
    # Sets expected path to the recorded rosbag folder inside the trial directory
    bag_dir = os.path.join(trial_dir, 'bag')
    # Output file that will contain all metrics for this trial.
    out_path = os.path.join(trial_dir, 'metrics.txt')
    
    # Searches the trial folder for map_*.yaml and its matching .pgm image
    map_yaml = None
    map_pgm = None
    for f in os.listdir(trial_dir):
        if f.startswith('map_') and f.endswith('.yaml'):
            map_yaml = os.path.join(trial_dir, f)
            map_pgm = map_yaml.replace('.yaml', '.pgm')
            break

    # Searches the trial folder for either a SLAM mapping CSV or a navigation CSV trajectory
    csv_path = None
    for f in ['mapping_path.csv', 'nav_path.csv']:
        p = os.path.join(trial_dir, f)
        if os.path.exists(p):
            csv_path = p
            break

    # Initializes list of text lines to write into metrics.txt at the end
    lines = []
    lines.append(f"Trial: {os.path.basename(trial_dir)}")

    # Default values if data is missing
    duration = 0.0
    odom_samples = 0
    bag_path_len = 0.0
    peak_speed = 0.0
    recoveries = 0
    collision_hits = 0
    mission_success = None
    ward_stop_noted = None
    lidar_obs_noted = None
    odom_poses = []
    odom_times = []

    # Initializes split-mission variables (outbound vs. return) to None until split_times.txt is parsed
    outbound_dur = return_dur = total_dur_split = None
    outbound_len = return_len = total_len_split = None
    pause_duration = 0.0

    # ----------------------------------------------
    # B. Parse Recorded Rosbag (MCAP) for Odom, Recoveries & Collisions
    # ----------------------------------------------
    if os.path.exists(bag_dir):
        # Opens the MCAP rosbag sequentially (MCAP is the default storage format in ROS 2 Jazzy)
        reader = rosbag2_py.SequentialReader()
        reader.open(
            rosbag2_py.StorageOptions(uri=bag_dir, storage_id='mcap'),
            rosbag2_py.ConverterOptions('', ''))

        # Builds a lookup dictionary mapping each topic name to its ROS message type string
        types = {t.name: t.type for t in reader.get_all_topics_and_types()}

        # Tracks first (t0) and last (t1) message timestamps in nanoseconds to calculate total recording duration
        t0 = t1 = None

        # Loops through every recorded message in chronological order
        while reader.has_next():
            # topic: topic name, data: raw serialized bytes, ns: timestamp in ns
            topic, data, ns = reader.read_next()

            # Records earliest and latest bag timestamps
            if t0 is None:
                t0 = ns
            t1 = ns
            
            # Extracts robot (x, y) positions and simulation timestamps from /odom messages
            if topic == '/odom':
                m = deserialize_message(data, get_message(types[topic]))
                odom_samples += 1
                odom_poses.append((m.pose.pose.position.x, m.pose.pose.position.y))
                # Converts header simulation timestamp to float seconds so it aligns with split_times.txt
                odom_times.append(m.header.stamp.sec + m.header.stamp.nanosec / 1e9)

            # Counts Nav2 recovery behaviors (spins, backups, waits) from /behavior_tree_log
            elif topic == '/behavior_tree_log':
                # Nav2 behavior tree event log; used to count recoveries.
                m = deserialize_message(data, get_message(types[topic]))
                for ev in getattr(m, 'event_log', []):
                    # Each event has node_name and current_status.
                    name = getattr(ev, 'node_name', '')
                    status = getattr(ev, 'current_status', None)
                    # Status 2 indicates the Behavior Tree node transitioned to RUNNING
                    if 'Recovery' in name and status == 2:
                        recoveries += 1
                        # Count each time a Recovery node becomes active.

            # Scans /rosout system logs for collision, bumper, or contact warning keywords
            elif topic == '/rosout':
                # ROS 2 system log messages (warnings/errors from nodes).
                m = deserialize_message(data, get_message(types[topic]))
                txt = m.msg.lower()

                # Approximate collision count: log lines mentioning collision/bumper/contact.
                if any(k in txt for k in ['collision', 'bumper', 'contact']):
                    collision_hits += 1
                    
        # Computes total bag recording duration in seconds
        if t0 is not None and t1 is not None:
            duration = (t1 - t0) / 1e9
            # Duration in seconds = (last - first) nanoseconds / 1e9.

        # Computes total distance traveled and peak linear speed from consecutive odometry points
        if len(odom_poses) > 1:
            bag_path_len = sum(
                math.hypot(odom_poses[i][0] - odom_poses[i - 1][0],
                           odom_poses[i][1] - odom_poses[i - 1][1])
                for i in range(1, len(odom_poses))
            )
            
            # Checks step-by-step speed (distance / dt) to find the robot's peak speed
            for i in range(1, len(odom_poses)):
                dt = odom_times[i] - odom_times[i - 1]
                # Time step in seconds between consecutive odom samples.
                if dt > 0:
                    spd = math.hypot(odom_poses[i][0] - odom_poses[i - 1][0],
                                     odom_poses[i][1] - odom_poses[i - 1][1]) / dt
                    if spd > peak_speed:
                        peak_speed = spd
            # Track highest estimated speed from odometry steps.

        # ------------------------------------------
        # C. Split Outbound (Entrance -> Ward) vs. Return (Ward -> Entrance)
        # ------------------------------------------

        split_path = os.path.join(trial_dir, 'split_times.txt')
        if os.path.exists(split_path) and odom_poses and odom_times:
            # Parses key=value timestamps saved by send_mission.py
            kv = {}
            for line in open(split_path):
                if '=' in line:
                    k, v = line.strip().split('=', 1)
                    kv[k] = float(v)

            t_start = kv.get('t_start')
            t_dest = kv.get('t_dest_arrived')
            t_ret_start = kv.get('t_return_start')
            t_end = kv.get('t_end')

             # Proceeds only if all four mission timestamps are present
            if None not in (t_start, t_dest, t_ret_start, t_end):
                times_s = odom_times

                # Helper function to compute path length and duration within a specific time window [t0, t1]
                def segment(t0, t1):
                    pts = [p for p, t in zip(odom_poses, times_s) if t0 <= t <= t1]
                    if len(pts) < 2:
                        return 0.0, 0.0
                    length = sum(
                        math.hypot(pts[i][0] - pts[i-1][0], pts[i][1] - pts[i-1][1])
                        for i in range(1, len(pts))
                    )
                    return length, t1 - t0

                # Computes outbound leg, return leg, ward pause time, and combined totals
                outbound_len, outbound_dur = segment(t_start, t_dest)
                return_len, return_dur = segment(t_ret_start, t_end)
                pause_duration = t_ret_start - t_dest
                if pause_duration < 1.0:
                    # Fallback if simulation clock paused during wall-clock sleep
                    pause_duration = 5.0
                total_dur_split = outbound_dur + pause_duration + return_dur
                total_len_split = outbound_len + return_len    

    # ----------------------------------------------
    # D. Compute Path Length from Recorded Trajectory CSV
    # ----------------------------------------------
    csv_len = None
    if csv_path and os.path.exists(csv_path):
        # Reads all recorded (x, y) coordinates from nav_path.csv or mapping_path.csv
        with open(csv_path, newline='') as f:
            pts = [(float(r['x']), float(r['y'])) for r in csv.DictReader(f)]

        # Sums Euclidean distances between consecutive CSV points
        csv_len = sum(
            math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1])
            for i in range(1, len(pts))
        ) if len(pts) > 1 else 0.0
        # Cumulative path length from the CSV trajectory.

    # ----------------------------------------------
    # E. Analyze Map Image (.yaml + .pgm) for Area & Coverage
    # ----------------------------------------------
    free_area = occ_area = known_area = unknown_pct = 0.0
    free_pct = occ_pct = 0.0
    resolution = 0.0

    if map_yaml and os.path.exists(map_yaml) and os.path.exists(map_pgm):
        # Loads map metadata (resolution in meters/pixel, origin, occupancy thresholds)
        with open(map_yaml) as f:
            meta = yaml.safe_load(f)

        # Reads the PGM occupancy grid image and flips vertically to match ROS bottom-left origin
        img = mpimg.imread(map_pgm)[::-1, :]
        if img.ndim == 3:
            img = img[:, :, 0]

        # Normalizes pixel intensities to 0–255 integer scale
        if np.issubdtype(img.dtype, np.floating) and img.max() <= 1.0:
            arr = np.rint(img * 255).astype(int)
        else:
            arr = img.astype(int)

        # Computes physical area (m^2) of a single grid cell
        res = meta['resolution']    # metres per pixel/cell.
        cell_area = res * res       # area of one cell in square metres.

        # Counts occupied cells
        n_occ = int(np.sum(arr < 89))   # Dark pixels (intensity < 89) = occupied cells.
        n_free = int(np.sum(arr > 205)) # Light pixels (intensity > 205) = free space cells.
        n_unk = int(np.sum((arr >= 89) & (arr <= 205))) # Mid-gray pixels (89..205) = unknown/unclassified cells.
        total = arr.size    # Total number of cells in the map image.

        # Converts cell counts into square meters and percentages
        free_area = n_free * cell_area
        occ_area = n_occ * cell_area
        known_area = (n_free + n_occ) * cell_area
        free_pct = 100.0 * n_free / total if total else 0.0
        occ_pct = 100.0 * n_occ / total if total else 0.0
        unknown_pct = 100.0 * n_unk / total if total else 0.0
        resolution = res
        # All area metrics in square metres and cell percentages.

    # ----------------------------------------------
    # F. Parse Optional Manual Rubric Notes (notes.md)
    # ----------------------------------------------
    notes = os.path.join(trial_dir, 'notes.md')
    if os.path.exists(notes):
        with open(notes, errors='ignore') as f:
            nt = f.read()
        ntl = nt.lower()
        if 'mission completed? yes' in ntl or 'mission complete' in ntl:
            mission_success = 'Yes'
        elif 'mission completed? no' in ntl:
            mission_success = 'No'
        if 'ward stop: yes' in ntl:
            ward_stop_noted = 'Yes'
        elif 'ward stop: no' in ntl:
            ward_stop_noted = 'No'
        for line in nt.splitlines():
            if line.lower().startswith('lidar obstacles:'):
                lidar_obs_noted = line.split(':', 1)[1].strip()
                break

    # ----------------------------------------------
    # G. Parse Frontier Exploration Log Counts (frontier.log, SLAM runs only)
    # ----------------------------------------------
    frontier_counts = {}
    fl = os.path.join(trial_dir, 'frontier.log')
    if os.path.exists(fl):
        import re
        txt = open(fl, errors='ignore').read()
        frontier_counts['dispatched'] = len(re.findall(r'Sending frontier goal', txt))
        frontier_counts['reached'] = len(re.findall(r'Frontier goal reached', txt))
        frontier_counts['canceled'] = len(re.findall(r'canceled|timeout|blocked|preempted', txt, re.I))
        frontier_counts['completed'] = bool(re.search(r'No more frontiers|exploration_complete', txt, re.I))

    # ----------------------------------------------
    # H. Format & Write Final Report to metrics.txt
    # ----------------------------------------------
    lines.append("")
    lines.append("== Timing ==")
    lines.append(f"Bag recording Duration (s): {duration:.2f}")

    lines.append("")
    lines.append("== Odometry ==")
    lines.append(f"Odom samples: {odom_samples}")
    lines.append(f"Path length from bag (m): {bag_path_len:.2f}")
    lines.append(f"Peak speed from bag (m/s): {peak_speed:.2f}")
    if csv_len is not None:
        lines.append(f"Path length from CSV (m): {csv_len:.2f}")

    if outbound_len is not None:
        lines.append("")
        lines.append("== Split Mission Metrics ==")
        lines.append(f"Outbound duration (s): {outbound_dur:.2f}")
        lines.append(f"Outbound path length (m): {outbound_len:.2f}")
        lines.append(f"Destination pause duration (s): {pause_duration:.2f}")
        lines.append(f"Return duration (s): {return_dur:.2f}")
        lines.append(f"Return path length (m): {return_len:.2f}")
        lines.append(f"Total mission duration (s): {total_dur_split:.2f}")
        lines.append(f"Total mission path length (m): {total_len_split:.2f}")

    lines.append("")
    lines.append("== Map ==")
    lines.append(f"Map resolution (m/cell): {resolution:.4f}")
    lines.append(f"Free area (m^2): {free_area:.2f} ({free_pct:.2f}%)")
    lines.append(f"Occupied area (m^2): {occ_area:.2f} ({occ_pct:.2f}%)")
    lines.append(f"Known area (m^2): {known_area:.2f}")
    lines.append(f"Unknown proportion (%): {unknown_pct:.2f}")

    lines.append("")
    lines.append("== Events ==")
    lines.append(f"Recoveries (from /behavior_tree_log): {recoveries}")
    lines.append(f"Approx collision /rosout hits: {collision_hits}")
    if mission_success is not None:
        lines.append(f"Mission success (from notes): {mission_success}")
    if ward_stop_noted is not None:
        lines.append(f"Ward/bed stop (from notes): {ward_stop_noted}")
    if lidar_obs_noted is not None:
        lines.append(f"LiDAR obstacles (from notes): {lidar_obs_noted}")
    if frontier_counts:
        lines.append("")
        lines.append("== Frontier (from frontier.log) ==")
        for k, v in frontier_counts.items():
            lines.append(f"{k}: {v}")

    # Writes all accumulated metric lines to metrics.txt in the trial folder
    with open(out_path, 'w') as f:
        f.write('\n'.join(lines) + '\n')
        # Write all metrics into metrics.txt in the trial folder.

    print(f"Wrote {out_path}")


if __name__ == '__main__':
    if len(sys.argv) < 2:
        print("Usage: metrics_all.py <trial_dir>")
        sys.exit(1)
    analyze_trial(sys.argv[1])