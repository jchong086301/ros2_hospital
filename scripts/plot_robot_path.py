#!/usr/bin/env python3
# ======================
# Usage:
# python3 /ros2_ws_2/scripts/plot_robot_path.py \
#   /ros2_ws_2/experiments/Navigation_Static/N1_M1 \
#   map_M1.yaml \
#   nav_path.csv \
#   S
# ======================
# Imports standard libraries for CLI arguments, file paths, CSV reading, and YAML metadata parsing
import sys, os, csv, yaml

# Imports Matplotlib modules for plotting the map image, trajectory lines, and obstacle shapes
import matplotlib.pyplot as plt
import matplotlib.image as mpimg
import matplotlib.patches as patches

# ==================================================
# Helper function to read Duration & Path Length from metrics.txt
# ==================================================
def read_metrics_summary(folder, is_mapping=False):
    metrics_path = os.path.join(folder, 'metrics.txt')
    if not os.path.exists(metrics_path):
        return None

    vals = {}
    with open(metrics_path, 'r') as f:
        for line in f:
            if ':' in line:
                k, v = line.split(':', 1)
                vals[k.strip()] = v.strip()

    if is_mapping:
        dur = vals.get('Bag recording Duration (s)', 'N/A')
        plen = vals.get('Path length from CSV (m)', 'N/A')
        return f"Duration: {dur} s\nPath Length: {plen} m"
    else:
        dur = vals.get('Total mission duration (s)', vals.get('Bag recording Duration (s)', 'N/A'))
        plen = vals.get('Path length from CSV (m)', 'N/A')
        out_dur = vals.get('Outbound duration (s)', '')
        ret_dur = vals.get('Return duration (s)', '')
        if out_dur and ret_dur:
            return (
                f"Total Duration: {dur} s (Out: {out_dur} s | Ret: {ret_dur} s)\n"
                f"Total Path Length: {plen} m"
            )
        return f"Total Duration: {dur} s\nTotal Path Length: {plen} m"

# ==================================================
# Plotting function to overlay robot path on the 2D map
# ==================================================
def plot_robot_path(folder, map_yaml=None, path_csv='nav_path.csv', scenario_arg=None):
    # ----------------------------------------------
    # A. Locate & Validate Input Files
    # ----------------------------------------------
    # If no map YAML filename was passed, auto-search the folder for any 'map_*.yaml' file
    if map_yaml is None:
        y = [f for f in os.listdir(folder) if f.startswith('map_') and f.endswith('.yaml')]
        if not y:
            print("No map yaml in", folder)
            return
        map_yaml = y[0]

    # Builds full file paths to the map YAML, map PGM image, and recorded trajectory CSV
    yaml_path = os.path.join(folder, map_yaml)
    pgm_path = yaml_path.replace('.yaml', '.pgm')
    csv_path = os.path.join(folder, path_csv)

    # Stops cleanly if the trajectory CSV file is missing
    if not os.path.exists(csv_path):
        print("No path csv:", csv_path)
        return

    # ----------------------------------------------
    # B. Load Map Metadata & Convert Pixels to Meters
    # ----------------------------------------------
    # Opens and parses the map's YAML metadata safely using a 'with' block
    with open(yaml_path, 'r') as f:
        meta = yaml.safe_load(f)
    img = mpimg.imread(pgm_path)    # Loads the grayscale occupancy grid image (.pgm) as a 2D pixel array
    res = meta['resolution']        # Reads map scale (meters per pixel)
    ox = meta['origin'][0]          # Reads bottom-left origin coordinates (ox, oy) in meters
    oy = meta['origin'][1]
    extent = [ox, ox + img.shape[1]*res, oy, oy + img.shape[0]*res] # Calculates the real-world bounding box [xmin, xmax, ymin, ymax] in meters so Matplotlib aligns with ROS coordinates

    # ----------------------------------------------
    # C. Load Robot Trajectory Points Safely
    # ----------------------------------------------
    # Reads all recorded (x, y) rows from the CSV file safely
    with open(csv_path, 'r') as f:
        rows = list(csv.DictReader(f))

    # Prevents a crash if the CSV has headers but zero recorded points (e.g., an aborted run)
    if not rows:
        print("[WARN] Path CSV is empty, skipping plot:", csv_path)
        return

    # Extracts X and Y coordinate lists as floats for plotting
    xs = [float(r['x']) for r in rows]
    ys = [float(r['y']) for r in rows]

    # ----------------------------------------------
    # D. Plot Map Background, Robot Path & Start/Goal Markers
    # ----------------------------------------------
    fig, ax = plt.subplots(figsize=(8, 8))

    # Draws the occupancy grid flipped vertically (img[::-1, :]) with origin='lower' to match ROS's +Y-up coordinate system
    ax.imshow(img[::-1, :], cmap='gray', extent=extent, origin='lower')

    # Coordinates for Entrance (Start) and Ward Bed (Destination) matching send_mission.py
    start_x, start_y = 0.0, 0.0
    dest_x, dest_y = 13.0, -5.5
    is_mapping = (path_csv == 'mapping_path.csv')

    # For navigation runs, split the path at the point closest to the ward into Outbound (solid) and Return (dotted)
    if not is_mapping and len(xs) > 2:
        # Finds the index where the robot reached closest to (dest_x, dest_y)
        split_idx = min(
            range(len(xs)),
            key=lambda i: (xs[i] - dest_x) ** 2 + (ys[i] - dest_y) ** 2
        )

        # Plots Outbound leg (Entrance -> Ward) as a solid blue line
        ax.plot(xs[:split_idx + 1], ys[:split_idx + 1],
                color='tab:blue', linestyle='-', lw=1.6, label='Outbound path')

        # Plots Return leg (Ward -> Entrance) as a dotted/dashed blue line
        ax.plot(xs[split_idx:], ys[split_idx:],
                color='tab:blue', linestyle=':', lw=1.8, label='Return path')
    else:
        # For SLAM mapping runs, plots the single exploration path as a solid blue line
        ax.plot(xs, ys, color='tab:blue', linestyle='-', lw=1.5, label='Robot path')

    # Plots the Start (Entrance) location as a bright green circle on top of the path line (zorder=5)
    ax.scatter(
        start_x, start_y, 
        color='limegreen', edgecolor='black',
        s=90, marker='o',
        zorder=5,
        label='Start (Entrance)'
        )

    # Plots the Destination (Ward) star marker ONLY on navigation runs (skips it on SLAM mapping_path.csv)
    if not is_mapping:
        ax.scatter(
            dest_x, dest_y, color='gold', edgecolor='black',
            s=130, marker='*',
            zorder=5,
            label='Destination (Ward)'
            )
    
    # ----------------------------------------------
    # E. Determine Scenario & Draw Obstacle Overlays
    # ----------------------------------------------
    # Determine scenario from folder name:
    base = os.path.basename(os.path.normpath(folder))

    # Uses the explicit CLI scenario argument if passed; otherwise falls back to inspecting the parent folder name
    if scenario_arg:
        scenario_code = scenario_arg.upper()
    else:
        parent = os.path.basename(os.path.dirname(os.path.normpath(folder))).lower()
        if 'baseline' in parent: scenario_code = 'B'
        elif 'static' in parent: scenario_code = 'S'
        elif 'dynamic' in parent: scenario_code = 'D'
        elif 'lidar' in parent or 'camera' in parent: scenario_code = 'LC'
        else:
            scenario_code = base.split('_')[1] if '_' in base else ''

    # 1. Draw the 3 Original Baseline Obstacles on ALL navigation plots
    # Format: (center_x, center_y, size_x, size_y, yaw_rad)
    fixed_obstacles = [
        (11.7,  4.6, 0.65, 0.65, 0.0),  # Wheelchair 1
        (11.7, -5.4, 0.65, 0.65, 0.0),  # Wheelchair 2
    ]
    cart_original = (9.6, -3.3, 1.00, 0.50, 0.0)         # Medical Cart 1 in Baseline ('B')
    cart_shifted_s  = (6.95, -2.15, 1.00, 0.50, 1.5708)  # Medical Cart 1 in Static ('S')
    cart_shifted_lc = (11.8, -2.7,  1.00, 0.50, 1.5708)  # Medical Cart 1 in Lidar_Camera ('LC')

    if not is_mapping:
        # Select active vs. vacated obstacle positions per scenario
        if scenario_code == 'S':
            current_obstacles = fixed_obstacles + [cart_shifted_s]
            previous_obstacles = [cart_original]

        elif scenario_code == 'LC':
            current_obstacles = fixed_obstacles + [cart_shifted_lc]
            previous_obstacles = [cart_original]
        
        else:
            # Scenarios B and D use the unmodified Baseline layout
            current_obstacles = fixed_obstacles + [cart_original]
            previous_obstacles = []

        # Draw all CURRENT physical obstacles in solid red
        for i, (cx, cy, cw, ch, cyaw) in enumerate(current_obstacles):
            rect = patches.Rectangle(
                (cx - cw / 2, cy - ch / 2),
                cw, ch,
                angle=cyaw * 180.0 / 3.14159,
                rotation_point='center',
                facecolor='red',
                edgecolor='darkred',
                alpha=0.7,
                zorder=4,
                label='Obstacles' if i == 0 else None
            )
            ax.add_patch(rect)

        # Draw any PREVIOUS (vacated) obstacle location as a dotted outline box
        for i, (px, py, pw, ph, pyaw) in enumerate(previous_obstacles):
            prev_rect = patches.Rectangle(
                (px - pw / 2, py - ph / 2),
                pw, ph,
                angle=pyaw * 180.0 / 3.14159,
                rotation_point='center',
                facecolor='none',
                edgecolor='darkorange',
                linestyle=':',
                linewidth=1.8,
                zorder=4,
                label='Previous location' if i == 0 else None
            )
            ax.add_patch(prev_rect)

        # 2. Scenario 'D' (or 'LC'): Draw Dynamic Actor Patrol Trajectories
        if scenario_code in ('D', 'LC'):
            # Map coordinates converted from SDF (-y, x) -> (map_x, map_y)
            actor_paths = [
                ((2.5, -0.8), (2.5, -3.4)),  # human_actor_1: crosses corridor at x = 2.5
                ((9.0, -2.0), (4.0, -2.0)),  # human_actor_2: patrols along corridor at y = -2.0
            ]

            for i, ((x1, y1), (x2, y2)) in enumerate(actor_paths):
                # Draws the actor's patrol path as a dashed purple line
                ax.plot(
                    [x1, x2], [y1, y2],
                    color='purple',
                    linestyle='--',
                    linewidth=2.0,
                    zorder=4,
                    label='Dynamic obstacle path' if i == 0 else None
                )
                # Marks the two turnaround endpoints of the actor's patrol
                ax.scatter(
                    [x1, x2], [y1, y2],
                    color='purple',
                    edgecolor='black',
                    s=45,
                    marker='s',
                    zorder=5
                )

        # 3. Scenario 'LC': Draw Pink Medical Staff Marker in the Ward
        if scenario_code == 'LC':
            # Gazebo <pose>7.0 14.0 0.8</pose> converts to Map (14.0, -7.0)
            ax.scatter(
                14.0, -7.0,
                color='hotpink',
                edgecolor='black',
                s=110,
                marker='o',
                zorder=5,
                label='Medical staff'
            )

    # ----------------------------------------------
    # F. Format Labels, Metrics Callout Box, Legend & Save Output PNG
    # ----------------------------------------------
    # Sets chart title, axis labels, equal 1:1 aspect ratio (so rooms aren't stretched), and legend
    ax.set_title(base)
    ax.set_xlabel('Map x (m)')
    ax.set_ylabel('Map y (m)')
    ax.set_aspect('equal')
    ax.legend(loc='upper right')

    # Add Duration & Path Length callout box in the bottom-left corner
    summary_text = read_metrics_summary(folder, is_mapping=is_mapping)
    if summary_text:
        ax.text(
            0.03, 0.03,
            summary_text,
            transform=ax.transAxes,
            fontsize=8.5,
            fontweight='bold',
            color='#0f172a',
            va='bottom',
            ha='left',
            bbox=dict(boxstyle='round,pad=0.4', facecolor='white', edgecolor='#64748b', alpha=0.92),
            zorder=8
        )

    # Saves the final plot with the trial name prefix (e.g., N1_M1_path_plot.png)
    out = os.path.join(folder, f'{base}_path_plot.png')
    plt.savefig(out, dpi=200, bbox_inches='tight')
    plt.close()
    print("Saved", out)

# Standard Python entry-point guard
if __name__ == '__main__':
    folder = sys.argv[1]
    map_yaml = sys.argv[2] if len(sys.argv) > 2 else None
    path_csv = sys.argv[3] if len(sys.argv) > 3 else 'nav_path.csv'
    scenario_arg = sys.argv[4] if len(sys.argv) > 4 else None

    # Runs the plotting function with all parsed arguments
    plot_robot_path(folder, map_yaml, path_csv, scenario_arg)
