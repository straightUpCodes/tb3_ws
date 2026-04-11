#!/usr/bin/env python3

import sys
import yaml
import os
import rclpy
from math import sin, cos, atan2, degrees, radians
from geometry_msgs.msg import PoseStamped, Point
from evaluator_interfaces.srv import StartCleaning
from std_srvs.srv import Trigger
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from ament_index_python.packages import get_package_share_directory
import time
# For plotting
import matplotlib.pyplot as plt
# For image processing
from PIL import Image
import numpy as np

# --- Robot initial pose ---
INITIAL_POSE_X = -2.0
INITIAL_POSE_Y = -0.5
INITIAL_POSE_Z_QUAT = 0.0
INITIAL_POSE_W_QUAT = 1.0

# --- Coverage pattern ---
LANE_OVERLAP = 0.05 # fraction of lane width to overlap adjacent lanes
WALL_CLEARANCE = 0.15 # meters of clearance from room walls

# --- Obstacle checking ---
MIN_OBSTACLE_DIST = 0.3 # minimum clearance from any obstacle (meters)
OBSTACLE_RATIO_THRESHOLD = 0.1 # fraction of buffer region allowed to be occupied

# --- Map files ---
MAP_SUBDIR = 'maps'
MAP_YAML_FILE = 'keepout_map.yaml'
MAP_DEFAULT_IMAGE = 'keepout_map.pgm'
MAP_DEFAULT_RESOLUTION = 0.05
MAP_DEFAULT_ORIGIN = [-7.48, -5.06, 0]

# --- Navigation feedback loop ---
FEEDBACK_SLEEP_INTERVAL = 0.1 # seconds between feedback polls

def load_room_data(room_name: str):
    """Parses room_params.yaml for boundaries and navigation goals."""
    try:
        package_dir = get_package_share_directory('autonomous_vacuum')
        yaml_path = os.path.join(package_dir, 'config', 'room_params.yaml')
        with open(yaml_path, 'r') as file:
            params = yaml.safe_load(file)['ros__parameters']
            for room in params['rooms']:
                if room['name'] == room_name:
                    return room, params['robot_size']
            print(f"Error: Room '{room_name}' not found.")
            sys.exit(1)
    except Exception as e:
        print(f"File Error: {e}")
        sys.exit(1)

def make_pose(nav, x, y, z_quat, w_quat):
    p = PoseStamped()
    p.header.frame_id = 'map'
    p.header.stamp = nav.get_clock().now().to_msg()
    p.pose.position.x = float(x)
    p.pose.position.y = float(y)
    p.pose.orientation.z = float(z_quat)
    p.pose.orientation.w = float(w_quat)
    return p

def set_robot_start(nav):
    """Sets initial pose and waits for Nav2. Skips pose reset if already localized."""
    if not nav.initial_pose_received:
        print("Initializing robot localization...")
        initial_pose = make_pose(nav, INITIAL_POSE_X, INITIAL_POSE_Y, INITIAL_POSE_Z_QUAT, INITIAL_POSE_W_QUAT)
        nav.setInitialPose(initial_pose)
        nav.waitUntilNav2Active()
    else:
        print("Robot already localized, skipping initial pose.")

def main_goto():
    """Logic for the goto_room(room_name) command."""
    if len(sys.argv) < 2:
        print("Usage: ros2 run autonomous_vacuum goto_room <room_name>")
        return

    room_name = sys.argv[1]
    rclpy.init()
    nav = BasicNavigator()
    set_robot_start(nav)

    room, _ = load_room_data(room_name)
    goal = room['navigation_goal']
    target = make_pose(nav, goal[0], goal[1], goal[2], goal[3])

    print(f"Navigating to {room_name}...")
    nav.goToPose(target)

    while not nav.isTaskComplete():
        feedback = nav.getFeedback()
        if feedback:
            print(f"Distance remaining: {feedback.distance_remaining:.2f} m", end="\r")

    result = nav.getResult()
    if result == TaskResult.SUCCEEDED:
        print(f"\nSuccessfully reached the {room_name}.")
    else:
        print(f"\nFailed to reach {room_name}.")
    
    nav.destroyNode()
    rclpy.shutdown()

def get_room_bounds(boundary_points):
    """Extract min/max x and y from boundary points."""
    xs = [p[0] for p in boundary_points]
    ys = [p[1] for p in boundary_points]
    return min(xs), max(xs), min(ys), max(ys)

def generate_grid_cells(boundary_points, cell_width, lane_overlap=LANE_OVERLAP, wall_clearance=WALL_CLEARANCE):
    """
    Generate grid cells in boustrophedon pattern with wall clearance.
    Lanes are oriented along the longer room dimension to minimise turns.

    Args:
        boundary_points: List of [x, y] corner points defining room
        cell_width: Width of each cell (robot width) - used for lane and travel spacing (width used to keep spacing conservative even length wise)
        lane_overlap: Percentage of lane overlap
        wall_clearance: Clearance distance from walls in meters

    Returns:
        List of cell centers in boustrophedon order
    """
    min_x, max_x, min_y, max_y = get_room_bounds(boundary_points)
    
    # Apply wall clearance
    min_x += wall_clearance
    max_x -= wall_clearance
    min_y += wall_clearance
    max_y -= wall_clearance
    
    lane_width = cell_width * (1 - lane_overlap)

    # "lane axis" = the short dimension (steps between lanes).
    # "travel axis" = the long dimension (robot drives along this within each lane).
    lane_min, lane_max = min_x, max_x
    travel_min, travel_max = min_y, max_y
    def make_cell(travel, lane): return (lane, travel)

    cells = []
    lane_num = 0
    current_lane = lane_min + cell_width / 2

    while current_lane <= lane_max:
        lane_cells = []
        current_travel = travel_min + cell_width / 2
        while current_travel <= travel_max:
            lane_cells.append(make_cell(current_travel, current_lane))
            current_travel += cell_width
        # Align last cell to room edge if there's a gap
        if current_travel - cell_width < travel_max:
            last_travel = travel_max - cell_width / 2
            if not lane_cells or abs(last_travel - lane_cells[-1][1]) > cell_width / 2:
                lane_cells.append(make_cell(last_travel, current_lane))
            else:
                lane_cells[-1] = make_cell(last_travel, current_lane)
        # Reverse alternate lanes for boustrophedon pattern
        if lane_num % 2 == 1:
            lane_cells.reverse()
        # Avoid duplicate waypoints at lane transitions
        if cells and lane_cells:
            if abs(cells[-1][0] - lane_cells[0][0]) < 1e-3 and abs(cells[-1][1] - lane_cells[0][1]) < 1e-3:
                lane_cells = lane_cells[1:]
        cells.extend(lane_cells)
        current_lane += lane_width
        lane_num += 1
    return cells

def is_cell_free(nav, cell_x, cell_y, map_image=None, map_metadata=None, min_obstacle_dist=MIN_OBSTACLE_DIST):
    """
    Check if a cell is free of obstacles using the map mask image.
    
    Args:
        nav: BasicNavigator instance
        cell_x, cell_y: Cell center coordinates in world frame
        robot_size: Robot width for buffer checking
        map_image: Loaded PIL Image object (cached)
        map_metadata: Dict with 'resolution' and 'origin' keys
        inflation_factor: Factor to inflate robot footprint for conservative obstacle checks
    
    Returns:
        True if cell is free (white in mask), False if obstacle detected (black in mask)
    """
    if map_image is None or map_metadata is None:
        return True
    
    try:
        resolution = map_metadata['resolution']
        origin_x, origin_y = map_metadata['origin'][0], map_metadata['origin'][1]
        
        # Convert world coordinates to image pixel coordinates
        # Image coordinates: origin is at top-left, y increases downward
        # World coordinates: origin is near center, y increases upward
        pixel_x = int((cell_x - origin_x) / resolution)
        pixel_y = int((origin_y + map_metadata['map_height'] * resolution - cell_y) / resolution)
        
        # Check bounds
        if pixel_x < 0 or pixel_y < 0 or pixel_x >= map_image.width or pixel_y >= map_image.height:
            print(f"Warning: Cell ({cell_x:.2f}, {cell_y:.2f}) is outside map bounds (pixel: {pixel_x}, {pixel_y})")
            return True
        
        # Sample a region around the cell center to check for obstacles.
        # Inflate robot footprint for conservative free-space validation.
        min_dist_pixels = int(min_obstacle_dist / resolution)

        img_array = np.array(map_image)
        if len(img_array.shape) == 3:
            img_array = np.mean(img_array, axis=2)


        # Check for minimum distance to any obstacle pixel in a larger region
        x_min_dist = max(0, pixel_x - min_dist_pixels)
        x_max_dist = min(map_image.width, pixel_x + min_dist_pixels + 1)
        y_min_dist = max(0, pixel_y - min_dist_pixels)
        y_max_dist = min(map_image.height, pixel_y + min_dist_pixels + 1)
        region_dist = img_array[y_min_dist:y_max_dist, x_min_dist:x_max_dist]
        # Find all obstacle pixels in this region
        obstacle_indices = np.argwhere(region_dist < 128)
        if obstacle_indices.size > 0:
            dists = np.sqrt(
                (obstacle_indices[:, 1] + x_min_dist - pixel_x) ** 2 +
                (obstacle_indices[:, 0] + y_min_dist - pixel_y) ** 2
            )
            if np.any(dists * resolution < min_obstacle_dist):
                return False

        return True
        
    except Exception as e:
        print(f"Warning: Could not check cell ({cell_x}, {cell_y}): {e}")
        return True


def load_map_data():
    """Load the map image and metadata."""
    try:
        package_dir = get_package_share_directory('autonomous_vacuum')
        
        # Load map metadata from YAML
        yaml_path = os.path.join(package_dir, MAP_SUBDIR, MAP_YAML_FILE)
        with open(yaml_path, 'r') as file:
            yaml_data = yaml.safe_load(file)

        image_filename = yaml_data.get('image', MAP_DEFAULT_IMAGE)
        image_path = os.path.join(package_dir, MAP_SUBDIR, image_filename)
        map_image = Image.open(image_path)

        map_metadata = {
            'resolution': yaml_data.get('resolution', MAP_DEFAULT_RESOLUTION),
            'origin': yaml_data.get('origin', MAP_DEFAULT_ORIGIN),
            'map_height': map_image.height,
            'map_width': map_image.width
        }
        
        print(f"Loaded map: {image_path}")
        print(f"Map size: {map_image.width}x{map_image.height} pixels")
        print(f"Map resolution: {map_metadata['resolution']} m/pixel")
        print(f"Map origin: {map_metadata['origin']}")
        
        return map_image, map_metadata
        
    except Exception as e:
        print(f"Error loading map: {e}")
        return None, None

def cells_to_waypoints(nav, cells):
    """Convert cell centers to PoseStamped waypoints."""
    waypoints = []
    prev_z, prev_w = INITIAL_POSE_Z_QUAT, INITIAL_POSE_W_QUAT
    # Detect which axis is the lane axis (perpendicular to travel direction).
    # Within a lane the travel coordinate changes; the lane coordinate is constant.
    # Compare the first two cells: the axis with the larger delta is the travel axis.
    if len(cells) >= 2 and abs(cells[1][0] - cells[0][0]) > abs(cells[1][1] - cells[0][1]):
        lane_coord_idx = 1  # travel is along x → lane axis is y
    else:
        lane_coord_idx = 0  # travel is along y → lane axis is x
    lane_end_indices = {
        i for i in range(len(cells))
        if i == len(cells) - 1 or abs(cells[i+1][lane_coord_idx] - cells[i][lane_coord_idx]) > 1e-6
    }

    for i, (x, y) in enumerate(cells):
        # Default: compute orientation toward next waypoint
        if i < len(cells) - 1:
            dx = cells[i+1][0] - x
            dy = cells[i+1][1] - y
            yaw = atan2(dy, dx)
            z = sin(yaw / 2)
            w = cos(yaw / 2)
        else:
            z, w = prev_z, prev_w
        # Last waypoint of a lane holds its previous orientation (avoids spinning at lane ends, improves clean time)
        if i in lane_end_indices and i > 0:
            z, w = prev_z, prev_w
        pose = make_pose(nav, x, y, z, w)
        waypoints.append(pose)
        prev_z, prev_w = z, w
    return waypoints

def call_start_eval(nav, boundary_points):
    """Call /start_eval with the room's boundary points."""
    client = nav.create_client(StartCleaning, '/start_eval')
    if not client.wait_for_service(timeout_sec=5.0):
        print("Warning: /start_eval service not available")
        return
    request = StartCleaning.Request()
    request.boundary_points = [
        Point(x=float(p[0]), y=float(p[1]), z=0.0) for p in boundary_points
    ]
    future = client.call_async(request)
    rclpy.spin_until_future_complete(nav, future, timeout_sec=5.0)
    if future.result() is not None:
        print(f"start_eval: {future.result().message}")
    else:
        print("Warning: /start_eval call failed")


def call_stop_eval(nav):
    """Call /stop_eval to end the evaluation."""
    client = nav.create_client(Trigger, '/stop_eval')
    if not client.wait_for_service(timeout_sec=5.0):
        print("Warning: /stop_eval service not available")
        return
    future = client.call_async(Trigger.Request())
    rclpy.spin_until_future_complete(nav, future, timeout_sec=5.0)
    if future.result() is not None:
        print(f"stop_eval: {future.result().message}")
    else:
        print("Warning: /stop_eval call failed")


def main_clean():
    """Clean room using boustrophedon motion pattern."""
    if len(sys.argv) < 2:
        print("Usage: ros2 run autonomous_vacuum clean_room <room_name>")
        return

    room_name = sys.argv[1]
    rclpy.init()
    nav = BasicNavigator()
    set_robot_start(nav)

    # Load room data and robot size
    room, robot_size = load_room_data(room_name)
    boundary_points = room['boundary_points']
    cell_width = robot_size['width']
    cell_length = robot_size['length']

    # Load map data for obstacle checking
    map_image, map_metadata = load_map_data()

    print(f"Cleaning {room_name}...")
    print(f"Robot size: {cell_width}m wide x {cell_length}m long")

    # Generate boustrophedon grid cells
    cells = generate_grid_cells(boundary_points, cell_width)
    print(f"Generated {len(cells)} waypoints in boustrophedon pattern")
    
    # Filter out cells with obstacles and convert to waypoints
    free_cells = [cell for cell in cells if is_cell_free(nav, cell[0], cell[1], map_image, map_metadata)]
    print(f"Navigating through {len(free_cells)} free cells (skipped {len(cells) - len(free_cells)} cells with obstacles)")
    
    if not free_cells:
        print("No free cells to navigate!")
        nav.destroyNode()
        rclpy.shutdown()
        return
    
    # Convert to PoseStamped waypoints
    waypoints = cells_to_waypoints(nav, free_cells)

    # Follow waypoints
    print("Following boustrophedon waypoints...")
    nav.followWaypoints(waypoints)

    # Wait for completion; trigger evaluation once waypoint 2 starts
    eval_started = False
    while not nav.isTaskComplete():
        feedback = nav.getFeedback()
        if feedback:
            print(f"Current waypoint: {feedback.current_waypoint + 1}/{len(waypoints)}", end="\r")
            if not eval_started and feedback.current_waypoint > 1:
                call_start_eval(nav, boundary_points)
                eval_started = True
        time.sleep(FEEDBACK_SLEEP_INTERVAL)
    
    nav.getResult()

    # Collect missed waypoints from the action result
    missed_indices = []
    action_result = nav.result_future.result().result
    if hasattr(action_result, 'missed_waypoints'):
        missed_indices = list(action_result.missed_waypoints)

    # Retry each missed waypoint once
    still_failed = []
    if missed_indices:
        print(f"\nRetrying {len(missed_indices)} missed waypoint(s)...")
        for idx in missed_indices:
            wp = waypoints[idx]
            x = wp.pose.position.x
            y = wp.pose.position.y
            print(f"  Retrying waypoint {idx + 1}/{len(waypoints)} ({x:.2f}, {y:.2f})...")
            nav.goToPose(wp)
            while not nav.isTaskComplete():
                time.sleep(FEEDBACK_SLEEP_INTERVAL)
            if nav.getResult() == TaskResult.SUCCEEDED:
                print(f"  Waypoint {idx + 1} succeeded on retry.")
            else:
                still_failed.append(idx + 1)
                print(f"  Waypoint {idx + 1} failed on retry.")

    call_stop_eval(nav)

    if still_failed:
        print(f"\nCleaning complete. Permanently skipped waypoints: {still_failed}")
    else:
        print(f"\nSuccessfully cleaned {room_name}!")

    nav.destroyNode()
    rclpy.shutdown()