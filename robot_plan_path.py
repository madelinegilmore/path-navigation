import argparse
import time
import numpy as np
from mbot_bridge.api import MBot

from src.graph import GridGraph, Cell
from src.graph_search import a_star_search, breadth_first_search, depth_first_search
from src.utils import generate_plan_file


GOAL_TOL = 0.1       # Distance (m) from the goal that counts as arriving.
DRIVE_TIMEOUT = 120  # Max time (s) to wait for the robot to finish the path.


def cells_to_poses(path, g):
    return [[*g.cell_to_pos(c.i, c.j), 0] for c in path]


def wait_until_arrived(robot, goal_xy):
    """drive_path() returns right away, so wait until the SLAM pose reaches the
    goal (or the timeout passes) before letting the program exit."""
    deadline = time.monotonic() + DRIVE_TIMEOUT
    while time.monotonic() < deadline:
        pose = robot.read_slam_pose()
        if pose is not None and len(pose) >= 2:
            dist = np.hypot(goal_xy[0] - pose[0], goal_xy[1] - pose[1])
            if dist < GOAL_TOL:
                print("Reached the goal!")
                return True
        time.sleep(0.2)
    print(f"Did not reach the goal within {DRIVE_TIMEOUT} seconds.")
    return False


def parse_args():
    parser = argparse.ArgumentParser(description="HelloRob Path Planning on the Robot.")
    parser.add_argument("-m", "--map", type=str, default="/home/mbot/current.map", help="Path to the map file.")
    parser.add_argument("--goal", type=float, nargs=2, default=[0, 0], help="Goal position.")
    parser.add_argument("-r", "--collision-radius", type=float, default=0.15, help="Collision radius (meters).")

    args = parser.parse_args()

    return args


if __name__ == "__main__":
    args = parse_args()

    # Create the GridGraph using the robot map. HINT: You may want to set a new
    # value for the collision radius than the default.
    graph = GridGraph(args.map, collision_radius=args.collision_radius)
    goal = graph.pos_to_cell(*args.goal)

    # Initialize the MBot object.
    robot = MBot()
    # Get the current SLAM pose and convert it to a start cell.
    start_pose = robot.read_slam_pose()
    start = graph.pos_to_cell(*start_pose[:2])

    path = breadth_first_search(graph, start, goal)

    if len(path) == 0:
        print("No path found. The robot will not move.")
    else:
        # Send the path to the robot.
        print(f"Found path of length {len(path)}. Driving to the goal!")
        poses = cells_to_poses(path, graph)
        try:
            robot.drive_path(poses)
            wait_until_arrived(robot, poses[-1][:2])
        except KeyboardInterrupt:
            print("Stopped by user.")
        finally:
            robot.stop()

    # Genererate the path file for visualization.
    generate_plan_file(graph, start, goal, path)
