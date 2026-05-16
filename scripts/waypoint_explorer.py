#!/usr/bin/env python3
"""
Waypoint-based arena explorer for comp.world.

Sends the robot to 3 strategic viewpoints that cover the entire arena
with the LiDAR (range ~3.5m). SLAM Toolbox maps as the robot moves.
Much faster than frontier exploration — no backtracking, deterministic.

Arena layout (see README for full diagram):
  Robot spawns at (0, 0) — middle section
  Waypoint 1: Room D  ( 2.0, -1.0) — right corridor
  Waypoint 2: Room E  (-1.0, -2.0) — lower room
  Waypoint 3: Room A  (-1.8,  0.5) — left corridor

Run: pixi run explore-wp
"""

import rclpy
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from geometry_msgs.msg import PoseStamped
import time
import subprocess


WAYPOINTS = [
    # (x, y, label)  — tuned for comp.world based on arena layout
    ( 2.0, -1.0, "Room D — right corridor"),
    (-1.0, -2.0, "Room E — lower room"),
    (-1.8,  0.5, "Room A — left corridor"),
]

GOAL_TIMEOUT_SEC = 60   # abort and move to next waypoint if stuck this long


def make_pose(navigator, x, y):
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.header.stamp = navigator.get_clock().now().to_msg()
    pose.pose.position.x = float(x)
    pose.pose.position.y = float(y)
    pose.pose.orientation.w = 1.0  # face east (LiDAR is 360deg so yaw doesn't matter)
    return pose


def go_to(navigator, x, y, label):
    print(f'\n→ Navigating to {label} ({x}, {y})')
    pose = make_pose(navigator, x, y)
    navigator.goToPose(pose)

    start = time.time()
    while not navigator.isTaskComplete():
        elapsed = time.time() - start
        if elapsed > GOAL_TIMEOUT_SEC:
            print(f'  ✗ Timeout after {GOAL_TIMEOUT_SEC}s — skipping waypoint')
            navigator.cancelTask()
            time.sleep(1.0)
            return False
        time.sleep(0.5)

    result = navigator.getResult()
    if result == TaskResult.SUCCEEDED:
        print(f'  ✓ Reached {label}')
        return True
    else:
        print(f'  ✗ Failed to reach {label} (result: {result}) — continuing')
        return False


def save_map():
    import os
    ws = os.environ.get('PIXI_PROJECT_ROOT', os.path.dirname(os.path.abspath(__file__)))
    out = os.path.join(ws, 'map', 'comp')
    print(f'\nSaving map to {out} ...')
    result = subprocess.run(
        ['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', out],
        capture_output=True, text=True
    )
    if 'Map saved' in result.stdout or 'Map saved' in result.stderr:
        print(f'Map saved to {out}.pgm and {out}.yaml')
    else:
        print(f'Map save may have failed — check {out}.pgm manually')


def main():
    rclpy.init()
    navigator = BasicNavigator()

    print('Waiting for Nav2 to become active...')
    navigator.waitUntilNav2Active(localizer='slam_toolbox')
    print('Nav2 active. Starting waypoint exploration.\n')

    start_time = time.time()

    for x, y, label in WAYPOINTS:
        go_to(navigator, x, y, label)
        time.sleep(1.0)  # brief pause to let LiDAR scan the area before moving on

    elapsed = time.time() - start_time
    print(f'\nAll waypoints done in {elapsed:.1f}s')

    save_map()

    rclpy.shutdown()


if __name__ == '__main__':
    main()
