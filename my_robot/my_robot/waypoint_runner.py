import os
import sys
import math
import yaml
import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from ament_index_python.packages import get_package_share_directory


def load_waypoints(path):
    with open(path) as f:
        data = yaml.safe_load(f)
        
    frame_id = data.get('frame_id', 'map')
    waypoints = data.get('waypoints', [])

    if not waypoints:
        raise ValueError('No waypoints given, robot has no path')

    for i, waypoint in enumerate(waypoints):
        if not isinstance(waypoint.get('x'), (int, float)):
            raise ValueError(f"Waypoint {i} does not have a valid x value.")
        
        if not isinstance(waypoint.get('y'), (int, float)):
            raise ValueError(f"Waypoint {i} does not have a valid y value.")

        if "yaw" in waypoint:
            if not isinstance(waypoint.get('yaw'), (int, float)):
                raise ValueError(f"Waypoint {i} does not have a valid yaw value.")

        waypoint.setdefault('name', f'waypoint{i}')

    return frame_id, waypoints


def make_pose(navigator, frame_id, x, y, yaw):
    pose = PoseStamped()

    pose.header.frame_id = frame_id
    pose.header.stamp = navigator.get_clock().now().to_msg()
    
    pose.pose.position.x = float(x)
    pose.pose.position.y = float(y)

    pose.pose.orientation.z = math.sin(yaw/2)
    pose.pose.orientation.w = math.cos(yaw/2)

    return pose


def main():
    if len(sys.argv) > 1:
        path = sys.argv[1]
    else:
        path = os.path.join(
            get_package_share_directory('my_robot'), 'config', 'sample_points.yaml'
        )

    frame_id, waypoints = load_waypoints(path)

    rclpy.init()

    navigator = BasicNavigator()
    navigator.waitUntilNav2Active(localizer='bt_navigator')
    navigator.info(f"Loaded {len(waypoints)} waypoints in frame {frame_id}")


if __name__ == '__main__':
    main()