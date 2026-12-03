import os
import sys
import math
import yaml
import rclpy
from robot_localization.srv import FromLL
from rclpy.qos import QoSProfile, DurabilityPolicy
from visualization_msgs.msg import Marker, MarkerArray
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
        if not isinstance(waypoint.get('lat'), (int, float)):
            raise ValueError(f"Waypoint {i} does not have a valid latitude.")
        
        if not isinstance(waypoint.get('lon'), (int, float)):
            raise ValueError(f"Waypoint {i} does not have a valid longitude.")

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


def latlon_to_map(navigator, lat, lon):
    client = navigator.create_client(FromLL, 'fromLL')
    while not client.wait_for_service(timeout_sec=1.0):
        navigator.info("waiting for /fromLL...")

    req = FromLL.Request()
    req.ll_point.latitude = float(lat)
    req.ll_point.longitude = float(lon)
    req.ll_point.altitude = 0.0

    future = client.call_async(req)
    rclpy.spin_until_future_complete(navigator, future)

    result = future.result()

    if result is None:
        raise RuntimeError(f"/fromLL failed for ({lat}, {lon})")

    return result.map_point.x, result.map_point.y


def publish_waypoint_markers(navigator, frame_id, waypoints):
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    pub = navigator.create_publisher(MarkerArray, 'waypoints', qos)

    markers = MarkerArray()

    for i, waypoint in enumerate(waypoints):
        marker = Marker()
        marker.header.frame_id = frame_id
        marker.ns = 'waypoints'
        marker.id = i * 2
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD

        marker.pose.position.x = float(waypoint['x'])
        marker.pose.position.y = float(waypoint['y'])
        marker.pose.orientation.w = 1.0

        marker.scale.x = 0.4
        marker.scale.y = 0.4
        marker.scale.z = 0.4
        marker.color.r = 1.0
        marker.color.a = 1.0

        markers.markers.append(marker)

        # labels
        label = Marker()
        label.header.frame_id = frame_id
        label.ns = 'waypoints'
        label.id = i * 2 + 1
        label.type = Marker.TEXT_VIEW_FACING
        label.action = Marker.ADD

        label.text = waypoint['name']
        label.pose.position.x = float(waypoint['x'])
        label.pose.position.y = float(waypoint['y'])
        label.pose.position.z = 0.6
        label.pose.orientation.w = 1.0

        label.scale.z = 0.4
        label.color.r = 1.0
        label.color.g = 1.0
        label.color.b = 1.0
        label.color.a = 1.0

        markers.markers.append(label)

    pub.publish(markers)
    return pub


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

    for waypoint in waypoints:
        waypoint['x'], waypoint['y'] = latlon_to_map(navigator, waypoint['lat'], waypoint['lon'])

    marker_pub = publish_waypoint_markers(navigator, frame_id, waypoints)

    for waypoint in waypoints:
        yaw = waypoint.get('yaw', 0.0)
        pose = make_pose(navigator, frame_id, waypoint['x'], waypoint['y'], yaw)

        navigator.info(f"Going to {waypoint['name']} waypoint...")
        navigator.goToPose(pose)

        while not navigator.isTaskComplete():
            pass

        result = navigator.getResult()
        if result == TaskResult.SUCCEEDED:
            navigator.info(f"{waypoint['name']} waypoint reached.")
        elif result == TaskResult.CANCELED:
            navigator.warn(f"{waypoint['name']} waypoint cancelled.")
        elif result == TaskResult.FAILED:
            navigator.error(f"SoilBot failed to reach {waypoint['name']} waypoint.")


if __name__ == '__main__':
    main()