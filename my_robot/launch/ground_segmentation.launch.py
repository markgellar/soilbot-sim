from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    config = os.path.join(
        get_package_share_directory('my_robot'),
        'config',
        'ground_segmentation.yaml'
    )

    return LaunchDescription([
        Node(
            package='patchworkpp',
            executable='patchworkpp_node',
            name='patchworkpp',
            output='screen',
            parameters=[config],
            remappings=[('pointcloud_topic', '/ouster/points')]
        ),
    ])