import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    my_robot_dir = get_package_share_directory('my_robot')
    husky_gazebo_dir = get_package_share_directory('husky_gazebo')

    rviz = LaunchConfiguration('rviz')

    rviz_arg = DeclareLaunchArgument(
        'rviz', default_value='true',
        description='Start Rviz',
        )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(husky_gazebo_dir, 'launch', 'gazebo.launch.py')
        )
    )

    ground_seg = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(my_robot_dir, 'launch', 'ground_segmentation.launch.py')
        )
    )

    gps_loc = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(my_robot_dir, 'launch', 'gps_localization.launch.py')
        )
    )

    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(my_robot_dir, 'launch', 'navigation.launch.py')
        )
    )

    pc2_to_scan = Node(
        package='pointcloud_to_laserscan',
        executable='pointcloud_to_laserscan_node',
        name='pointcloud_to_laserscan',
        output='screen',
        parameters=[os.path.join(my_robot_dir, 'config', 'pc2_to_scan.yaml')],
        remappings=[('cloud_in', '/patchworkpp/nonground')],
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        output='screen',
        arguments=['-d', os.path.join(my_robot_dir, 'rviz', 'soilbot.rviz')],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(rviz),
    )

    delayed_nav = TimerAction(
        period=40.0,
        actions=[nav2, rviz_node],
    )

    return LaunchDescription([
        rviz_arg,
        gazebo,
        ground_seg,
        pc2_to_scan,
        gps_loc,
        delayed_nav,
    ])