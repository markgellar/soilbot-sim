import os
from launch import LaunchDescription
from launch_ros.parameter_descriptions import ParameterValue
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, RegisterEventHandler, SetEnvironmentVariable, TimerAction
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, EnvironmentVariable, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

from ament_index_python.packages import get_package_share_directory

from pathlib import Path

ARGUMENTS = [
    DeclareLaunchArgument('world_path', default_value=os.path.join(
                          get_package_share_directory('husky_gazebo'), 'worlds', 'soil_field.world')),
]


def generate_launch_description():

    gz_resource_path = SetEnvironmentVariable(name='GAZEBO_MODEL_PATH', value=[
                                                EnvironmentVariable('GAZEBO_MODEL_PATH',
                                                                    default_value=''),
                                                '/usr/share/gazebo-11/models/:',
                                                str(Path(get_package_share_directory('husky_description')).
                                                    parent.resolve())])

    # Lets the world find soil_field_heightmap.png via its relative file:// URI
    gz_world_resource_path = SetEnvironmentVariable(name='GAZEBO_RESOURCE_PATH', value=[
                                                EnvironmentVariable('GAZEBO_RESOURCE_PATH',
                                                                    default_value='/usr/share/gazebo-11'),
                                                ':',
                                                os.path.join(get_package_share_directory('husky_gazebo'),
                                                             'worlds')])

    # Launch args
    world_path = LaunchConfiguration('world_path')
    prefix = LaunchConfiguration('prefix')

    config_husky_velocity_controller = PathJoinSubstitution(
        [FindPackageShare("husky_control"), "config", "control.yaml"]
    )

    # Get URDF via xacro
    robot_description_content = Command(
        [
            PathJoinSubstitution([FindExecutable(name="xacro")]),
            " ",
            PathJoinSubstitution(
                [FindPackageShare("husky_description"), "urdf", "husky.urdf.xacro"]
            ),
            " ",
            "name:=husky",
            " ",
            "prefix:=''",
            " ",
            "is_sim:=true",
            " ",
            "gazebo_controllers:=",
            config_husky_velocity_controller,
        ]
    )
    robot_description = {"robot_description": ParameterValue(robot_description_content, value_type=str)}

    spawn_husky_velocity_controller = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['husky_velocity_controller', '-c', '/controller_manager'],
        output='screen',
    )

    node_robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[{'use_sim_time': True}, robot_description],
    )

    spawn_joint_state_broadcaster = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', '-c', '/controller_manager'],
        output='screen',
    )

    # Make sure spawn_husky_velocity_controller starts after spawn_joint_state_broadcaster
    diffdrive_controller_spawn_callback = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=spawn_joint_state_broadcaster,
            on_exit=[spawn_husky_velocity_controller],
        )
    )
    # Gazebo server
    gzserver = ExecuteProcess(
        cmd=['gzserver',
             '-s', 'libgazebo_ros_init.so',
             '-s', 'libgazebo_ros_factory.so',
             world_path],
        output='screen',
    )

    # Gazebo client
    gzclient = ExecuteProcess(
        cmd=['gzclient'],
        output='screen',
        # condition=IfCondition(LaunchConfiguration('gui')),
    )

    # Spawn robot
    spawn_robot = TimerAction(
        period=5.0,
        actions=[
            Node(
                package='gazebo_ros',
                executable='spawn_entity.py',
                name='spawn_husky',
                arguments=['-entity',
                        'husky',
                        '-topic',
                        'robot_description',
                        '-x', '-23',
                        '-y', '23',
                        '-z', '0.5',
                        # The heightmap world can take 30+ s to load; the default 30 s wait is too short
                        '-timeout', '120',
                        ],
                output='screen',
            )
        ]
    )

    # EKF (robot_localization) with sim overrides on top of husky_control's localization.yaml.
    # Skid-steer slip makes wheel-odometry yaw unreliable, so wheels give only linear velocity
    # and the simulated IMU's gyro gives yaw rate. The EKF publishes odom -> base_link.
    node_ekf = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_node',
        output='screen',
        parameters=[
            PathJoinSubstitution([FindPackageShare('husky_control'), 'config', 'localization.yaml']),
            {
                'use_sim_time': True,
                'publish_tf': True,
                'odom0': 'husky_velocity_controller/odom',
                'odom0_config': [False, False, False,
                                 False, False, False,
                                 True, True, False,
                                 False, False, False,
                                 False, False, False],
                'imu0': 'imu/data_raw',
                'imu0_config': [False, False, False,
                                False, False, False,
                                False, False, False,
                                True, True, True,
                                False, False, False],
                'imu0_differential': False,
            },
        ],
    )

    # Launch husky_control/teleop_base.launch.py which is various ways to tele-op
    # the robot but does not include the joystick. Also, has a twist mux.
    launch_husky_teleop_base = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
        [FindPackageShare("husky_control"), 'launch', 'teleop_base.launch.py'])))

    ld = LaunchDescription(ARGUMENTS)
    ld.add_action(gz_resource_path)
    ld.add_action(gz_world_resource_path)
    ld.add_action(node_robot_state_publisher)
    ld.add_action(spawn_joint_state_broadcaster)
    ld.add_action(diffdrive_controller_spawn_callback)
    ld.add_action(gzserver)
    ld.add_action(gzclient)
    ld.add_action(spawn_robot)
    ld.add_action(node_ekf)
    ld.add_action(launch_husky_teleop_base)

    print("Nodes in LaunchDescription:")
    for action in ld.entities:
        print(action)

    return ld
