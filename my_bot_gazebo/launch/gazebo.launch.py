from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, RegisterEventHandler, TimerAction
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    # Official coursework world
    world = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('assessment_bay'),
                'launch',
                'assessment_bay.launch.py'
            ])
        )
    )

    # Robot Xacro description
    urdf = PathJoinSubstitution([
        FindPackageShare('my_bot_description'),
        'urdf',
        'my_bot.urdf.xacro'
    ])

    robot_description = ParameterValue(
        Command(['xacro ', urdf]),
        value_type=str
    )

    # Publish robot description and TF
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True
        }]
    )

    # Spawn robot after Gazebo has started
    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-topic', 'robot_description',
            '-name', 'my_bot',
            '-x', '0.0',
            '-y', '-2.6',
            '-z', '0.05',
            '-Y', '1.5708'
        ],
        output='screen'
    )

    delayed_spawn = TimerAction(
        period=8.0,
        actions=[spawn_robot]
    )

    # Spawn joint_state_broadcaster and diff_drive_controller after robot spawns
    spawn_jsb = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_state_broadcaster',
            '--controller-manager', '/controller_manager',
            '--controller-manager-timeout', '60'
        ],
        parameters=[{'use_sim_time': True}],
        output='screen'
    )

    spawn_diff_drive = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'diff_drive_controller',
            '--controller-manager', '/controller_manager',
            '--controller-manager-timeout', '60'
        ],
        parameters=[{'use_sim_time': True}],
        output='screen'
    )
    delayed_controllers = TimerAction(
        period=3.0,
        actions=[spawn_jsb, spawn_diff_drive]
    )
    # Relay /cmd_vel <-> /diff_drive_controller/cmd_vel and /diff_drive_controller/odom <-> /odom
    relay_cmd_vel = Node(
        package='topic_tools',
        executable='relay',
        arguments=['/cmd_vel', '/diff_drive_controller/cmd_vel'],
        parameters=[{'use_sim_time': True}],
        output='screen'
    )

    relay_odom = Node(
        package='topic_tools',
        executable='relay',
        arguments=['/diff_drive_controller/odom', '/odom'],
        parameters=[{'use_sim_time': True}],
        output='screen'
    )

    # Bridge Gazebo clock and sensor topics to ROS 2
    bridge_config = PathJoinSubstitution([
        FindPackageShare('my_bot_gazebo'),
        'config',
        'bridge.yaml'
    ])

    ros_gz_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{
            'config_file': bridge_config,
            'use_sim_time': True
        }],
        output='screen'
    )

    return LaunchDescription([
        world,
        robot_state_publisher,
        ros_gz_bridge,
        relay_cmd_vel,
        relay_odom,
        delayed_spawn,
        delayed_controllers
    ])
