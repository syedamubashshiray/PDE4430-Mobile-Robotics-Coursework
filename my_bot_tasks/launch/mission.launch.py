from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    target_arg = DeclareLaunchArgument(
        'target',
        default_value='large_sphere',
        description='Target object: large_sphere, small_sphere, or cylinder'
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('my_bot_gazebo'),
                'launch',
                'gazebo.launch.py'
            ])
        )
    )

    detector = Node(
        package='my_bot_tasks',
        executable='object_bay_detector.py',
        name='object_bay_detector',
        output='screen',
        parameters=[{'use_sim_time': True}]
    )

    pusher = Node(
        package='my_bot_tasks',
        executable='visual_push.py',
        name='visual_pusher',
        arguments=[LaunchConfiguration('target')],
        output='screen',
        parameters=[{'use_sim_time': True}]
    )

    # Start visual pusher after Gazebo + robot spawn completes (~12 s)
    delayed_pusher = TimerAction(
        period=12.0,
        actions=[pusher]
    )

    return LaunchDescription([
        target_arg,
        gazebo,
        detector,
        delayed_pusher
    ])
