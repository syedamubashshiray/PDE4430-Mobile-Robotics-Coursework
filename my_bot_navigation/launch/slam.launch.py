from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    slam_config = PathJoinSubstitution([
        FindPackageShare('my_bot_navigation'),
        'config',
        'my_bot_slam.yaml'
    ])

    slam_node = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[
            slam_config,
            {'use_sim_time': True}
        ]
    )

    return LaunchDescription([
        slam_node
    ])
