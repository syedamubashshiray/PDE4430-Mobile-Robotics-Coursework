from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    nav2_bringup_dir = FindPackageShare('nav2_bringup')

    map_file = PathJoinSubstitution([
        FindPackageShare('my_bot_navigation'),
        'maps',
        'assessment_map.yaml'
    ])

    params_file = PathJoinSubstitution([
        FindPackageShare('my_bot_navigation'),
        'config',
        'nav2_params.yaml'
    ])

    bringup_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                nav2_bringup_dir,
                'launch',
                'bringup_launch.py'
            ])
        ),
        launch_arguments={
            'map': map_file,
            'use_sim_time': 'True',
            'params_file': params_file,
            'autostart': 'True',
            'use_composition': 'False'
        }.items()
    )

    return LaunchDescription([
        bringup_launch
    ])
