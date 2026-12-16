from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = FindPackageShare('my_bot_navigation')

    map_arg = DeclareLaunchArgument(
        'map',
        default_value=PathJoinSubstitution([pkg, 'maps', 'assessment_bay_map.yaml']),
        description='Full path to the map yaml')
    sim_time_arg = DeclareLaunchArgument('use_sim_time', default_value='true')

    params_file = PathJoinSubstitution([pkg, 'config', 'nav2_params.yaml'])

    bringup_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('nav2_bringup'), 'launch', 'bringup_launch.py'])),
        launch_arguments={
            'map': LaunchConfiguration('map'),
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'params_file': params_file,
            'autostart': 'True',
            'use_composition': 'False',
        }.items())

    return LaunchDescription([map_arg, sim_time_arg, bringup_launch])
