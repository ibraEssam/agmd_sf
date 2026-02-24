from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.substitutions.find_package import FindPackageShare, get_package_share_directory
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution

def generate_launch_description():
    
    # Directories
    pkg_clearpath_gz = get_package_share_directory(
        'clearpath_gz')
  
    # import cleatrpath robot launch file
    gz_sim_launch = PathJoinSubstitution(
        [pkg_clearpath_gz, 'launch', 'simulation.launch.py'])
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([gz_sim_launch]),
        launch_arguments=[
            ('world', 'orchard'),
            ('auto_start', 'true')
        ]
    )

    return LaunchDescription([
        gz_sim,
    ])