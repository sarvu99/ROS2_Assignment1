from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    rover_launch = PathJoinSubstitution(
        [FindPackageShare('rover_nav'), 'launch', 'rover.launch.py'])

    rover1 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(rover_launch),
        launch_arguments={'namespace': 'r1', 'rover_id': '292'}.items())

    rover2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(rover_launch),
        launch_arguments={'namespace': 'r2', 'rover_id': '293'}.items())

    return LaunchDescription([rover1, rover2])
