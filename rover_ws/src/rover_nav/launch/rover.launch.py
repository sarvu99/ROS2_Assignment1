from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, PushROSNamespace
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    namespace = LaunchConfiguration('namespace')
    params_file = LaunchConfiguration('params_file')
    rover_id = LaunchConfiguration('rover_id')

    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value=''),
        DeclareLaunchArgument('params_file',default_value=PathJoinSubstitution([FindPackageShare('rover_nav'), 'config', 'rover_params.yaml'])),
        DeclareLaunchArgument('rover_id', default_value='292'),

        # everything inside the group lives under the pushed namespace
        GroupAction(actions=[
            PushROSNamespace(namespace),
            Node(package='rover_power', executable='power_node', name='power_node',parameters=[params_file], output='screen'),
            Node(package='rover_power', executable='health_node', name='health_node',output='screen'),
            Node(package='rover_power', executable='monitor_node', name='monitor_node',parameters=[params_file], output='screen'),
            Node(package='rover_nav', executable='drive_node', name='drive_node',parameters=[params_file], output='screen'),
            Node(package='rover_nav', executable='odom_node', name='odom_node',parameters=[params_file,{'rover_id': ParameterValue(rover_id, value_type=int)}],output='screen'),
            Node(package='rover_nav', executable='navigator_node', name='navigator_node',output='screen'),
        ]),
    ])