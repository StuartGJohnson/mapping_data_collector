from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import (
    EnvironmentVariable,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    default_config = PathJoinSubstitution([
        FindPackageShare('mapping_data_collector'),
        'config',
        'standard_topics.yaml',
    ])
    default_rviz_config = PathJoinSubstitution([
        FindPackageShare('mapping_data_collector'),
        'rviz',
        'mapping_data_collector.rviz',
    ])
    default_output_directory = PathJoinSubstitution([
        EnvironmentVariable('HOME'),
        'mapping_data_collector_data',
    ])

    return LaunchDescription([
        DeclareLaunchArgument(
            'topic_config_file',
            default_value=default_config,
            description='YAML file describing topics to store at each waypoint.',
        ),
        DeclareLaunchArgument(
            'output_bag_directory',
            default_value=default_output_directory,
            description='Directory where waypoint bags are written.',
        ),
        DeclareLaunchArgument(
            'scan_sample_count',
            default_value='5',
            description='Number of /scan messages to store at each waypoint.',
        ),
        DeclareLaunchArgument(
            'bag_storage_id',
            default_value='mcap',
            description='rosbag2 storage backend used for waypoint bags.',
        ),
        DeclareLaunchArgument(
            'reset_action_name',
            default_value='/reset_waypoints',
            description='Action name used to reset waypoint dataset state.',
        ),
        DeclareLaunchArgument(
            'start_rviz',
            default_value='false',
            description='Start RViz with the mapping data collector display config.',
        ),
        DeclareLaunchArgument(
            'rviz_config_file',
            default_value=default_rviz_config,
            description='RViz config file used when start_rviz is true.',
        ),
        Node(
            package='mapping_data_collector',
            executable='mapping_data_collector_node',
            name='mapping_data_collector',
            output='screen',
            parameters=[{
                'topic_config_file': LaunchConfiguration('topic_config_file'),
                'output_bag_directory': LaunchConfiguration('output_bag_directory'),
                'scan_sample_count': LaunchConfiguration('scan_sample_count'),
                'bag_storage_id': LaunchConfiguration('bag_storage_id'),
                'reset_action_name': LaunchConfiguration('reset_action_name'),
            }],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', LaunchConfiguration('rviz_config_file')],
            condition=IfCondition(LaunchConfiguration('start_rviz')),
            output='screen',
        ),
    ])
