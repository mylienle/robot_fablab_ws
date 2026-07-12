from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    guidance_enabled = LaunchConfiguration('guidance_enabled')

    return LaunchDescription([
        DeclareLaunchArgument('guidance_enabled', default_value='true'),
        GroupAction(
            condition=IfCondition(guidance_enabled),
            actions=[
                Node(
                    package='guidance_node',
                    executable='guidance_node.py',
                    name='Guidance',
                    output='screen',
                    parameters=[{
                        'waypoint_mode': 0,
                        'linear_speed': 0.3,
                        'angular_speed': 0.5,
                        'goal_radius': 0.3,
                        'cycle': 0.1,
                        'angular_speed_max': 1.0,
                        'linear_speed_max': 0.5,
                        'KD': 0.7,
                        'drive': 1,
                        'direct': 1,
                        'min_speed_linear': 0.2,
                        'waypoints_x': '-2.2787375397544154, 0.0',
                        'waypoints_y': '22.95870043564341, 0.0',
                    }],
                ),
            ],
        ),
    ])
