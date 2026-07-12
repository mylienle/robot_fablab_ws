from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    robot_fablab_share = get_package_share_directory('robot_fablab')

    rviz_arg = DeclareLaunchArgument('rviz', default_value='true')
    map_file_arg = DeclareLaunchArgument(
        'map_file',
        default_value=os.path.join(robot_fablab_share, 'maps', 'box.yaml'),
    )

    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[{'yaml_filename': LaunchConfiguration('map_file')}],
    )

    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_map',
        output='screen',
        parameters=[{
            'autostart': True,
            'node_names': ['map_server'],
        }],
    )

    fake_robot_sim = Node(
        package='robot_fablab',
        executable='fake_robot_sim.py',
        name='fake_robot_sim',
        output='screen',
        parameters=[{
            'initial_x': 0.0,
            'initial_y': 0.0,
            'initial_yaw': 0.0,
        }],
    )

    guidance = Node(
        package='guidance_node',
        executable='guidance_node.py',
        name='Guidance',
        output='screen',
        parameters=[{
            'waypoint_mode': 0,
            'linear_speed': 0.3,
            'angular_speed': 0.5,
            'goal_radius': 0.3,
            'goal_radius_goal': 0.25,
            'cycle': 0.1,
            'angular_speed_max': 1.0,
            'linear_speed_max': 0.5,
            'KD': 0.7,
            'drive': 1,
            'direct': 1,
            'min_speed_linear': 0.15,
            'waypoints_x': '1.0, 2.0, 2.0',
            'waypoints_y': '0.0, 0.0, 1.5',
        }],
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', os.path.join(robot_fablab_share, 'rviz', 'amcl.rviz')],
        condition=IfCondition(LaunchConfiguration('rviz')),
    )

    return LaunchDescription([
        rviz_arg,
        map_file_arg,
        map_server,
        lifecycle_manager,
        fake_robot_sim,
        guidance,
        rviz,
    ])
