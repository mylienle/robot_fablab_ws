from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    robot_fablab_share = get_package_share_directory('robot_fablab')

    guidance_enabled = LaunchConfiguration('guidance_enabled')
    can_enabled = LaunchConfiguration('can_enabled')
    mqtt_enabled = LaunchConfiguration('mqtt_enabled')
    use_map_topic = LaunchConfiguration('use_map_topic')
    initial_pose_x = LaunchConfiguration('initial_pose_x')
    initial_pose_y = LaunchConfiguration('initial_pose_y')
    initial_pose_a = LaunchConfiguration('initial_pose_a')
    odom_frame_id = LaunchConfiguration('odom_frame_id')
    base_frame_id = LaunchConfiguration('base_frame_id')
    global_frame_id = LaunchConfiguration('global_frame_id')
    map_file = LaunchConfiguration('map_file')

    declared_args = [
        DeclareLaunchArgument('guidance_enabled', default_value='true'),
        DeclareLaunchArgument('can_enabled', default_value='true'),
        DeclareLaunchArgument('mqtt_enabled', default_value='true'),
        DeclareLaunchArgument('use_map_topic', default_value='false'),
        DeclareLaunchArgument('initial_pose_x', default_value='0.0'),
        DeclareLaunchArgument('initial_pose_y', default_value='0.0'),
        DeclareLaunchArgument('initial_pose_a', default_value='0.0'),
        DeclareLaunchArgument('odom_frame_id', default_value='odom'),
        DeclareLaunchArgument('base_frame_id', default_value='base_footprint'),
        DeclareLaunchArgument('global_frame_id', default_value='map'),
        DeclareLaunchArgument(
            'map_file',
            default_value=os.path.join(robot_fablab_share, 'maps', 'new_map2.yaml'),
        ),
    ]

    # Requires sllidar_ros2: https://github.com/Slamtec/sllidar_ros2
    rplidar = Node(
        package='sllidar_ros2',
        executable='sllidar_node',
        name='rplidar',
        output='screen',
        parameters=[{
            'serial_port': '/dev/lidar',
            'serial_baudrate': 1000000,
            'frame_id': 'laser',
            'inverted': False,
            'angle_compensate': True,
        }],
        remappings=[('scan', '/scan')],
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', os.path.join(robot_fablab_share, 'rviz', 'amcl.rviz')],
    )

    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[{'yaml_filename': map_file}],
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

    can_node = Node(
        package='cmd_vel',
        executable='can_node.py',
        name='Cmd_vel',
        output='screen',
        condition=IfCondition(can_enabled),
        parameters=[{
            'mode': 1,
            'calib': 0,
            'cycle_transmit': 0.05,
        }],
    )

    publish_mqtt = Node(
        package='publish_mqtt',
        executable='publish_mqtt_node.py',
        name='Mqtt',
        output='screen',
        condition=IfCondition(mqtt_enabled),
    )

    imu_node = Node(
        package='imu_bno055',
        executable='bno055_i2c_node',
        name='imu_node',
        namespace='imu',
        output='screen',
        respawn=True,
        respawn_delay=2.0,
        parameters=[{
            'device': '/dev/i2c-1',
            'address': 40,
            'frame_id': 'imu',
        }],
    )

    basefootprint_to_laser = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='basefootprint_to_laser',
        arguments=['-0.17', '0', '0.6', '3.141592635', '0', '0',
                   'base_footprint', 'laser'],
    )

    basefootprint_to_imu = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='basefootprint_to_imu',
        arguments=['-0.17', '0.06', '0.6', '0', '0', '0',
                   'base_footprint', 'imu'],
    )

    ekf_localization = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_localization',
        output='screen',
        parameters=[os.path.join(robot_fablab_share, 'config', 'ekf_localization.yaml')],
        remappings=[('odometry/filtered', '/odom')],
    )

    amcl = Node(
        package='nav2_amcl',
        executable='amcl',
        name='amcl',
        output='screen',
        parameters=[{
            'use_map_topic': use_map_topic,
            'odom_model_type': 'diff',
            'odom_alpha5': 0.08,
            'gui_publish_rate': 10.0,
            'laser_max_beams': 60,
            'laser_max_range': 15.0,
            'min_particles': 500,
            'max_particles': 2000,
            'kld_err': 0.10,
            'kld_z': 0.5,
            'odom_alpha1': 0.01,
            'odom_alpha2': 0.040,
            'odom_alpha3': 0.005,
            'odom_alpha4': 0.03,
            'laser_z_hit': 0.9,
            'laser_z_short': 0.05,
            'laser_z_max': 0.05,
            'laser_z_rand': 0.2,
            'laser_sigma_hit': 0.1,
            'laser_lambda_short': 0.1,
            'laser_model_type': 'likelihood_field',
            'laser_likelihood_max_dist': 5.0,
            'update_min_d': 0.02,
            'update_min_a': 0.02,
            'odom_frame_id': odom_frame_id,
            'base_frame_id': base_frame_id,
            'global_frame_id': global_frame_id,
            'resample_interval': 1,
            'transform_tolerance': 1.0,
            'recovery_alpha_slow': 0.0,
            'recovery_alpha_fast': 0.0,
            'set_initial_pose': False,
            'initial_pose.x': initial_pose_x,
            'initial_pose.y': initial_pose_y,
            'initial_pose.yaw': initial_pose_a,
        }],
    )

    set_initial_pose = Node(
        package='robot_fablab',
        executable='set_initial_pose.py',
        name='set_initial_pose',
        output='screen',
    )

    waypoints_subscriber = Node(
        package='subscribe_mqtt',
        executable='waypoints_subscriber.py',
        name='waypoints_subscriber',
        output='screen',
    )

    xoay_subscriber = Node(
        package='subscribe_mqtt',
        executable='xoay_subscriber.py',
        name='xoay_subscriber',
        output='screen',
    )

    guidance = Node(
        package='guidance_node',
        executable='guidance_node.py',
        name='Guidance',
        output='screen',
        condition=IfCondition(guidance_enabled),
        parameters=[{
            'linear_speed': 1.0,
            'angular_speed': 1.0,
            'goal_radius': 0.8,
            'goal_radius_goal': 0.65,
            'cycle': 0.1,
            'angular_speed_max': 0.5,
            'linear_speed_max': 0.8,
            'KD': 0.7,
            'drive': 1,
            'direct': 1,
            'min_speed_linear': 0.3,
            'waypoints_x': '17.3964275099, 17.1182070926',
            'waypoints_y': '2.41263630392, 11.4356679322',
        }],
    )

    return LaunchDescription(declared_args + [
        rplidar,
        rviz,
        map_server,
        lifecycle_manager,
        can_node,
        publish_mqtt,
        imu_node,
        basefootprint_to_laser,
        basefootprint_to_imu,
        ekf_localization,
        amcl,
        set_initial_pose,
        waypoints_subscriber,
        xoay_subscriber,
        guidance,
    ])
