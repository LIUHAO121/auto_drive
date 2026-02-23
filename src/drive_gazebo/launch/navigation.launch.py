import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    drive_description_dir = get_package_share_directory('drive_description')
    drive_gazebo_dir = get_package_share_directory('drive_gazebo')

    world_file = os.path.join(drive_gazebo_dir, 'worlds', 'park_world.world')
    model_path = os.path.join(drive_description_dir, 'models')

    gazebo_model_path = os.environ.get('GAZEBO_MODEL_PATH', '')
    if model_path not in gazebo_model_path:
        os.environ['GAZEBO_MODEL_PATH'] = model_path + ':' + gazebo_model_path

    map_file_arg = DeclareLaunchArgument(
        'map_file',
        default_value='',
        description='Path to PCD map file (e.g. /path/to/park_map.pcd)'
    )

    use_sim_time = {'use_sim_time': True}

    # Gazebo server
    gazebo = ExecuteProcess(
        cmd=['gzserver', '--verbose', world_file,
             '-s', 'libgazebo_ros_init.so',
             '-s', 'libgazebo_ros_factory.so'],
        output='screen',
        additional_env={'GAZEBO_MODEL_PATH': os.environ['GAZEBO_MODEL_PATH']},
    )

    # Static TF publishers
    tf_velodyne = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=['0', '0', '0.55', '0', '0', '0', 'base_link', 'velodyne_link'],
        parameters=[use_sim_time],
    )
    tf_imu = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=['0', '0', '0.2', '0', '0', '0', 'base_link', 'imu_link'],
        parameters=[use_sim_time],
    )
    tf_gps = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=['0', '0', '0.45', '0', '0', '0', 'base_link', 'gps_link'],
        parameters=[use_sim_time],
    )

    # All ROS2 nodes, delayed to let Gazebo start first
    delayed_nodes = TimerAction(
        period=5.0,
        actions=[
            # Sensing
            Node(
                package='drive_sensing',
                executable='pointcloud_preprocessor_node',
                name='pointcloud_preprocessor',
                output='screen',
                parameters=[{
                    **use_sim_time,
                    'voxel_size': 0.2,
                    'ransac_iterations': 100,
                    'ransac_distance_threshold': 0.15,
                    'roi_x_min': -5.0,
                    'roi_x_max': 50.0,
                    'roi_y_min': -25.0,
                    'roi_y_max': 25.0,
                    'roi_z_min': -1.5,
                    'roi_z_max': 3.0,
                }],
            ),

            # Perception
            Node(
                package='drive_perception',
                executable='obstacle_detector_node',
                name='obstacle_detector',
                output='screen',
                parameters=[{
                    **use_sim_time,
                    'cluster_tolerance': 0.3,
                    'min_cluster_size': 3,
                    'max_cluster_size': 500,
                }],
            ),

            # Localization: EKF
            Node(
                package='drive_localization',
                executable='ekf_localizer_node',
                name='ekf_localizer',
                output='screen',
                parameters=[{
                    **use_sim_time,
                    'use_icp_correction': True,
                }],
            ),

            # Localization: ICP
            Node(
                package='drive_localization',
                executable='icp_localizer_node',
                name='icp_localizer',
                output='screen',
                parameters=[{
                    **use_sim_time,
                    'max_iterations': 30,
                    'convergence_threshold': 0.001,
                    'max_correspondence_distance': 2.0,
                }],
            ),

            # Map loader
            Node(
                package='drive_mapping',
                executable='map_loader_node',
                name='map_loader',
                output='screen',
                parameters=[{
                    **use_sim_time,
                    'map_pcd': LaunchConfiguration('map_file'),
                    'grid_resolution': 0.5,
                    'obstacle_min_height': 0.65,
                    'obstacle_max_height': 2.0,
                    'obstacle_min_points': 2,
                }],
            ),

            # Global planner
            Node(
                package='drive_planning',
                executable='global_planner_node',
                name='global_planner',
                output='screen',
                parameters=[{
                    **use_sim_time,
                    'inflation_radius': 0.6,
                    'smooth_window': 5,
                    'target_speed': 2.0,
                }],
            ),

            # Local planner
            Node(
                package='drive_planning',
                executable='local_planner_node',
                name='local_planner',
                output='screen',
                parameters=[{
                    **use_sim_time,
                    'lookahead_distance': 10.0,
                    'normal_speed': 2.0,
                    'curve_speed': 1.0,
                    'obstacle_check_radius': 0.4,
                    'stop_distance': 1.5,
                    'corridor_width': 1.2,
                }],
            ),

            # Pure Pursuit + PID
            Node(
                package='drive_control',
                executable='pure_pursuit_node',
                name='pure_pursuit',
                output='screen',
                parameters=[{
                    **use_sim_time,
                    'wheelbase': 1.5,
                    'min_lookahead': 1.0,
                    'lookahead_ratio': 0.5,
                    'max_steer': 1.2,
                    'pid_kp': 1.0,
                    'pid_ki': 0.1,
                    'pid_kd': 0.05,
                    'max_speed': 5.0,
                }],
            ),

            # Vehicle Interface
            Node(
                package='drive_control',
                executable='vehicle_interface_node',
                name='vehicle_interface',
                output='screen',
                parameters=[{
                    **use_sim_time,
                    'max_linear_speed': 10.0,
                    'max_angular_speed': 3.0,
                    'emergency_stop': False,
                }],
            ),
        ]
    )

    return LaunchDescription([
        map_file_arg,
        gazebo,
        tf_velodyne,
        tf_imu,
        tf_gps,
        delayed_nodes,
    ])
