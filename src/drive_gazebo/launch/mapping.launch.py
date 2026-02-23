import os
from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction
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

    use_sim_time = {'use_sim_time': True}

    gazebo = ExecuteProcess(
        cmd=['gzserver', '--verbose', world_file,
             '-s', 'libgazebo_ros_init.so',
             '-s', 'libgazebo_ros_factory.so'],
        output='screen',
        additional_env={'GAZEBO_MODEL_PATH': os.environ['GAZEBO_MODEL_PATH']},
    )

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

    delayed_nodes = TimerAction(
        period=5.0,
        actions=[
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

            Node(
                package='drive_localization',
                executable='ekf_localizer_node',
                name='ekf_localizer',
                output='screen',
                parameters=[{
                    **use_sim_time,
                    'use_icp_correction': False,
                }],
            ),

            Node(
                package='drive_mapping',
                executable='occupancy_grid_mapper_node',
                name='occupancy_grid_mapper',
                output='screen',
                parameters=[{
                    **use_sim_time,
                    'resolution': 0.2,
                    'width': 80.0,
                    'height': 80.0,
                    'publish_rate': 0.2,
                    'use_odom': True,
                }],
            ),

            Node(
                package='drive_perception',
                executable='obstacle_detector_node',
                name='obstacle_detector',
                output='screen',
                parameters=[{
                    **use_sim_time,
                    'cluster_tolerance': 0.5,
                    'min_cluster_size': 5,
                    'max_cluster_size': 5000,
                }],
            ),
        ]
    )

    return LaunchDescription([
        gazebo,
        tf_velodyne,
        tf_imu,
        tf_gps,
        delayed_nodes,
    ])
