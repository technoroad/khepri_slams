import os

from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_xml.launch_description_sources import XMLLaunchDescriptionSource
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node


def generate_launch_description():

    return LaunchDescription([
        DeclareLaunchArgument(
            'map_save_dir',
            default_value='~/.ros/rtabmap.db',
            description='Directory path to save db map files in rtabmap'),

        IncludeLaunchDescription(
            XMLLaunchDescriptionSource(os.path.join(
                get_package_share_directory('khepri_description'), 'launch', 'khepri_state_publisher_launch.xml')),
            launch_arguments={'use_sim_time': 'false'}.items()),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('khepri_driver'), 'launch', 'khepri_driver.launch.py')),
            launch_arguments={'publish_tf': 'false',
                              'odom_topic_name': '/wheel/odom'}.items()),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('realsense2_camera'), 'launch', 'rs_launch.py')),
            launch_arguments={
                'camera_namespace': '',
                'rgb_camera.color_profile': '640,480,30',
                'depth_module.depth_profile': '640,480,30',
                'unite_imu_method': '2',
                'publish_tf': 'false',
                'enable_color': 'true',
                'enable_depth': 'true',
                'enable_gyro': 'true',
                'enable_accel': 'true',
                'pointcloud.enable': 'true',
                'align_depth.enable': 'true',
            }.items()),

        Node(
            package='imu_filter_madgwick',
            executable='imu_filter_madgwick_node',
            output='screen',
            parameters=[{'use_mag': False,
                         'world_frame': 'enu',
                         'publish_tf': False}],
            remappings=[
                ('/imu/data_raw', '/camera/imu'),
                ('/imu/data', '/rtabmap/imu'),]
        ),

        Node(
            executable="voxel_grid_filter_node",
            package="control_pointcloud",
            name="voxel_grid_filter_node",
            parameters=[{
                "leaf_size_x": 0.1,
                "leaf_size_y": 0.1,
                "leaf_size_z": 0.05,
            }],
            remappings=[
                ("cloud", "/camera/depth/color/points"),
                ("filtered_cloud", "/camera/filtered/points")]
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('rtabmap_launch'), 'launch', 'rtabmap.launch.py')),
            launch_arguments={
                'localization': 'true',
                'frame_id': 'base_footprint',
                'rgb_topic': '/camera/color/image_raw',
                'depth_topic': '/camera/aligned_depth_to_color/image_raw',
                'camera_info_topic': '/camera/color/camera_info',
                'approx_sync': 'false',
                'imu_topic': '/rtabmap/imu',
                'wait_imu_to_init': 'true',
                'map_topic': "/map",
                'use_sim_time': 'false',
                'args': '--Optimizer/GravitySigma 0.3',
                'database_path': LaunchConfiguration('map_save_dir'),
                'force_3DoF': 'true',
                'rtabmap_viz': 'false',
                'rviz': 'false',
                'visual_odometry': 'true',
                'initial_pose': '0 0 0 0 0 -1.570796',
                'log_level': 'Warn',
            }.items()),
    ])
