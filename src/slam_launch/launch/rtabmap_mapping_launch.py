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
            launch_arguments={'use_sim_time': "False"}.items()),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('khepri_driver'), 'launch', 'khepri_driver.launch.py')),
            launch_arguments={'publish_tf': "false",
                              'odom_topic_name': '/wheel/odom'}.items()),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('realsense2_camera'), 'launch', 'rs_launch.py')),
            launch_arguments={
                # 'config_file': get_package_share_directory('slam_launch')+'/config/d435.yaml',
                'camera_namespace': '',
                'rgb_camera.color_profile': '640,480,30',
                'depth_module.depth_profile': '640,480,30',
                'unite_imu_method': '2',
                'publish_tf': 'false',
                'enable_color': 'true',
                'enable_depth': 'true',
                'enable_gyro': 'true',
                'enable_accel': 'true',
                'pointcloud.enable': 'false',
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

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('rtabmap_launch'), 'launch', 'rtabmap.launch.py')),
            launch_arguments={
                'frame_id': 'base_footprint',
                'rgb_topic': 'camera/color/image_raw',
                'depth_topic': 'camera/aligned_depth_to_color/image_raw',
                'camera_info_topic': 'camera/color/camera_info',
                'approx_sync': 'false',
                'imu_topic': 'rtabmap/imu',
                'wait_imu_to_init': 'true',
                'args': '-d --Optimizer/GravitySigma 0.3',
                'use_sim_time': 'false',
                'database_path': LaunchConfiguration('map_save_dir'),
                'Reg/Force3DoF': 'true',
                'rtabmap_viz': 'false',
                'rviz': 'false',
                'visual_odometry': 'true',
                'log_level': 'Warn',
            }.items()),
    ])
