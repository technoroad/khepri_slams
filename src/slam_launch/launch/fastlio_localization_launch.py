import os

from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_xml.launch_description_sources import XMLLaunchDescriptionSource
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node


def generate_launch_description():

    return LaunchDescription([
        DeclareLaunchArgument('map_pcd_file'),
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
                get_package_share_directory('slam_launch'), 'launch', 'mid360_launch.py')),
            launch_arguments={'xfer_format': '1'}.items()),
        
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
        
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='map_static_transform_publisher_node',
            arguments=['0.0', '0.0', '-0.35', '0', '0',
                       '0', 'map', 'map2d'],
        ),

        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='body2base_static_transform_publisher_node',
            arguments=['-0.2', '0.0', '-0.35', '0', '0',
                       '0', 'body', 'base_footprint'],
        ),
        # fastlio_mappingの初期化後起動
        TimerAction(
            period=3.0,
            actions=[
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
                    }.items())
            ]
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(get_package_share_directory('fast_lio_localization'),
                            'launch', 'localization.launch.py')),
            launch_arguments={
                'pcd_map_topic': '/cloud_pcd',
                'map': LaunchConfiguration('map_pcd_file'),
                'rviz': 'false'}.items()
        ),

        
    ])
