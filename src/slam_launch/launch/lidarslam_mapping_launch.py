import os

from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_xml.launch_description_sources import XMLLaunchDescriptionSource
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node


def generate_launch_description():

    lidarslam_param_path = os.path.join(get_package_share_directory(
        'slam_launch'), 'config', 'lidarslam.yaml')

    return LaunchDescription([
        IncludeLaunchDescription(
            XMLLaunchDescriptionSource(os.path.join(
                get_package_share_directory('khepri_description'), 'launch', 'khepri_state_publisher_launch.xml')),
            launch_arguments={'use_sim_time': 'False'}.items()),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('khepri_driver'), 'launch', 'khepri_driver.launch.py')),
            launch_arguments={'publish_tf': 'false',
                              'odom_topic_name': '/wheel/odom'}.items()),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('slam_launch'), 'launch', 'mid360_launch.py')),
            launch_arguments={'xfer_format': '0'}.items()),

        Node(
            package='scanmatcher',
            executable='scanmatcher_node',
            parameters=[lidarslam_param_path],
            remappings=[('/input_cloud', '/livox/lidar'),
                        ('/imu', '/livox/imu')],
            output='screen'
        ),

        Node(
            package='graph_based_slam',
            executable='graph_based_slam_node',
            parameters=[lidarslam_param_path],
            output='screen'
        ),
    ])
