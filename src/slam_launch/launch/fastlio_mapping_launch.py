import os

from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_xml.launch_description_sources import XMLLaunchDescriptionSource
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node


def generate_launch_description():

    fastlio_param_path = os.path.join(get_package_share_directory('fast_lio'), 'config', 'mid360.yaml')
    use_sim_time = LaunchConfiguration('use_sim_time', default=False)

    return LaunchDescription([
        IncludeLaunchDescription(
            XMLLaunchDescriptionSource(os.path.join(
                get_package_share_directory('khepri_description'), 'launch', 'khepri_state_publisher_launch.xml')),
            launch_arguments={'use_sim_time': use_sim_time}.items()),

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
            package='fast_lio',
            executable='fastlio_mapping',
            name='fastlio_mapping_node',
            parameters=[fastlio_param_path,
                        {'use_sim_time': use_sim_time}],
            output='screen'
        ),
    ])
