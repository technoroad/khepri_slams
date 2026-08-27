from launch.conditions import IfCondition, UnlessCondition
import os

from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_xml.launch_description_sources import XMLLaunchDescriptionSource
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, EmitEvent, RegisterEventHandler
from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node
from launch_ros.actions import LifecycleNode
import launch
import launch.events

import launch_ros
import launch_ros.events
from lifecycle_msgs.msg import Transition


def generate_launch_description():
    life_cycle_node = LifecycleNode(
        name='lidar_localization_ros2',
        namespace='',
        package='lidar_localization_ros2',
        executable='lidar_localization_node',
        parameters=[os.path.join(
                get_package_share_directory('slam_launch'), 'config', 'localization.yaml')],
        remappings=[('/cloud', '/transformed/lidar'),
                    ('/map', '/cloud_map'),
                    ('/imu', '/imu/data'),
                    ('/odom', '/wheel/odom')],
        ros_arguments=['--log-level', 'warn'],
        output='log',)

    return LaunchDescription([
        IncludeLaunchDescription(
            XMLLaunchDescriptionSource(os.path.join(
                get_package_share_directory('khepri_description'), 'launch', 'khepri_state_publisher_launch.xml')),
            launch_arguments={'use_sim_time': 'false'}.items()),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('khepri_driver'), 'launch', 'khepri_driver.launch.py')),
            launch_arguments={'publish_tf': 'true',
                              'odom_topic_name': '/wheel/odom'}.items()),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('slam_launch'), 'launch', 'mid360_launch.py')),
            launch_arguments={'xfer_format': '0'}.items()),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(get_package_share_directory('control_pointcloud'),
                             'launch', 'pcd_publisher2.launch.py')),
            launch_arguments={
                'pcd_file_path': LaunchConfiguration('map_pcd_file')}.items()
        ),

        Node(
            package='control_pointcloud',
            name='convert_pc_node',
            executable='convert_pc_node',
            parameters=[{'output_frame_id': 'base_footprint'}],
            remappings=[('in_cloud', '/livox/lidar'),
                        ('out_cloud', '/transformed/lidar')]
        ),

        life_cycle_node,

        EmitEvent(
            event=launch_ros.events.lifecycle.ChangeState(
                lifecycle_node_matcher=launch.events.matches_action(
                    life_cycle_node),
                transition_id=Transition.TRANSITION_CONFIGURE,
            )
        ),

        RegisterEventHandler(
            launch_ros.event_handlers.OnStateTransition(
                target_lifecycle_node=life_cycle_node,
                goal_state='unconfigured',
                entities=[
                    launch.actions.LogInfo(msg="-- Inactive --"),
                    launch.actions.EmitEvent(event=launch_ros.events.lifecycle.ChangeState(
                        lifecycle_node_matcher=launch.events.matches_action(
                            life_cycle_node),
                        transition_id=Transition.TRANSITION_CONFIGURE,
                    )),
                ],
            )
        ),

        RegisterEventHandler(
            launch_ros.event_handlers.OnStateTransition(
                target_lifecycle_node=life_cycle_node,
                start_state='configuring',
                goal_state='inactive',
                entities=[
                    launch.actions.LogInfo(msg="-- Inactive --"),
                    launch.actions.EmitEvent(event=launch_ros.events.lifecycle.ChangeState(
                        lifecycle_node_matcher=launch.events.matches_action(
                            life_cycle_node),
                        transition_id=Transition.TRANSITION_ACTIVATE,
                    )),
                ],
            )
        ),

    ])
