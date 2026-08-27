from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration


def launch_setup(context, *args, **kwargs):

    return [
        Node(
            package='khepri_driver',
            executable='khepri_driver_node',
            name='khepri_driver_node',
            namespace=LaunchConfiguration('namespace'),
            output='screen',
            parameters=[
                {'dev_id': '/dev/ttyUSB0'},
                {'odom_frame': f"{LaunchConfiguration('frame_prefix').perform(context)}{LaunchConfiguration('odom_frame').perform(context)}"},
                {'base_frame': f"{LaunchConfiguration('frame_prefix').perform(context)}{LaunchConfiguration('base_frame').perform(context)}"},
                {'publish_tf': LaunchConfiguration('publish_tf')},
                {'debug': LaunchConfiguration('debug')},
                # pose covariance x,y,z,roll,pitch,yaw
                {'pose_covariance': [0.1, 0.1, 1e6, 1e6, 1e6, 0.1]},
                # twist covariance vx,vy,vz,vroll,vpitch,vyaw
                {'twist_covariance': [0.001, 0.01, 1e6, 1e6, 1e6, 0.1]},
                {'driver.left_front_kp': 1000},
                {'driver.left_front_ki': 100},
                {'driver.left_rear_kp': 1000},
                {'driver.left_rear_ki': 100},
                {'driver.right_front_kp': 1000},
                {'driver.right_front_ki': 100},
                {'driver.right_rear_kp': 1000},
                {'driver.right_rear_ki': 100},
                {'driver.input_smooth': 50},
                {'driver.max_integral': 2000}
            ],
            remappings=[
                ('odom', LaunchConfiguration('odom_topic_name')),
                ('cmd_vel', LaunchConfiguration('cmd_vel_topic_name'))
            ]
        ),
    ]

def generate_launch_description():
    # Launch Description
    return LaunchDescription([
        DeclareLaunchArgument('publish_tf', default_value='true'),
        DeclareLaunchArgument('odom_topic_name', default_value='odom'),
        DeclareLaunchArgument('cmd_vel_topic_name', default_value='cmd_vel'),
        DeclareLaunchArgument('odom_frame', default_value='odom'),
        DeclareLaunchArgument('base_frame', default_value='base_footprint'),
        DeclareLaunchArgument('debug', default_value='False'),
        DeclareLaunchArgument('frame_prefix', default_value=''),
        DeclareLaunchArgument('namespace', default_value=''),
        OpaqueFunction(function=launch_setup)
    ])
