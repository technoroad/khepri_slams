# The MIT License (MIT)
# Copyright (c) 2019 Techno Road Inc.
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
# The above copyright notice and this permission notice shall be included in
# all copies or substantial portions of the Software.
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
# AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
# THE SOFTWARE.

import os

import launch
from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition


def generate_launch_description():

    # 出力ファイルのframe_id
    output_frame = LaunchConfiguration(
        'output_frame_id',
        default='map')

    # 出力Topic名
    topic_name = LaunchConfiguration(
        'topic_name',
        default='/cloud_map')

    # 入力PCDファイルパス
    pcd_file = LaunchConfiguration(
        'pcd_file_path',
        default=os.path.join('map.pcd'))

    transform = LaunchConfiguration(
        'transform',
        default="0.0, 0.0, 0.0, 0.0, 0.0, 0.0")

    return launch.LaunchDescription([
        Node(
            package="control_pointcloud",
            executable='publishPCD_node',
            output='screen',
            parameters=[{'pcd_file_path': pcd_file,
                         'output_frame_id': output_frame,
                         'transform': transform,
                         'pcd_point_type': 'XYZI'}],
            remappings=[("/origin_cloud", topic_name)]),
    ])
