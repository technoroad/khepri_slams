#! /usr/bin/env python3
# -*- coding: utf-8 -*-
import os
import threading
from typing import Union
import open3d as o3d
import numpy as np

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2

from tf2_ros.transform_listener import TransformListener
from tf2_ros.buffer import Buffer

from nav_msgs.msg import OccupancyGrid
from rclpy.qos import QoSProfile, DurabilityPolicy
from rcl_interfaces.msg import SetParametersResult
from geometry_msgs.msg import TransformStamped

from pc2map_msgs.srv import SaveMap
import pc2map_msgs.srv

from utils import *
from os.path import expanduser


class PointCloud2Pgm(Node):
    def __init__(self):
        super().__init__('pointcloud2pgm_node',
                         allow_undeclared_parameters=True, automatically_declare_parameters_from_overrides=True)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.param = Param()
        get_params_from_member_names(self.param, self)

        self.base_frame = "map"
        self.pcd = None

        self.callback_lock = threading.Lock()

        # QoSのdurabilityをTRANSIENT_LOCALにするとros1でいうlatchedになる.rviz2側の設定も必要
        self.map_pub = self.create_publisher(OccupancyGrid, "map",
                                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

        if self.param.publish_debug_cloud:
            self.pc_pub1 = self.create_publisher(
                PointCloud2, "origin_cloud", 1)
            self.pc_pub2 = self.create_publisher(
                PointCloud2, "transform_cloud", 1)
            self.pc_pub3 = self.create_publisher(
                PointCloud2, "passthrough_cloud", 1)
            self.pc_pub4 = self.create_publisher(
                PointCloud2, "radius_filtered_cloud", 1)
            self.pc_pub5 = self.create_publisher(PointCloud2, "voxel_cloud", 1)

        self.add_on_set_parameters_callback(self.params_callback)
        self.cmd_srv = self.create_service(
            SaveMap, "/pc2map/cmd", self.path_callback)
        self.get_logger().info("PC2Map node started")

    def params_callback(self, params: List[rclpy.parameter.Parameter]) -> SetParametersResult:
        """パラメータ変更時(reconfigure含む)のコールバック

        Args:
            params (List[rclpy.parameter.Parameter]): 変更されたパラメータ

        Returns:
            SetParametersResult: パラメター変換処理（ユーザ処理）が成功したかどうか
        """
        for p in params:
            if p.name == "map_resolution":
                self.param.map_resolution = p.value
            elif p.name == "map_min_z":
                self.param.map_min_z = p.value
            elif p.name == "map_max_z":
                self.param.map_max_z = p.value
            elif p.name == "noise_filter_radius":
                self.param.noise_filter_radius = p.value
            elif p.name == "noise_filter_point_count":
                self.param.noise_filter_point_count = p.value
            elif p.name == "cloud_frame_id":
                self.param.cloud_frame_id = p.value
            else:
                self.get_logger().info(f"Unknown parameter: {p.name}")
                return SetParametersResult(successful=False)

        # reload
        if self.pcd is not None:
            self.timer = self.create_timer(0.01, self.timer_callback)

        return SetParametersResult(successful=True)

    def path_callback(self, request: pc2map_msgs.srv.SaveMap.Request, response: pc2map_msgs.srv.SaveMap.Response):
        """コマンド(pcdファイルへのパス)を受け取るコールバック

        パスのチェックとpcdの読み込みを行う
        Args:
            request (pc2map_msgs.srv.SaveMap.Request): filepathにファイルパスが入っている
            response (pc2map_msgs.srv.SaveMap.Response): サービス実行結果を入れる
        """
        self.get_logger().info(f"Received message: {request.filepath}")
        response.success = True
        req_path = request.filepath.replace('~', expanduser("~"), 1)
        if not os.path.exists(req_path):
            self.get_logger().error(
                f"File not found: {request.filepath}\n Please check the file path.")
            response.success = False
            return response

        with self.callback_lock:
            self.pcd = o3d.io.read_point_cloud(req_path)
            self.get_logger().info(
                f"Loaded point cloud: {len(self.pcd.points)}")
            self.timer = self.create_timer(0.01, self.timer_callback)

        return response

    def get_transform(self, target_frame: str, source_frame: str) -> Union[None, TransformStamped]:
        """tf2_ros.Buffer.lookup_transformのラッパー

        Args:
            target_frame (str): 変換後の座標系
            source_frame (str): 変換前の座標系

        Returns:
            Union[None, TransformStamped]: 変換結果。失敗した場合はNone
        """
        try:
            return self.tf_buffer.lookup_transform(target_frame, source_frame, rclpy.time.Time())
        except:
            self.get_logger().info(
                f"Failed to get transform. {source_frame} -> {target_frame}")
            return None

    @stop_watch
    def convert_pc_to_pgm(self) -> Union[OccupancyGrid, None]:
        """PointCloudをOccupancyGridに変換する

        変換前に座標変換、パススルーフィルタ、ノイズ除去、ボクセルフィルタを適用する

        Returns:
            Union[OccupancyGrid, None]: 変換後のmap。変換に失敗した場合はNone
        """
        if self.param.publish_debug_cloud:
            publish_debug_cloud(
                self.pcd, self.param.cloud_frame_id, self.pc_pub1)

        # map座標系に変換
        trans = self.get_transform(self.base_frame, self.param.cloud_frame_id)
        if trans is None:
            return None
        pcd = transform_o3d_pc(trans, self.pcd)

        if self.param.publish_debug_cloud:
            publish_debug_cloud(pcd, self.base_frame, self.pc_pub2)

        # パススルーフィルタ(zの範囲で抽出する)
        pcd = pass_through_filter(
            {"z": [self.param.map_min_z, self.param.map_max_z]}, pcd)

        if self.param.publish_debug_cloud:
            publish_debug_cloud(pcd, self.base_frame, self.pc_pub3)

        # 半径ノイズ除去フィルタ
        pcd, _ = pcd.remove_radius_outlier(nb_points=self.param.noise_filter_point_count,
                                           radius=self.param.noise_filter_radius)

        if self.param.publish_debug_cloud:
            publish_debug_cloud(pcd, self.base_frame, self.pc_pub4)

        # ボクセルフィルタ
        pcd = pcd.voxel_down_sample(voxel_size=self.param.map_resolution)

        if self.param.publish_debug_cloud:
            publish_debug_cloud(pcd, self.base_frame, self.pc_pub5)

        # ここからpgmに変換する
        map_msg = self.create_map_from_pcd(pcd)

        return map_msg

    @stop_watch
    def create_map_from_pcd(self, pcd: o3d.geometry.PointCloud) -> OccupancyGrid:
        """Open3DのPointCloudからmap(OccupancyGrid)を作成する

        Args:
            pcd (o3d.geometry.PointCloud): Open3DのPointCloud

        Returns:
            OccupancyGrid: 変換後のmap
        """
        points = np.asarray(pcd.points)
        min_x = points[:, 0].min()
        max_x = points[:, 0].max()
        min_y = points[:, 1].min()
        max_y = points[:, 1].max()

        # 距離/分解能でマップの幅[px]と高さ[px]を計算
        width = int((max_x - min_x) / self.param.map_resolution)
        height = int((max_y - min_y) / self.param.map_resolution)

        map_msg = OccupancyGrid()
        map_msg.data = [0] * (height * width)

        for p in points:
            # 座標からマップ上のpxに変換
            x = int((p[0] - min_x) / self.param.map_resolution)
            y = int((p[1] - min_y) / self.param.map_resolution)
            if 0 <= x < width and 0 <= y < height:
                map_msg.data[x + y * width] = 100

        map_msg.header.frame_id = self.base_frame
        map_msg.header.stamp = self.get_clock().now().to_msg()
        map_msg.info.resolution = self.param.map_resolution
        map_msg.info.width = width
        map_msg.info.height = height
        map_msg.info.origin.position.x = min_x
        map_msg.info.origin.position.y = min_y
        map_msg.info.origin.position.z = 0.
        map_msg.info.origin.orientation.w = 1.
        return map_msg

    def timer_callback(self):
        """タイマーコールバック。ワンショット的に処理する
        コマンドを受け取って処理を行うが、別スレッド化目的でこうした
        """
        self.timer.cancel()
        with self.callback_lock:
            pgm_map = self.convert_pc_to_pgm()
            if pgm_map is not None:
                self.map_pub.publish(pgm_map)


def main():
    rclpy.init(args=None)
    node = PointCloud2Pgm()
    print("Finish script. Into spin()")
    rclpy.spin(node)


if __name__ == '__main__':
    main()
