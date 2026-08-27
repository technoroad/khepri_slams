#! /usr/bin/env python3
# -*- coding: utf-8 -*-
from copy import deepcopy
import time
from typing import Dict, List
import open3d as o3d
import numpy as np
import quaternion

import rclpy
from sensor_msgs.msg import PointCloud2, PointField
from geometry_msgs.msg import TransformStamped

class Param:
    def __init__(self):
        self.map_resolution = 0.05
        self.map_min_z = 0.5
        self.map_max_z = 1.0
        self.noise_filter_radius = 0.05
        self.noise_filter_point_count = 2
        self.cloud_frame_id = "lidar_odom"
        self.publish_debug_cloud = False

def get_param(name, default, node):
    # コンストラクタでallow_undeclared_parameters=Trueを渡してると、パラメータが無い場合noneが帰る
    v = node.get_parameter(name).value
    if v is not None:
        node.get_logger().info("Found parameter: %s, value: %s" % (name, v))
    else:
        v = default
        node.get_logger().warn("Cannot find value for parameter: %s, assigning "
                        "default: %s" % (name, str(v)))
    return v


def get_params_from_member_names(class_instance, node):
    """クラスのメンバー名をrosのパラメータとして取得する

    Args:
        class_instance (object): パラメータを取得するクラスのインスタンス
        node : ros2のノードハンドル
    """
    keys = class_instance.__dict__.keys()
    for key in keys:
        default = class_instance.__dict__[key]
        class_instance.__dict__[key] = get_param(key, default, node)

def stop_watch(func: object):
    """関数の実行時間を計測するデコレータ

    Args:
        func (object): 計測対象の関数

    Returns:
        戻り値はfuncの戻り値になる

    Examples:
        関数の定義の直前に@stop_watchをつける
        >>> @stop_watch
        >>> def hoge():
        >>>     print("hoge")
    """
    from functools import wraps
    from rclpy.impl import rcutils_logger
    @wraps(func)
    def wrapper(*args, **kargs):
        start = time.perf_counter()
        result = func(*args,**kargs)
        elapsed_time =  time.perf_counter() - start
        rcutils_logger.RcutilsLogger("process time").info(f"{func.__name__}(): {int(elapsed_time * 1000.)} [ms]")
        return result
    return wrapper


def publish_debug_cloud(pcd: o3d.geometry.PointCloud,
                        frame: str, pub: rclpy.publisher.Publisher):
    """o3dのPointCloudをROSのPointCloud2としてpublishする

    Args:
        pcd (o3d.geometry.PointCloud): 変換前の点群
        frame (str): ROSのframe_id(点群が属する座標系の名前)
        pub (rclpy.publisher.Publisher): rosのpublisher
    """
    pc = convert_o3dpc_to_ros_pc2(pcd, frame)
    pc.header.stamp = rclpy.time.Time().to_msg()
    pc.header.frame_id = frame
    pub.publish(pc)

@stop_watch
def transform_o3d_pc(trans: TransformStamped,
                    src_pcd: o3d.geometry.PointCloud) -> o3d.geometry.PointCloud:
    """rosのTransformStampedを使ってOpen3DのPointCloudを座標変換する

    Args:
        trans (TransformStamped): 並進と回転の情報。回転はquaternionで表現されている
        src_pcd (o3d.geometry.PointCloud): 変換前のPointCloud

    Returns:
        o3d.geometry.PointCloud: 変換後のPointCloud
    """
    q = trans._transform.rotation
    # quaternionを回転行列に変換
    rot = quaternion.as_rotation_matrix(np.quaternion(q.w, q.x, q.y, q.z))
    # 同時変換行列を作成
    t = np.eye(4)
    t[:3, :3] = rot
    t[0][3] = trans._transform.translation.x
    t[1][3] = trans._transform.translation.y
    t[2][3] = trans._transform.translation.z
    return deepcopy(src_pcd).transform(t)

@stop_watch
def pass_through_filter(range_dic: Dict[str, List[float]],
                        pcd: o3d.geometry.PointCloud) -> o3d.geometry.PointCloud:
    """Open3DのPointCloudにパススルーフィルタを適用する

    Args:
        range_dic (Dict[str, List[float]]): {"x": [min, max], "y": [min, max], "z": [min, max]}): フィルタの範囲
        pcd (o3d.geometry.PointCloud): Open3DのPointCloud

    Returns:
        o3d.geometry.PointCloud: フィルタ適用後のPointCloud

    References:
        https://github.com/powersimmani/example_3d_pass_through-filter_guide/blob/master/util.py
    """
    points = np.asarray(pcd.points)
    x_range = np.full(points.shape[0], True)
    y_range = np.full(points.shape[0], True)
    z_range = np.full(points.shape[0], True)

    # キーが設定されているものだけを処理する
    if "x" in range_dic:
        x_range = np.logical_and(points[:,0] >= range_dic["x"][0] ,points[:,0] <= range_dic["x"][1])
    if "y" in range_dic:
        y_range = np.logical_and(points[:,1] >= range_dic["y"][0] ,points[:,1] <= range_dic["y"][1])
    if "z" in range_dic:
        z_range = np.logical_and(points[:,2] >= range_dic["z"][0] ,points[:,2] <= range_dic["z"][1])

    pass_through_filter = np.logical_and.reduce([x_range, y_range, z_range])

    pcd.points = o3d.utility.Vector3dVector(points[pass_through_filter])
    return pcd

@stop_watch
def convert_o3dpc_to_ros_pc2(pcd: o3d.geometry.PointCloud, cloud_frame_id: str) -> PointCloud2:
    """Open3DのPointCloudをROSのPointCloud2に変換する

    Args:
        pcd (o3d.geometry.PointCloud): Open3DのPointCloud

    Returns:
        PointCloud2: ROSのPointCloud2
    """

    # rosのpc2はfloat32なので変換する
    # また点群は3次元で4*3=12byteで表現できるが、サンプルの点群が16byte区切りなので,
    # np.appendで0を入れて、16byteに変換する
    points = [np.float32(np.append(p, 0)) for p in pcd.points]
    # 1次元配列に変換
    points = np.hstack(points)
    # 処理が楽なのでバイナリデータに変換してからuint8に変換する
    pb = points.tobytes()
    # 最終的にfloat32(4byte)データを、リトルエンディアンのuint8*4byteに変換する
    pi = np.frombuffer(pb, dtype=np.uint8)

    pc = PointCloud2()
    pc.header.frame_id = cloud_frame_id
    pc.height = 1
    # 点1個あたりのバイト数
    pc.point_step = 16
    # 点の数
    pc.width = int(pi.shape[0] / pc.point_step)
    pc.fields.append(PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1))
    pc.fields.append(PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1))
    pc.fields.append(PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1))
    pc.is_bigendian = False
    pc.row_step = pi.shape[0]
    pc.data = pi.tolist()
    return pc
