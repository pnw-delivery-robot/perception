"""Builders for synthetic ROS 2 messages and bags. No real recordings or images of people are used in tests."""
from __future__ import annotations

import math
from pathlib import Path

import numpy as np
import pytest
from rosbags.rosbag2 import StoragePlugin, Writer

from perception.eval.bag import typestore


class Msgs:
    def __init__(self):
        self.ts = typestore()
        self.T = self.ts.types

    def header(self, t: float, frame="base_link"):
        sec = int(t)
        return self.T["std_msgs/msg/Header"](stamp=self.T["builtin_interfaces/msg/Time"](
            sec=sec, nanosec=int(round((t - sec) * 1e9))), frame_id=frame)

    def pose(self, x=0.0, y=0.0, yaw=0.0):
        P, Q = self.T["geometry_msgs/msg/Point"], self.T["geometry_msgs/msg/Quaternion"]
        return self.T["geometry_msgs/msg/Pose"](position=P(x=x, y=y, z=0.0),
                                                orientation=Q(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2)))

    def odom(self, t, x, y, yaw=0.0):
        T = self.T
        pwc = T["geometry_msgs/msg/PoseWithCovariance"](pose=self.pose(x, y, yaw), covariance=np.zeros(36))
        V = T["geometry_msgs/msg/Vector3"]
        tw = T["geometry_msgs/msg/Twist"](linear=V(x=0.0, y=0.0, z=0.0), angular=V(x=0.0, y=0.0, z=0.0))
        twc = T["geometry_msgs/msg/TwistWithCovariance"](twist=tw, covariance=np.zeros(36))
        return T["nav_msgs/msg/Odometry"](header=self.header(t, "map"), child_frame_id="base_link", pose=pwc, twist=twc)

    def people(self, t, pts):
        return self.T["geometry_msgs/msg/PoseArray"](header=self.header(t, "map"), poses=[self.pose(x, y) for x, y in pts])

    def scan(self, t, ranges, angle_min, inc):
        r = np.asarray(ranges, dtype=np.float32)
        return self.T["sensor_msgs/msg/LaserScan"](
            header=self.header(t, "lidar"), angle_min=angle_min, angle_max=angle_min + inc * (len(r) - 1),
            angle_increment=inc, time_increment=0.0, scan_time=0.1, range_min=0.05, range_max=12.0,
            ranges=r, intensities=np.zeros_like(r))

    def detections(self, t, dets):
        T = self.T
        out = []
        for x, y, label in dets:
            hyp = T["vision_msgs/msg/ObjectHypothesisWithPose"](
                hypothesis=T["vision_msgs/msg/ObjectHypothesis"](class_id=label, score=1.0),
                pose=T["geometry_msgs/msg/PoseWithCovariance"](pose=self.pose(x, y), covariance=np.zeros(36)))
            bbox = T["vision_msgs/msg/BoundingBox3D"](center=self.pose(x, y),
                                                      size=T["geometry_msgs/msg/Vector3"](x=0.3, y=0.3, z=1.7))
            out.append(T["vision_msgs/msg/Detection3D"](header=self.header(t), results=[hyp], bbox=bbox, id=""))
        return T["vision_msgs/msg/Detection3DArray"](header=self.header(t), detections=out)

    def string(self, s):
        return self.T["std_msgs/msg/String"](data=s)

    def boolean(self, b):
        return self.T["std_msgs/msg/Bool"](data=b)

    def float32(self, f):
        return self.T["std_msgs/msg/Float32"](data=f)

    def image(self, t, arr, encoding):
        h, w = arr.shape[:2]
        step = arr.strides[0]
        return self.T["sensor_msgs/msg/Image"](header=self.header(t, "camera"), height=h, width=w, encoding=encoding,
                                               is_bigendian=0, step=step,
                                               data=np.ascontiguousarray(arr).view(np.uint8).reshape(-1))

    def compressed(self, t, data: bytes, fmt="png"):
        return self.T["sensor_msgs/msg/CompressedImage"](header=self.header(t, "camera"), format=fmt,
                                                         data=np.frombuffer(data, dtype=np.uint8))


TYPES = {
    "/ground_truth": "nav_msgs/msg/Odometry", "/sim/pedestrians": "geometry_msgs/msg/PoseArray",
    "/scan": "sensor_msgs/msg/LaserScan", "/perception/obstacles": "vision_msgs/msg/Detection3DArray",
    "/perception/safety": "std_msgs/msg/String", "/perception/stop": "std_msgs/msg/Bool",
    "/route_follower/progress": "std_msgs/msg/Float32",
}


def write_bag(path: Path, msgs: Msgs, items, types=None, storage=StoragePlugin.MCAP) -> Path:
    """items: (topic, time_s, message) in recording order."""
    types = dict(TYPES, **(types or {}))
    with Writer(path, version=9, storage_plugin=storage) as w:
        conns = {}
        for topic, t, msg in items:
            if topic not in conns:
                conns[topic] = w.add_connection(topic, types[topic], typestore=msgs.ts)
            w.write(conns[topic], int(t * 1e9), msgs.ts.serialize_cdr(msg, types[topic]))
    return path


@pytest.fixture
def msgs():
    return Msgs()
