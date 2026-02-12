#!/usr/bin/env python3
"""ROS2 node that overrides camera_info with correct stereo rectification parameters.

Reads a Kalibr stereo calibration file, computes stereo rectification via
cv2.stereoRectify, and republishes camera_info messages with corrected K, D, R, P.
"""

import argparse

import cv2
import numpy as np
import rclpy
import yaml
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from sensor_msgs.msg import CameraInfo


def load_kalibr_calibration(calibration_file):
    """Load Kalibr stereo.yaml and compute stereo rectification parameters.

    Returns (K1, D1, R1, P1, K2, D2, R2, P2).
    """
    with open(calibration_file, "r") as f:
        calib = yaml.safe_load(f)

    cam0 = calib["cam0"]
    cam1 = calib["cam1"]

    # Build intrinsic matrices from [fu, fv, cu, cv]
    fu0, fv0, cu0, cv0 = cam0["intrinsics"]
    K1 = np.array([[fu0, 0, cu0], [0, fv0, cv0], [0, 0, 1]], dtype=np.float64)

    fu1, fv1, cu1, cv1 = cam1["intrinsics"]
    K2 = np.array([[fu1, 0, cu1], [0, fv1, cv1], [0, 0, 1]], dtype=np.float64)

    # Distortion coefficients [k1, k2, r1, r2]
    D1 = np.array(cam0["distortion_coeffs"], dtype=np.float64)
    D2 = np.array(cam1["distortion_coeffs"], dtype=np.float64)

    # Image size from cam0 resolution [width, height]
    image_size = tuple(cam0["resolution"])

    # Extrinsics: T_cam1_cam0 stored as top-level key with rows/cols/data
    T_data = calib["T_cam1_cam0"]
    T = np.array(T_data["data"], dtype=np.float64).reshape(
        T_data["rows"], T_data["cols"]
    )
    R = T[:3, :3]
    t = T[:3, 3]

    # Compute stereo rectification
    R1, R2, P1, P2, _, _, _ = cv2.stereoRectify(
        K1, D1, K2, D2, image_size, R, t
    )

    return K1, D1, R1, P1, K2, D2, R2, P2


class CameraInfoOverride(Node):
    def __init__(self, namespace, side, K, D, R, P):
        super().__init__("camera_info_override_" + side)
        self.K = K
        self.D = D
        self.R = R
        self.P = P

        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            depth=10,
        )

        self.sub = self.create_subscription(
            CameraInfo,
            namespace + "/stereo_camera/" + side + "/camera_info_raw",
            self.callback,
            qos,
        )
        self.pub = self.create_publisher(
            CameraInfo,
            namespace + "/stereo_camera/" + side + "/camera_info",
            qos,
        )

    def callback(self, msg):
        # Override K (3x3 flattened row-major)
        msg.k = self.K.flatten().tolist()
        # Override D
        msg.d = self.D.flatten().tolist()
        # Override R (3x3 flattened row-major)
        msg.r = self.R.flatten().tolist()
        # Override P (3x4 flattened row-major)
        msg.p = self.P.flatten().tolist()
        # Set distortion model
        msg.distortion_model = "plumb_bob"
        self.pub.publish(msg)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--calibration-file", required=True)
    parser.add_argument("--namespace", required=True)
    parser.add_argument("--side", required=True, choices=["left", "right"])
    args = parser.parse_args()

    K1, D1, R1, P1, K2, D2, R2, P2 = load_kalibr_calibration(
        args.calibration_file
    )

    if args.side == "left":
        K, D, R, P = K1, D1, R1, P1
    else:
        K, D, R, P = K2, D2, R2, P2

    rclpy.init()
    node = CameraInfoOverride(args.namespace, args.side, K, D, R, P)
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
