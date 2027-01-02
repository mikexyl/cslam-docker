"""Swarm-SLAM with LiDAR on one NeuROAM robot: upstream's cslam_lidar.launch.py (ScanContext and
TEASER++) with its ouster_lidar.yaml, and RTAB-Map ICP odometry as in its Ouster + VectorNav launch
file. Everything is in the LiDAR's frame, which Swarm-SLAM assumes for the point clouds.
`calibration_file` is the file maes/datasets/prepare_neuroam.py writes. Needs Dockerfile.lidar's image."""
import os

import numpy as np
import yaml

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    PopLaunchConfigurations,
    PushLaunchConfigurations,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter
from scipy.spatial.transform import Rotation

LIDAR_FRAME, IMU_FRAME = "os_lidar", "imu_link"  # the bags' frame ids


def launch_setup(context, *args, **kwargs):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    share = get_package_share_directory("cslam_experiments")
    robot_id, use_sim_time = arg("robot_id"), arg("use_sim_time").lower() == "true"
    namespace = "/r" + robot_id

    def include(folder, name, arguments):
        source = PythonLaunchDescriptionSource(os.path.join(share, "launch", folder, name))
        return [
            PushLaunchConfigurations(),
            IncludeLaunchDescription(source, launch_arguments=arguments.items()),
            PopLaunchConfigurations(),
        ]

    with open(arg("calibration_file")) as f:
        T_imu_lidar = yaml.safe_load(f)["T_Imu_lidar"]["data"]
    T = np.linalg.inv(np.array(T_imu_lidar, float).reshape(4, 4))
    x, y, z = map(str, T[:3, 3])
    qx, qy, qz, qw = map(str, Rotation.from_matrix(T[:3, :3]).as_quat())
    imu_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="tf_imu",
        arguments=["--x", x, "--y", y, "--z", z, "--qx", qx, "--qy", qy, "--qz", qz, "--qw", qw]
        + ["--frame-id", LIDAR_FRAME, "--child-frame-id", IMU_FRAME],
    )

    cslam = include(
        "cslam",
        "cslam_lidar.launch.py",
        {
            "config_path": os.path.join(share, "config/"),
            "config_file": arg("cslam_config_file"),
            "robot_id": robot_id,
            "namespace": namespace,
            "max_nb_robots": arg("max_nb_robots"),
        },
    )
    odometry = include(
        "odometry",
        "rtabmap_ouster_lidar_odometry.launch.py",
        {
            "namespace": namespace,
            "robot_id": robot_id,
            "frame_id": LIDAR_FRAME,
            "scan_cloud_topic": namespace + "/pointcloud",
            "imu_topic": namespace + "/imu/data",
            "use_sim_time": str(use_sim_time).lower(),
            "log_level": "info",
        },
    )
    bag = ExecuteProcess(
        cmd=["ros2", "bag", "play", arg("bag_file"), "-r", arg("rate"), "--clock", "--remap"]
        + [f"/ouster/points:={namespace}/pointcloud", f"/gnss/imu:={namespace}/imu/data"],
        name="bag",
        output="screen",
    )
    clock = [SetParameter(name="use_sim_time", value=True)] if use_sim_time else []
    return [*clock, imu_tf, *cslam, *odometry, bag]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("robot_id", default_value="0"),
            DeclareLaunchArgument("max_nb_robots", default_value="2"),
            DeclareLaunchArgument("cslam_config_file", default_value="ouster_lidar.yaml"),
            DeclareLaunchArgument("bag_file"),
            DeclareLaunchArgument("calibration_file"),
            DeclareLaunchArgument("rate", default_value="1.0", description="Bag rate"),
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            OpaqueFunction(function=launch_setup),
        ]
    )
