"""Swarm-SLAM on one NeuROAM robot: graco_ground_stereo.launch.py with `calibration_file` (the file
maes/datasets/prepare_neuroam.py writes) for the rectification and the static TF. The bags use GRACO's
topic names; the images' frames are camera_left and camera_right."""
import os

import yaml

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    OpaqueFunction,
    PushLaunchConfigurations,
    PopLaunchConfigurations,
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node, SetParameter
from launch.substitutions import LaunchConfiguration
from scipy.spatial.transform import Rotation


def static_tf(parent, child, T=None):
    x, y, z, q = 0.0, 0.0, 0.0, [0.0, 0.0, 0.0, 1.0]
    if T is not None:
        d = T["data"]
        x, y, z = d[3], d[7], d[11]
        q = Rotation.from_matrix([d[0:3], d[4:7], d[8:11]]).as_quat()
    return Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="tf_" + child,
        arguments=["--x", str(x), "--y", str(y), "--z", str(z)]
        + ["--qx", str(q[0]), "--qy", str(q[1]), "--qz", str(q[2]), "--qw", str(q[3])]
        + ["--frame-id", parent, "--child-frame-id", child],
    )


def launch_setup(context, *args, **kwargs):
    use_sim_time = LaunchConfiguration("use_sim_time").perform(context)
    robot_id = LaunchConfiguration("robot_id").perform(context)
    namespace = "/r" + robot_id

    # base_link is the IMU
    calibration_file = LaunchConfiguration("calibration_file").perform(context)
    with open(calibration_file) as f:
        calibration = yaml.safe_load(f)
    base_link = namespace + "_link"
    tf_nodes = [
        static_tf(base_link, "camera_left", calibration["T_Imu_cam0"]),
        static_tf(base_link, "camera_right", calibration["T_Imu_cam1"]),
        static_tf(base_link, "imu_link"),
        static_tf(base_link, "gnss"),  # the cslam config's base frame
    ]

    # CSLAM stereo
    cslam_proc = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("cslam_experiments"),
                "launch",
                "cslam",
                "cslam_stereo.launch.py",
            )
        ),
        launch_arguments={
            "config_path": os.path.join(
                get_package_share_directory("cslam_experiments"), "config/"
            ),
            "config_file": LaunchConfiguration("cslam_config_file").perform(context),
            "robot_id": robot_id,
            "namespace": namespace,
            "max_nb_robots": LaunchConfiguration("max_nb_robots").perform(context),
        }.items(),
    )

    # Stereo odometry
    odom_proc = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("cslam_experiments"),
                "launch",
                "odometry",
                "rtabmap_graco_stereo_odometry.launch.py",
            )
        ),
        launch_arguments={
            "namespace": namespace,
        }.items(),
    )

    # Stereo rectification
    rectify_proc = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("cslam_experiments"),
                "launch",
                "sensors",
                "stereo_rectify.launch.py",
            )
        ),
        launch_arguments={
            "namespace": namespace,
        }.items(),
    )

    # Camera info override (correct stereo rectification parameters)
    camera_info_override_proc = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("cslam_experiments"),
                "launch",
                "sensors",
                "camera_info_override.launch.py",
            )
        ),
        launch_arguments={
            "namespace": namespace,
            "calibration_file": calibration_file,
        }.items(),
    )

    # Bag playback, as bag_graco.launch.py without GRACO's TF
    stereo = namespace + "/stereo_camera/"
    bag_proc = ExecuteProcess(
        cmd=["ros2", "bag", "play", LaunchConfiguration("bag_file").perform(context)]
        + ["-r", LaunchConfiguration("rate").perform(context), "--clock", "--remap"]
        + [
            f"/camera_{side}/{topic}:={stereo}{side}/{topic}{raw}"
            for side in ("left", "right")
            for topic, raw in (("image_raw", ""), ("camera_info", "_raw"))
        ]
        + ["/gnss/imu:=" + namespace + "/imu/data"],
        name="bag",
        output="screen",
    )

    schedule = []
    if use_sim_time.lower() == "true":
        # every node started below runs on the bag's /clock
        schedule.append(SetParameter(name="use_sim_time", value=True))

    schedule.append(PushLaunchConfigurations())
    schedule.append(cslam_proc)
    schedule.append(PopLaunchConfigurations())

    schedule.append(PushLaunchConfigurations())
    schedule.append(odom_proc)
    schedule.append(PopLaunchConfigurations())

    schedule.append(PushLaunchConfigurations())
    schedule.append(rectify_proc)
    schedule.append(PopLaunchConfigurations())

    schedule.append(PushLaunchConfigurations())
    schedule.append(camera_info_override_proc)
    schedule.append(PopLaunchConfigurations())

    schedule.extend(tf_nodes)
    schedule.append(bag_proc)

    return schedule


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("robot_id", default_value="0"),
            DeclareLaunchArgument("max_nb_robots", default_value="6"),
            DeclareLaunchArgument(
                "cslam_config_file",
                default_value="graco_ground_stereo.yaml",
                description="",
            ),
            DeclareLaunchArgument(
                "bag_file",
                description="",
            ),
            DeclareLaunchArgument("calibration_file"),
            DeclareLaunchArgument("rate", default_value="1.0", description="Bag rate"),
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="true",
                description="Run every node on the bag's clock; false: on wall time, "
                "except the nodes that always use the bag's clock",
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
