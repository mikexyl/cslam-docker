import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    OpaqueFunction,
    IncludeLaunchDescription,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def launch_setup(context, *args, **kwargs):
    namespace = LaunchConfiguration("namespace").perform(context)
    bag_file = LaunchConfiguration("bag_file").perform(context)
    rate = LaunchConfiguration("rate").perform(context)
    tf_launch = LaunchConfiguration("tf_launch").perform(context)


    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(
                    get_package_share_directory("cslam_experiments"),
                    "launch",
                    "sensors",
                    tf_launch,
                )
            ),
            launch_arguments={
                "base_link": namespace + "_link",
            }.items(),
        ),
        ExecuteProcess(
            cmd=[
                "ros2",
                "bag",
                "play",
                bag_file,
                "-r",
                rate,
                "--clock",
                "--remap",
                # Stereo left
                "/camera_left/image_raw:=" + namespace + "/stereo_camera/left/image_raw",
                "/camera_left/camera_info:=" + namespace + "/stereo_camera/left/camera_info_raw",
                # Stereo right
                "/camera_right/image_raw:=" + namespace + "/stereo_camera/right/image_raw",
                "/camera_right/camera_info:=" + namespace + "/stereo_camera/right/camera_info_raw",
                # IMU
                "/gnss/imu:=" + namespace + "/imu/data",
            ],
            name="bag",
            output="screen",
        ),
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("bag_file", default_value="", description=""),
            DeclareLaunchArgument("namespace", default_value="/r0", description=""),
            DeclareLaunchArgument("rate", default_value="1.0", description=""),
            DeclareLaunchArgument(
                "tf_launch",
                default_value="graco_ground_tf.launch.py",
                description="TF launch file name (graco_ground_tf.launch.py or graco_aerial_tf.launch.py)",
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
