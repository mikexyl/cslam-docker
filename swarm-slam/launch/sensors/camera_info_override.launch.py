import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration


def launch_setup(context, *args, **kwargs):
    namespace = LaunchConfiguration("namespace").perform(context)
    calibration_file = LaunchConfiguration("calibration_file").perform(context)

    node_script = os.path.join(
        get_package_share_directory("cslam_experiments"),
        "launch",
        "sensors",
        "camera_info_override_node.py",
    )

    left_override = ExecuteProcess(
        cmd=[
            "python3",
            node_script,
            "--calibration-file", calibration_file,
            "--namespace", namespace,
            "--side", "left",
        ],
        name="camera_info_override_left",
        output="screen",
    )

    right_override = ExecuteProcess(
        cmd=[
            "python3",
            node_script,
            "--calibration-file", calibration_file,
            "--namespace", namespace,
            "--side", "right",
        ],
        name="camera_info_override_right",
        output="screen",
    )

    return [left_override, right_override]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "namespace", default_value="/r0", description=""
            ),
            DeclareLaunchArgument(
                "calibration_file",
                default_value="/data2/graco/ground-calibration/stereo.yaml",
                description="Path to Kalibr stereo calibration YAML",
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
