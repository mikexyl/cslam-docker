import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    OpaqueFunction,
    PushLaunchConfigurations,
    PopLaunchConfigurations,
    DeclareLaunchArgument,
    IncludeLaunchDescription,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node, SetParameter
from launch.substitutions import LaunchConfiguration


def launch_setup(context, *args, **kwargs):
    use_sim_time = LaunchConfiguration("use_sim_time").perform(context)
    robot_id = LaunchConfiguration("robot_id").perform(context)
    namespace = "/r" + robot_id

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
            "calibration_file": "/data2/graco/aerial-calibration/stereo.yaml",
        }.items(),
    )

    # Bag playback
    bag_proc = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("cslam_experiments"),
                "launch",
                "sensors",
                "bag_graco.launch.py",
            )
        ),
        launch_arguments={
            "namespace": namespace,
            "bag_file": LaunchConfiguration("bag_file").perform(context),
            "rate": LaunchConfiguration("rate").perform(context),
            "tf_launch": "graco_aerial_tf.launch.py",
        }.items(),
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

    schedule.append(PushLaunchConfigurations())
    schedule.append(bag_proc)
    schedule.append(PopLaunchConfigurations())

    return schedule


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("robot_id", default_value="0"),
            DeclareLaunchArgument("max_nb_robots", default_value="8"),
            DeclareLaunchArgument(
                "cslam_config_file",
                default_value="graco_aerial_stereo.yaml",
                description="",
            ),
            DeclareLaunchArgument(
                "bag_file",
                default_value="/data2/graco/aerial-01-40m",
                description="",
            ),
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
