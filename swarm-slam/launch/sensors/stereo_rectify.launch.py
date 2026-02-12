from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context, *args, **kwargs):
    namespace = LaunchConfiguration("namespace").perform(context)

    left_rectify = Node(
        package="image_proc",
        executable="rectify_node",
        name="left_rectify",
        namespace=namespace + "/stereo_camera/left",
        remappings=[
            ("image", "image_raw"),
        ],
        parameters=[{"use_sim_time": True}],
    )

    right_rectify = Node(
        package="image_proc",
        executable="rectify_node",
        name="right_rectify",
        namespace=namespace + "/stereo_camera/right",
        remappings=[
            ("image", "image_raw"),
        ],
        parameters=[{"use_sim_time": True}],
    )

    return [left_rectify, right_rectify]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "namespace", default_value="/r0", description=""
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
