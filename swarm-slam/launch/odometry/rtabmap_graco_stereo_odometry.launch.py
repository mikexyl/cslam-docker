from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context, *args, **kwargs):
    namespace = LaunchConfiguration("namespace").perform(context)

    parameters = [
        {
            "frame_id": namespace[1:] + "_link",
            "approx_sync": True,
            "approx_sync_max_interval": 0.01,
            "queue_size": 100,
            "wait_imu_to_init": True,
            "use_sim_time": True,
            "Stereo/MaxDisparity": "1024.0",
        }
    ]

    remappings = [
        ("left/image_rect", namespace + "/stereo_camera/left/image_rect"),
        ("left/camera_info", namespace + "/stereo_camera/left/camera_info"),
        ("right/image_rect", namespace + "/stereo_camera/right/image_rect"),
        ("right/camera_info", namespace + "/stereo_camera/right/camera_info"),
        ("imu", namespace + "/imu/data"),
        ("odom", namespace + "/odom"),
    ]

    return [
        # Stereo odometry
        Node(
            package="rtabmap_odom",
            executable="stereo_odometry",
            output="screen",
            name="stereo_odometry",
            parameters=parameters,
            remappings=remappings,
            arguments=[],
        ),
        # IMU filter
        # Node(
        #     package="imu_filter_madgwick",
        #     executable="imu_filter_madgwick_node",
        #     output="screen",
        #     parameters=[
        #         {
        #             "use_mag": False,
        #             "world_frame": "enu",
        #             "publish_tf": False,
        #             "use_sim_time": True,
        #         }
        #     ],
        #     remappings=[
        #         ("imu/data_raw", namespace + "/imu/data_raw"),
        #         ("imu/data", namespace + "/imu/data"),
        #     ],
        # ),
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "namespace", default_value="/r0", description=""
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
