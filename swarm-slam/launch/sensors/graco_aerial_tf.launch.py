from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    """Static TF tree for graco aerial robots.

    Frame tree (base_link = IMU frame):
        base_link
        ├── camera_left_link   (T_Imu_cam0 from aerial-calibration/stereo-imu.yaml)
        │   └── camera_21320039   (identity, T_Imu_cam already in optical convention)
        ├── camera_right_link  (T_Imu_cam1 from aerial-calibration/stereo-imu.yaml)
        │   └── camera_21184493   (identity, T_Imu_cam already in optical convention)
        ├── imu_link (identity)
        └── gnss (identity)

    T_Imu_cam from Kalibr maps IMU frame directly to the camera optical frame
    (z forward, x right, y down). The camera_link → optical_frame transforms are
    identity (just frame aliases matching bag camera_info frame_id).
    """
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "base_link", default_value="/r0_link", description=""
            ),
            # base_link (IMU) -> camera_left_link (T_Imu_cam0)
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                name="base_link_to_left_camera",
                arguments=[
                    "--x", "0.21743355",
                    "--y", "0.04673507",
                    "--z", "-0.01191991",
                    "--qx", "-0.00476865",
                    "--qy", "0.70793243",
                    "--qz", "0.70626325",
                    "--qw", "-0.0010806",
                    "--frame-id", LaunchConfiguration("base_link"),
                    "--child-frame-id", "camera_left_link",
                ],
            ),
            # camera_left_link -> camera_21320039 (optical frame)
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                name="left_camera_to_optical",
                arguments=[
                    "--x", "0.0",
                    "--y", "0.0",
                    "--z", "0.0",
                    "--qx", "0.0",
                    "--qy", "0.0",
                    "--qz", "0.0",
                    "--qw", "1.0",
                    "--frame-id", "camera_left_link",
                    "--child-frame-id", "camera_21320039",
                ],
            ),
            # base_link (IMU) -> camera_right_link (T_Imu_cam1)
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                name="base_link_to_right_camera",
                arguments=[
                    "--x", "-0.21651824",
                    "--y", "0.04683164",
                    "--z", "-0.01111243",
                    "--qx", "0.00024111",
                    "--qy", "0.70750923",
                    "--qz", "0.70668906",
                    "--qw", "0.00460463",
                    "--frame-id", LaunchConfiguration("base_link"),
                    "--child-frame-id", "camera_right_link",
                ],
            ),
            # camera_right_link -> camera_21184493 (optical frame)
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                name="right_camera_to_optical",
                arguments=[
                    "--x", "0.0",
                    "--y", "0.0",
                    "--z", "0.0",
                    "--qx", "0.0",
                    "--qy", "0.0",
                    "--qz", "0.0",
                    "--qw", "1.0",
                    "--frame-id", "camera_right_link",
                    "--child-frame-id", "camera_21184493",
                ],
            ),
            # IMU frame alias
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                name="base_link_to_imu",
                arguments=[
                    "--x", "0.0",
                    "--y", "0.0",
                    "--z", "0.0",
                    "--qx", "0.0",
                    "--qy", "0.0",
                    "--qz", "0.0",
                    "--qw", "1.0",
                    "--frame-id", LaunchConfiguration("base_link"),
                    "--child-frame-id", "imu_link",
                ],
            ),
            # GNSS/IMU sensor frame (IMU messages use "gnss" as frame_id)
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                name="base_link_to_gnss",
                arguments=[
                    "--x", "0.0",
                    "--y", "0.0",
                    "--z", "0.0",
                    "--qx", "0.0",
                    "--qy", "0.0",
                    "--qz", "0.0",
                    "--qw", "1.0",
                    "--frame-id", LaunchConfiguration("base_link"),
                    "--child-frame-id", "gnss",
                ],
            ),
        ]
    )
