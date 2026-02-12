from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    """Static TF tree for graco ground robots.

    Frame tree (base_link = IMU frame):
        base_link
        ├── camera_left_link   (T_Imu_cam0 from ground-calibration/stereo-imu.yaml)
        │   └── camera_left_optical_frame  (identity, T_Imu_cam already in optical convention)
        ├── camera_right_link  (T_Imu_cam1 from ground-calibration/stereo-imu.yaml)
        │   └── camera_right_optical_frame (identity, T_Imu_cam already in optical convention)
        ├── imu_link (identity)
        └── gnss (identity)

    T_Imu_cam from Kalibr maps IMU frame directly to the camera optical frame
    (z forward, x right, y down). The camera_link → optical_frame transforms are
    identity (just frame aliases).

    TODO: Replace camera_left_optical_frame / camera_right_optical_frame with
    the actual ground camera serial numbers from the bag camera_info messages.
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
                    "--x", "-0.11655291",
                    "--y", "0.01614558",
                    "--z", "0.07950961",
                    "--qx", "0.70856626",
                    "--qy", "0.00559587",
                    "--qz", "-0.00644251",
                    "--qw", "-0.70559268",
                    "--frame-id", LaunchConfiguration("base_link"),
                    "--child-frame-id", "camera_left_link",
                ],
            ),
            # camera_left_link -> optical frame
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
                    "--child-frame-id", "camera_21239776",
                ],
            ),
            # base_link (IMU) -> camera_right_link (T_Imu_cam1)
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                name="base_link_to_right_camera",
                arguments=[
                    "--x", "0.11568842",
                    "--y", "0.01651153",
                    "--z", "0.07766165",
                    "--qx", "0.70891802",
                    "--qy", "-0.00744719",
                    "--qz", "-0.00696076",
                    "--qw", "-0.70521722",
                    "--frame-id", LaunchConfiguration("base_link"),
                    "--child-frame-id", "camera_right_link",
                ],
            ),
            # camera_right_link -> optical frame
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
                    "--child-frame-id", "camera_21387977",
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
