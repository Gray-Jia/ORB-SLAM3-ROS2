from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


CALIBRATIONS = {
    "mono": "Monocular/EuRoC.yaml",
    "stereo": "Stereo/EuRoC.yaml",
    "rgbd": "RGB-D/TUM1.yaml",
    "mono_inertial": "Monocular-Inertial/EuRoC.yaml",
    "stereo_inertial": "Stereo-Inertial/EuRoC.yaml",
}
PACKAGE_NAME = "orb_slam3_ros2"


def launch_node(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    share = Path(get_package_share_directory(PACKAGE_NAME))
    mode = value("mode")
    settings = value("settings") or str(share / "settings" / CALIBRATIONS[mode])
    vocabulary = value("vocabulary") or str(share / "vocabulary" / "ORBvoc.txt")
    parameters = {
        "mode": mode,
        "settings": settings,
        "vocabulary": vocabulary,
        "output_dir": value("output_dir"),
        "use_viewer": value("use_viewer") == "true",
    }
    for name in ("image_topic", "second_image_topic", "imu_topic"):
        if value(name):
            parameters[name] = value(name)

    return [Node(
        package=PACKAGE_NAME,
        executable="slam_node",
        output="screen",
        parameters=[parameters],
    )]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("mode", default_value="mono", choices=list(CALIBRATIONS)),
        DeclareLaunchArgument("settings", default_value="", description="ORB-SLAM3 calibration YAML"),
        DeclareLaunchArgument("vocabulary", default_value="", description="Uncompressed ORB vocabulary"),
        DeclareLaunchArgument("output_dir", default_value="", description="New directory for TUM trajectories"),
        DeclareLaunchArgument("use_viewer", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("image_topic", default_value=""),
        DeclareLaunchArgument("second_image_topic", default_value=""),
        DeclareLaunchArgument("imu_topic", default_value=""),
        OpaqueFunction(function=launch_node),
    ])
