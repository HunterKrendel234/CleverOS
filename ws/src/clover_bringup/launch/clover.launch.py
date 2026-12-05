from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode


def _launch_camera(context, *args, **kwargs):
    del args, kwargs
    config_path = Path(context.perform_substitution(LaunchConfiguration("config_file")))
    with config_path.open("r", encoding="utf-8") as config_stream:
        config = yaml.safe_load(config_stream) or {}

    features = config.get("features", {})
    if not features.get("camera", True):
        return [LogInfo(msg=f"Camera pipeline disabled by {config_path}")]

    camera_parameters = config.get("camera_ros", {})
    splitter_parameters = config.get("camera_splitter", {})
    components = [
        ComposableNode(
            package="camera_ros",
            plugin="camera::CameraNode",
            name="camera",
            namespace="main_camera",
            parameters=[camera_parameters],
            remappings=[
                ("/main_camera/camera/image_raw", "/main_camera/image_raw_original"),
                ("/main_camera/camera/camera_info", "/main_camera/camera_info_original"),
            ],
            extra_arguments=[{"use_intra_process_comms": True}],
        ),
        ComposableNode(
            package="clover_core",
            plugin="clover_core::CameraSplitterNode",
            name="camera_splitter_node",
            parameters=[splitter_parameters],
            extra_arguments=[{"use_intra_process_comms": True}],
        ),
    ]

    return [
        ComposableNodeContainer(
            name="clover_camera_container",
            namespace="",
            package="rclcpp_components",
            executable="component_container_mt",
            composable_node_descriptions=components,
            output="screen",
        )
    ]


def generate_launch_description():
    package_share = Path(get_package_share_directory("clover_bringup"))
    default_config = str(package_share / "config" / "clover.yaml")
    cyclone_config = (package_share / "config" / "cyclonedds.xml").as_uri()
    return LaunchDescription(
        [
            SetEnvironmentVariable(name="RMW_IMPLEMENTATION", value="rmw_cyclonedds_cpp"),
            SetEnvironmentVariable(name="CYCLONEDDS_URI", value=cyclone_config),
            DeclareLaunchArgument(
                "config_file",
                default_value=default_config,
                description="Path to the shared CloverOS feature and camera configuration.",
            ),
            OpaqueFunction(function=_launch_camera),
        ]
    )
