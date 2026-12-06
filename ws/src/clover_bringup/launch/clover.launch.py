from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction, SetEnvironmentVariable
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode


def _launch_camera(context, *args, **kwargs):
    del args, kwargs
    config_path = Path(context.perform_substitution(LaunchConfiguration("config_file")))
    with config_path.open("r", encoding="utf-8") as config_stream:
        config = yaml.safe_load(config_stream) or {}

    features = config.get("features", {})
    actions = []
    components = []
    camera_enabled = features.get("camera", True)
    aruco_enabled = features.get("aruco", True)
    optical_flow_enabled = features.get("optical_flow", True)

    led_nodes = []
    if features.get("leds", False):
        led_nodes.append(Node(package="clover_peripherals", executable="led_node",
                              name="led_node", output="screen", parameters=[config.get("led", {})]))
    led_mode = LaunchConfiguration("led_mode").perform(context)
    if led_mode == "only":
        return led_nodes
    if led_mode == "inline":
        actions.extend(led_nodes)

    if features.get("mavros", True):
        mavros_config = config.get("mavros", {})
        mavros_launch = Path(get_package_share_directory("mavros")) / "launch" / "node.launch"
        actions.append(
            IncludeLaunchDescription(
                AnyLaunchDescriptionSource(str(mavros_launch)),
                launch_arguments={
                    "pluginlists_yaml": str(Path(get_package_share_directory("clover_bringup")) / "config/mavros_plugins.yaml"),
                    "config_yaml": str(Path(get_package_share_directory("clover_bringup")) / "config/mavros_px4.yaml"),
                    "fcu_url": mavros_config.get("fcu_url", "serial:///dev/ttyAMA0:921600"),
                    "gcs_url": mavros_config.get("gcs_url", ""),
                    "tgt_system": str(mavros_config.get("tgt_system", "1")),
                    "tgt_component": str(mavros_config.get("tgt_component", "1")),
                }.items(),
            )
        )

    if features.get("web", True):
        actions.append(Node(
            package="web_video_server", executable="web_video_server", output="screen",
            parameters=[{"address": "127.0.0.1", "default_qos_profile": "sensor_data"}],
        ))

    if camera_enabled:
        camera_tf = config.get("camera_tf", {})
        actions.append(
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                name="main_camera_frame",
                arguments=[
                    "--x", str(camera_tf.get("x", 0.05)),
                    "--y", str(camera_tf.get("y", 0.0)),
                    "--z", str(camera_tf.get("z", -0.07)),
                    "--roll", str(camera_tf.get("roll", 3.1415926)),
                    "--pitch", str(camera_tf.get("pitch", 0.0)),
                    "--yaw", str(camera_tf.get("yaw", -1.5707963)),
                    "--frame-id", camera_tf.get("parent_frame", "base_link"),
                    "--child-frame-id", camera_tf.get("child_frame", "main_camera_optical"),
                ],
                output="screen",
            )
        )
        components.extend(
            [
                ComposableNode(
                    package="camera_ros",
                    plugin="camera::CameraNode",
                    name="camera",
                    namespace="main_camera",
                    parameters=[config.get("camera_ros", {})],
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
                    parameters=[config.get("camera_splitter", {})],
                    extra_arguments=[{"use_intra_process_comms": True}],
                ),
            ]
        )

        if aruco_enabled:
            bringup_share = Path(get_package_share_directory("clover_bringup"))
            aruco_map = dict(config.get("aruco_map", {}))
            aruco_map["map"] = str(bringup_share / "maps" / aruco_map.get("map_file", "map.txt"))
            aruco_map.pop("map_file", None)
            if features.get("vpe_publisher", False):
                aruco_map["frame_id"] = "aruco_map_detected"
            components.extend(
                [
                    ComposableNode(
                        package="aruco_pose",
                        plugin="aruco_pose::ArucoMapNode",
                        name="aruco_map",
                        parameters=[aruco_map],
                        extra_arguments=[{"use_intra_process_comms": True}],
                    ),
                    ComposableNode(
                        package="aruco_pose",
                        plugin="aruco_pose::ArucoDetectNode",
                        name="aruco_detect",
                        parameters=[config.get("aruco_detect", {})],
                        extra_arguments=[{"use_intra_process_comms": True}],
                    ),
                ]
            )
        if optical_flow_enabled:
            optical_flow = dict(config.get("optical_flow", {}))
            if features.get("vpe_publisher", False):
                optical_flow["disable_on_vpe"] = True
            components.append(
                ComposableNode(
                    package="clover_core",
                    plugin="clover_core::OpticalFlowNode",
                    name="optical_flow",
                    parameters=[optical_flow],
                    extra_arguments=[{"use_intra_process_comms": True}],
                )
            )

    if features.get("rangefinder", False):
        rangefinder_tf = config.get("rangefinder_tf", {})
        actions.append(
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                name="rangefinder_frame",
                arguments=[
                    "--x", str(rangefinder_tf.get("x", 0.0)),
                    "--y", str(rangefinder_tf.get("y", 0.0)),
                    "--z", str(rangefinder_tf.get("z", -0.05)),
                    "--roll", str(rangefinder_tf.get("roll", 0.0)),
                    "--pitch", str(rangefinder_tf.get("pitch", 1.5707963268)),
                    "--yaw", str(rangefinder_tf.get("yaw", 0.0)),
                    "--frame-id", rangefinder_tf.get("parent_frame", "base_link"),
                    "--child-frame-id", rangefinder_tf.get("child_frame", "rangefinder"),
                ],
                output="screen",
            )
        )
        actions.append(
            Node(
                package="clover_peripherals",
                executable="vl53l1x_node",
                name="vl53l1x_node",
                output="screen",
                parameters=[config.get("rangefinder", {})],
            )
        )

    if features.get("vpe_publisher", False):
        vpe = dict(config.get("vpe_publisher", {}))
        vpe_remappings = [("/vpe_publisher/vpe", "/mavros/vision_pose/pose")]
        if aruco_enabled:
            vpe_remappings.append(("/vpe_publisher/pose_cov", "/aruco_map/pose"))
            vpe["frame_id"] = "aruco_map_detected"
            vpe.setdefault("offset_frame_id", "aruco_map")
        components.append(
            ComposableNode(
                package="clover_core",
                plugin="clover_core::VpePublisherNode",
                name="vpe_publisher",
                parameters=[vpe],
                remappings=vpe_remappings,
                extra_arguments=[{"use_intra_process_comms": True}],
            )
        )

    if components:
        actions.append(
            ComposableNodeContainer(
                name="clover_camera_container",
                namespace="",
                package="rclcpp_components",
                executable="component_container_mt",
                composable_node_descriptions=components,
                output="screen",
            )
        )
    elif not camera_enabled:
        actions.append(LogInfo(msg=f"Camera pipeline disabled by {config_path}"))

    actions.append(
        Node(
            package="clover_core",
            executable="simple_offboard",
            name="simple_offboard",
            output="screen",
            parameters=[config.get("simple_offboard", {})],
        )
    )
    return actions


def generate_launch_description():
    package_share = Path(get_package_share_directory("clover_bringup"))
    default_config = str(package_share / "config" / "clover.yaml")
    cyclone_config = (package_share / "config" / "cyclonedds.xml").as_uri()
    return LaunchDescription(
        [
            SetEnvironmentVariable(name="RMW_IMPLEMENTATION", value="rmw_cyclonedds_cpp"),
            SetEnvironmentVariable(name="CYCLONEDDS_URI", value=cyclone_config),
            DeclareLaunchArgument("led_mode", default_value="inline", choices=["inline", "external", "only"]),
            DeclareLaunchArgument(
                "config_file",
                default_value=default_config,
                description="Path to the shared CloverOS feature and camera configuration.",
            ),
            OpaqueFunction(function=_launch_camera),
        ]
    )
