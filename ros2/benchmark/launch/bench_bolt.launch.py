# Copyright 2026 voidrobot
# SPDX-License-Identifier: Apache-2.0

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode


def _launch_setup(context, *args, **kwargs):
    namespace = LaunchConfiguration("namespace").perform(context).strip()
    node_name = LaunchConfiguration("node_name").perform(context).strip()
    stream_mode = LaunchConfiguration("stream_mode").perform(context).strip().lower()
    depth_profile = LaunchConfiguration("depth_profile").perform(context).strip()
    color_profile = LaunchConfiguration("color_profile").perform(context).strip()
    infra_profile = LaunchConfiguration("infra_profile").perform(context).strip() or depth_profile
    warmup_sec = float(LaunchConfiguration("warmup_sec").perform(context))
    measure_sec = float(LaunchConfiguration("measure_sec").perform(context))
    out_json = LaunchConfiguration("out_json").perform(context).strip()
    use_standard_msgs = LaunchConfiguration("use_standard_msgs").perform(context).strip().lower() == "true"
    pool_size = int(LaunchConfiguration("qirp_dmabuf_pool_size").perform(context))
    enable_preview = LaunchConfiguration("enable_preview").perform(context).strip().lower() in ("true", "1", "yes", "on")
    preview_pc_stride = int(LaunchConfiguration("preview_pc_stride").perform(context))

    prefix = f"/{namespace}/{node_name}" if namespace else f"/{node_name}"

    if stream_mode == "color":
        bolt_params = {
            "enable_color": True,
            "enable_depth": False,
            "enable_infra1": False,
            "enable_infra2": False,
            "enable_gyro": False,
            "enable_accel": False,
            "rgb_camera.color_profile": color_profile,
            "rgb_camera.enable_auto_exposure": False,
            "rgb_camera.exposure": 85,
            "rgb_camera.auto_exposure_priority": False,
            "align_depth.enable": False,
            "pointcloud.enable": False,
            "use_qirp_transport": not use_standard_msgs,
            "qirp_dmabuf_pool_size": pool_size,
            "publish_tf": True,
        }
    elif stream_mode == "ir_stereo":
        bolt_params = {
            "enable_color": False,
            "enable_depth": False,
            "enable_infra1": True,
            "enable_infra2": True,
            "enable_gyro": False,
            "enable_accel": False,
            "depth_module.infra_profile": infra_profile,
            "depth_module.enable_auto_exposure": False,
            "depth_module.exposure": 8500,
            "infra_format": "y8",
            "align_depth.enable": False,
            "pointcloud.enable": False,
            "use_qirp_transport": False,
            "qirp_dmabuf_pool_size": pool_size,
            "publish_tf": True,
        }
    else:
        bolt_params = {
            "enable_color": True,
            "enable_depth": True,
            "enable_infra1": False,
            "enable_infra2": False,
            "enable_gyro": False,
            "enable_accel": False,
            "rgb_camera.color_profile": color_profile,
            "rgb_camera.enable_auto_exposure": False,
            "rgb_camera.exposure": 85,
            "rgb_camera.auto_exposure_priority": False,
            "depth_module.depth_profile": depth_profile,
            "depth_module.enable_auto_exposure": False,
            "depth_module.exposure": 8500,
            "align_depth.enable": True,
            "pointcloud.enable": True,
            "pointcloud.ordered_pc": False,
            "pointcloud.coord_frame": "depth",
            "use_qirp_transport": not use_standard_msgs,
            "qirp_dmabuf_pool_size": pool_size,
            "publish_tf": True,
        }

    bolt_node = ComposableNode(
        package="realsense_qcom_bolt",
        plugin="realsense_qcom_bolt::BoltNode",
        namespace=namespace,
        name=node_name,
        parameters=[bolt_params],
        extra_arguments=[{"use_intra_process_comms": True}],
    )

    bench_node = ComposableNode(
        package="realsense_benchmark",
        plugin="realsense_benchmark::RealsenseBenchNode",
        name="realsense_bench",
        parameters=[{
            "stream_mode": stream_mode,
            "use_standard_msgs": True if stream_mode == "ir_stereo" else use_standard_msgs,
            "aligned_depth_use_standard_msgs": True,
            "warmup_sec": warmup_sec,
            "measure_sec": measure_sec,
            "out_json": out_json,
            "color_topic": f"{prefix}/color/image_raw",
            "aligned_depth_topic": f"{prefix}/aligned_depth_to_color/image_raw",
            "pointcloud_topic": f"{prefix}/depth/color/points",
            "infra1_topic": f"{prefix}/infra1/image_rect_raw",
            "infra2_topic": f"{prefix}/infra2/image_rect_raw",
            "enable_preview": enable_preview,
            "preview_pc_stride": preview_pc_stride,
        }],
        extra_arguments=[{"use_intra_process_comms": True}],
    )

    container = ComposableNodeContainer(
        name="realsense_qcom_bolt_bench_container",
        namespace="",
        package="rclcpp_components",
        executable="component_container_mt",
        composable_node_descriptions=[bolt_node, bench_node],
        output="screen",
    )

    return [container]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("namespace", default_value="camera"),
        DeclareLaunchArgument("node_name", default_value="camera"),
        DeclareLaunchArgument("stream_mode", default_value="rgbd"),
        DeclareLaunchArgument("depth_profile", default_value="848x480x60"),
        DeclareLaunchArgument("color_profile", default_value="848x480x60"),
        DeclareLaunchArgument("infra_profile", default_value=""),
        DeclareLaunchArgument("warmup_sec", default_value="8.0"),
        DeclareLaunchArgument("measure_sec", default_value="30.0"),
        DeclareLaunchArgument("out_json", default_value="/tmp/bench_bolt.json"),
        DeclareLaunchArgument("use_standard_msgs", default_value="false"),
        DeclareLaunchArgument("qirp_dmabuf_pool_size", default_value="8"),
        DeclareLaunchArgument("enable_preview", default_value="false"),
        DeclareLaunchArgument("preview_pc_stride", default_value="19"),
        OpaqueFunction(function=_launch_setup),
    ])
