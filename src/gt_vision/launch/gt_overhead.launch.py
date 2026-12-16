"""Overhead vision. Set enable_camera:=false for externally published raw frames."""
from pathlib import Path
import math
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration as Arg
from launch_ros.actions import Node


def pipeline(context):
    cfg = Path(get_package_share_directory("gt_vision")) / "config"
    size = float(Arg("tag_size_m").perform(context))
    if not math.isfinite(size) or size <= 0:
        raise ValueError("Measure the outer black edge of the tag in metres")
    nodes = []
    if IfCondition(Arg("enable_camera")).evaluate(context):
        path = Path(Arg("calibration").perform(context)).expanduser().resolve()
        if not path.is_file():
            raise ValueError(f"Missing real calibration: {path}. Run calibrate_checkerboard first.")
        model = yaml.safe_load(path.read_text())
        template = yaml.safe_load((cfg / "camera_info_dcxw100.yaml").read_text())
        if (model == template or (model["image_width"], model["image_height"]) != (1280, 720)
                or model["camera_name"] != "dcxw100_overhead"):
            raise ValueError("Expected measured DCXW100 1280x720 intrinsics, not the template")
        for key, length in (("camera_matrix", 9), ("projection_matrix", 12),
                            ("rectification_matrix", 9), ("distortion_coefficients", 5)):
            values = model[key]["data"]
            if len(values) != length or not all(map(math.isfinite, values)):
                raise ValueError(f"Invalid {key}")
        if min(model["camera_matrix"]["data"][i] for i in (0, 4)) <= 0:
            raise ValueError("Invalid focal lengths")
        cam = yaml.safe_load((cfg / "usb_cam_dcxw100.yaml").read_text())["/**"]["ros__parameters"]
        cam.update(video_device=Arg("video_device").perform(context), camera_info_url=path.as_uri())
        if Arg("backend").perform(context) == "usb_cam":
            nodes.append(Node(package="usb_cam", executable="usb_cam_node_exe", name="overhead_usb_cam",
                              namespace="overhead", output="screen", parameters=[cam]))
        else:
            nodes.append(Node(package="gt_vision", executable="mjpg_mono", namespace="overhead",
                              output="screen", parameters=[{"video_device": cam["video_device"],
                                                            "calibration": str(path)}]))
    detector = yaml.safe_load((cfg / "apriltag_36h11.yaml").read_text())["/**"]["ros__parameters"]
    detector["size"] = size
    detector["tag"]["sizes"] = [size]
    return nodes + [
        Node(package="image_proc", executable="rectify_node", namespace="overhead",
             name="rectify", output="screen", remappings=[("image", "image_raw")]),
        Node(package="apriltag_ros", executable="apriltag_node", namespace="overhead",
             name="overhead_apriltag", output="screen", parameters=[detector]),
        Node(package="gt_vision", executable="gt_velocity_node", name="gt_velocity_node",
             output="screen", parameters=[str(cfg / "gt_velocity.yaml"),
             {k: float(Arg(k).perform(context)) for k in ("tag_x_m", "tag_y_m", "tag_yaw_offset_rad")}]),
    ]


def generate_launch_description():
    cfg = Path(get_package_share_directory("gt_vision")) / "config"
    mount = yaml.safe_load((cfg / "gt_velocity.yaml").read_text())["gt_velocity_node"]["ros__parameters"]
    defaults = dict(video_device="/dev/video0", enable_camera="true", tag_size_m="0.100",
                    tag_x_m=str(mount["tag_x_m"]), tag_y_m=str(mount["tag_y_m"]),
                    tag_yaw_offset_rad=str(mount["tag_yaw_offset_rad"]),
                    calibration=str(Path.home() / ".ros/camera_info/dcxw100_overhead.yaml"))
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()]
                             + [DeclareLaunchArgument("backend", default_value="mono", choices=["mono","usb_cam"]),
                                OpaqueFunction(function=pipeline)])
