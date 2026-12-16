"""Read MJPG with V4L2, send mono8 frames and matching intrinsics to image_proc."""
from array import array
from pathlib import Path
import cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from rclpy.qos import QoSProfile, ReliabilityPolicy
import yaml


def make_info(cal):
    c = CameraInfo(width=cal["image_width"], height=cal["image_height"],
                   distortion_model=cal["distortion_model"])
    c.header.frame_id = "overhead_camera_optical_frame"
    for attr, key in zip("kdrp", ("camera_matrix", "distortion_coefficients",
                                 "rectification_matrix", "projection_matrix")):
        setattr(c, attr, [float(v) for v in cal[key]["data"]])
    return c


def mono_image(bgr, header):
    gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
    if gray.shape != (720, 1280):
        raise RuntimeError("Unexpected DCXW100 resolution")
    return Image(header=header, width=1280, height=720, encoding="mono8",
                 step=1280, data=array("B", gray.tobytes()))


def main():
    rclpy.init()
    node = Node("mjpg_mono")
    dev = node.declare_parameter("video_device", "/dev/video0").value
    cal = Path(node.declare_parameter("calibration", "").value)
    info = make_info(yaml.safe_load(cal.read_text()))
    cam = None
    try:
        if dev == "windows":
            from gt_vision.windows_mjpg import WindowsMJPG
            cam = WindowsMJPG()
        else:
            cam = cv2.VideoCapture(dev,cv2.CAP_V4L2)
            if not cam.isOpened():
                raise RuntimeError(f"Cannot open {dev}")
            for k,v in [(cv2.CAP_PROP_FOURCC,cv2.VideoWriter_fourcc(*"MJPG")),
                        (cv2.CAP_PROP_FRAME_WIDTH,1280),(cv2.CAP_PROP_FRAME_HEIGHT,720),
                        (cv2.CAP_PROP_FPS,30),(cv2.CAP_PROP_BUFFERSIZE,1)]:
                cam.set(k,v)
            if int(cam.get(cv2.CAP_PROP_FOURCC)).to_bytes(4,"little") != b"MJPG" or abs(cam.get(cv2.CAP_PROP_FPS)-30)>.5:
                raise RuntimeError("Expected MJPG at 30 fps")
        images = node.create_publisher(Image,"image_raw",3)
        infos = node.create_publisher(CameraInfo,"camera_info",3)
        # Forward the original DirectShow JPEG only when a viewer/recorder needs it.
        color = node.create_publisher(
            CompressedImage, "color/image_raw/compressed",
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        ) if dev == "windows" else None
        cv2.setNumThreads(1)
        while rclpy.ok():
            if not cam.grab():
                raise RuntimeError("Camera stream lost")
            info.header.stamp = node.get_clock().now().to_msg()
            ok, frame = cam.retrieve()
            if not ok:
                raise RuntimeError("MJPG decode failed")
            msg = mono_image(frame, info.header)
            if rclpy.ok():
                infos.publish(info)
                images.publish(msg)
                if color is not None and color.get_subscription_count():
                    color.publish(CompressedImage(header=info.header,
                                  format="bgr8; jpeg compressed bgr8",
                                  data=array("B", cam.jpeg)))
                rclpy.spin_once(node,timeout_sec=0.)
    except KeyboardInterrupt:
        pass
    finally:
        if cam is not None:
            cam.release()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
