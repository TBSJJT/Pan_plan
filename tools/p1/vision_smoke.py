"""Inject tag36h11 ID=0 through the real rectifier, detector and TF pipeline."""
import os
from gt_vision.mjpg_mono import mono_image
import signal
import subprocess
import time
import numpy as np
import rclpy
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PoseStamped, TwistStamped


# libapriltag 3.4.5 apriltag_to_image(tag36h11_create(), 0), black=1.
TAG = ("0000000000","0111111110","0100101010","0110001010","0110011110",
       "0101011110","0110100110","0111101110","0111111110","0000000000")


def main():
    os.environ.update(ROS_DOMAIN_ID="126", ROS_LOCALHOST_ONLY="1")
    from pathlib import Path
    os.environ.setdefault("CYCLONEDDS_URI",Path(__file__).resolve().with_name("cyclone.xml").as_uri())
    os.environ.setdefault("RMW_IMPLEMENTATION", "rmw_cyclonedds_cpp")
    import cv2
    cv2.setNumThreads(1)
    rclpy.init(args=[])
    n = rclpy.create_node("p1_test")
    pub = n.create_publisher(Image, "/overhead/image_raw", 5)
    info = n.create_publisher(CameraInfo, "/overhead/camera_info", 5)
    pose, twist = [], []
    n.create_subscription(PoseStamped, "/gt/pose", pose.append, 10)
    n.create_subscription(TwistStamped, "/gt/twist", twist.append, 10)
    c = CameraInfo(width=1280, height=720, distortion_model="plumb_bob")
    c.k = [800.,0.,640.,0.,800.,360.,0.,0.,1.]
    c.p = [800.,0.,640.,0.,0.,800.,360.,0.,0.,0.,1.,0.]
    c.r = [1.,0.,0.,0.,1.,0.,0.,0.,1.]
    c.d = [-.025,.001,0.,0.,0.]
    c.header.frame_id = "overhead_camera_optical_frame"
    tag = np.kron([[255 if v == "0" else 0 for v in row] for row in TAG],np.ones((5,5),dtype=np.uint8))
    proc = subprocess.Popen(["ros2","launch","gt_vision","gt_overhead.launch.py","enable_camera:=false"],
                            start_new_session=True)
    try:
        start = time.monotonic()
        stamp0 = None
        while time.monotonic() - start < 10:
            if proc.poll() is not None:
                raise RuntimeError("launch exited")
            if pose and stamp0 is None:
                stamp0 = time.monotonic()
            elapsed = time.monotonic() - stamp0 if stamp0 else 0
            shift = min(80, int(40*elapsed))
            next_frame = time.monotonic() + 1/30
            frame = np.full((720,1280,3),255,np.uint8)
            frame[335:385,615+shift:665+shift] = tag[:,:,None]
            c.header.stamp = n.get_clock().now().to_msg()
            msg = mono_image(frame, c.header)
            info.publish(c)
            pub.publish(msg)
            until = next_frame
            for _ in range(10):
                rclpy.spin_once(n,timeout_sec=0.0)
            time.sleep(max(0.,until-time.monotonic()))
            if elapsed > 2.5:
                break
        print("poses, twists:",len(pose),len(twist))
        if len(pose)>1:
            t = [m.header.stamp.sec + 1e-9*m.header.stamp.nanosec for m in pose]
            print("mean GT Hz, max gap ms:",(len(t)-1)/(t[-1]-t[0]),1000*max(np.diff(t)))
        assert len(pose)>20 and len(twist)>20
        assert (len(t)-1)/(t[-1]-t[0]) >= 25 and max(np.diff(t)) <= 0.15
        x,y = pose[-1].pose.position.x, pose[-1].pose.position.y
        v = np.median([m.twist.linear.x for m in twist[len(twist)//4:len(twist)*2//3]])
        print("dx,dy,median vx:",x,y,v)
        assert abs(x-.2)<.015 and abs(y)<.01 and abs(v-.10)<.025
    finally:
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
            proc.wait(timeout=10)
        n.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
