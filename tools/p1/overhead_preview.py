"""Local 69 mm overhead preview. No base publishers. Press Q or Esc to exit."""
import argparse
import fcntl
import os
from pathlib import Path
import signal
import subprocess
import time
import cv2 as cv
import numpy as np
import rclpy
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from color_view import ColorView
from apriltag_msgs.msg import AprilTagDetectionArray
from tf2_msgs.msg import TFMessage
from rclpy.qos import qos_profile_sensor_data

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--centered-120', action='store_true',
                    help='Use only with a 120 mm black square over the chassis center, +X forward.')
centered = parser.parse_args().centered_120
size_mm = 120 if centered else 69
mount_args = ['tag_x_m:=0.0', 'tag_y_m:=0.0', 'tag_yaw_offset_rad:=0.0'] if centered else []
title = f"DCXW100 | {size_mm} mm AprilTag - ID 0 | Color preview"
cv.setNumThreads(1)
lock = (Path.home()/'.ros'/'p1_overhead.lock').open('a')
try:
    fcntl.flock(lock,fcntl.LOCK_EX | fcntl.LOCK_NB)
except BlockingIOError:
    print('Preview already running. Press Q in the DCXW100 window before changing tag size.')
    if centered:
        raise SystemExit(2)
    raise SystemExit(0)

rclpy.init()
n = rclpy.create_node('p1_overhead_preview')
view = ColorView()
color_topic = '/overhead/color/image_raw/compressed'
for ty, topic, callback in [
    (CompressedImage, color_topic, view.color),
    (CameraInfo, '/overhead/camera_info', view.camera_info),
    (AprilTagDetectionArray, '/overhead/detections', view.detections),
    (TFMessage, '/tf', view.tf),
]:
    n.create_subscription(ty, topic, callback, qos_profile_sensor_data)

proc = None
try:
    until=time.monotonic()+1.3
    while time.monotonic()<until and not view.frames:
        rclpy.spin_once(n,timeout_sec=.05)
    mono = False
    if not (view.frames or n.count_publishers(color_topic) or
            n.count_publishers('/overhead/image_raw') or n.count_publishers('/overhead/image_rect')):
        proc=subprocess.Popen(['ros2','launch','gt_vision','gt_overhead.launch.py',
                               'video_device:=windows',f'tag_size_m:={size_mm/1000:.3f}',
                               *mount_args],start_new_session=True)
    else:
        if centered:
            raise RuntimeError('Close the existing overhead launch before switching to 120 mm.')
        print('Using existing camera stream. Closing preview leaves that camera running.')
        if not view.frames and not n.count_publishers(color_topic):
            mono = True
            print('Existing stream is mono only. Restart with overhead.sh for color.')
            n.create_subscription(Image, '/overhead/image_rect', view.color, qos_profile_sensor_data)
    cv.namedWindow(title,cv.WINDOW_NORMAL)
    cv.resizeWindow(title,1088,612)
    start=time.monotonic()
    render=log=0.
    while rclpy.ok():
        rclpy.spin_once(n,timeout_sec=.025)
        now=time.monotonic()
        if now-render<.065:
            continue
        render=now
        if proc and proc.poll() is not None:
            raise RuntimeError('Vision launch exited. Check the camera and the log above.')
        frame,tag,z=view.select(now)
        if frame is None:
            b=np.zeros((720,1280,3),np.uint8)
            status='Waiting for USB Camera...'
            if now-start>16 and view.maps is None:
                raise RuntimeError('Camera calibration missing. Check /overhead/camera_info.')
            if now-(view.frames[-1][0] if view.frames else start)>16:
                raise RuntimeError('No live video. Check USB Camera and close other apps using it.')
        else:
            if mono:
                gray=np.frombuffer(frame.data,dtype=np.uint8).reshape(frame.height,frame.step)[:,:frame.width]
                b=cv.cvtColor(gray,cv.COLOR_GRAY2BGR)
            else:
                b=view.decode(frame)
            status='No ID 0 in view'
            if tag:
                pts=np.float32([[p.x,p.y] for p in tag.corners])
                length=np.linalg.norm(pts-np.roll(pts,1,0),axis=1).mean()
                cv.polylines(b,[pts.round().astype(np.int32)],True,(0,255,0),2)
                depth=f'Z ~ {z:.2f} m' if z is not None else 'Z pending'
                status=f'ID 0   {depth}   {length:.1f} px   center {tag.centre.x:.0f} {tag.centre.y:.0f}'
            cv.drawMarker(b,(640,360),(255,195,40),cv.MARKER_CROSS,20,1)
        cv.rectangle(b,(0,0),(1280,43),(25,25,25),-1)
        cv.putText(b,status,(16,30),cv.FONT_HERSHEY_SIMPLEX,.84,(0,255,0) if tag and frame else (0,180,255),2)
        cv.putText(b,('MONO' if mono else 'COLOR')+'    Q / Esc   close',(900,29),cv.FONT_HERSHEY_SIMPLEX,.75,(232,232,232),1)
        if now-log>10:
            print(status)
            log=now
        cv.imshow(title,b)
        if cv.waitKey(1)&255 in (27,ord('q'),ord('Q')) or cv.getWindowProperty(title,cv.WND_PROP_VISIBLE)==0:
            break
except KeyboardInterrupt:
    pass
finally:
    cv.destroyAllWindows()
    if proc and proc.poll() is None:
        proc.send_signal(signal.SIGINT)
        try:
            proc.wait(timeout=8)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid,signal.SIGTERM)
            proc.wait(timeout=6)
    n.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
