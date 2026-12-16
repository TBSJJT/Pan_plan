#!/usr/bin/env bash
set -eo pipefail
dev=${1:-/dev/video0}
for pkg in usb_cam apriltag_ros image_proc gt_vision; do ros2 pkg prefix "$pkg"; done
[[ -c "$dev" ]] || { echo "No camera at $dev. Attach USB device to WSL." >&2; exit 2; }
[[ -r "$dev" && -w "$dev" ]] || { echo "Check Linux video group permissions" >&2; exit 2; }
if command -v v4l2-ctl >/dev/null; then
  v4l2-ctl -d "$dev" --list-formats-ext --list-ctrls
fi
/usr/bin/python3 - "$dev" <<'PY'
import cv2, sys, time
cam=cv2.VideoCapture(sys.argv[1],cv2.CAP_V4L2)
if not cam.isOpened():
    sys.exit("Cannot open device")
for key,value in [(6,cv2.VideoWriter_fourcc(*"MJPG")),(3,1280),(4,720),(5,30)]:
    cam.set(key,value)
fmt=int(cam.get(6)).to_bytes(4,"little")
print("Negotiated",fmt,cam.get(3),cam.get(4),cam.get(5))
if fmt!=b"MJPG" or abs(cam.get(5)-30)>.5:
    sys.exit("Unexpected negotiated mode")
for i in range(160):
    if i==10: start=time.monotonic()
    ok,frame=cam.read()
    if not ok or frame.shape[:2]!=(720,1280):
        sys.exit("Missing frame or invalid resolution")
fps=150/(time.monotonic()-start)
cam.release()
print(f"Delivered {fps:.2f} fps")
if fps < 27: sys.exit("Investigate capture rate before trials")
PY
