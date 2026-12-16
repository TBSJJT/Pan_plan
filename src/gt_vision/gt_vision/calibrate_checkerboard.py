#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
DCXW100 1280x720 MJPG 棋盘格相机内参标定工具（生成标准 ROS2 camera_info YAML）。
用法示例：
  ros2 run gt_vision calibrate_checkerboard --device 0 --cols 9 --rows 6 --square 0.025       --out ~/projects/Pan_plan/src/gt_vision/config/camera_info_dcxw100.yaml
"""

import argparse
from pathlib import Path
import sys

import cv2
import numpy as np
import yaml


def main() -> None:
    parser = argparse.ArgumentParser(description="Calibrate DCXW100 camera and write ROS2 YAML.")
    parser.add_argument("--device", default="0", help="V4L2 index (default 0) or windows for WSL DirectShow")
    parser.add_argument("--cols", type=int, default=9, help="Inner checkerboard corners horizontally")
    parser.add_argument("--rows", type=int, default=6, help="Inner checkerboard corners vertically")
    parser.add_argument("--square", type=float, default=0.025, help="Checkerboard square size in meters")
    parser.add_argument("--samples", type=int, default=20, help="Target valid calibration frames")
    parser.add_argument("--out", type=str, default="camera_info_dcxw100.yaml", help="Output YAML path")
    args = parser.parse_args()

    if min(args.rows, args.cols) < 3 or args.samples < 8 or not np.isfinite(args.square) or args.square <= 0:
        parser.error("Invalid checkerboard size or sample count")
    if str(args.device) == "windows":
        from gt_vision.windows_mjpg import WindowsMJPG
        cap = WindowsMJPG()
    else:
        if not str(args.device).isdecimal():
            parser.error("--device must be a video index or windows")
        cap = cv2.VideoCapture(int(args.device), cv2.CAP_V4L2)
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
        cap.set(cv2.CAP_PROP_FPS, 30)

        if not cap.isOpened():
            print(f"ERROR: Cannot open /dev/video{args.device}", file=sys.stderr)
            sys.exit(1)

        fmt = int(cap.get(cv2.CAP_PROP_FOURCC)).to_bytes(4, "little")
        if fmt != b"MJPG" or abs(cap.get(cv2.CAP_PROP_FPS)-30) > 0.5:
            cap.release()
            sys.exit("Expected MJPG at 30 fps. Check v4l2-ctl.")
    pattern = (args.cols, args.rows)
    objp = np.zeros((args.cols * args.rows, 3), np.float32)
    objp[:, :2] = np.mgrid[0 : args.cols, 0 : args.rows].T.reshape(-1, 2) * args.square

    objpoints, imgpoints = [], []
    print("Press SPACE to capture a detected checkerboard frame, 'q' to finish early.")

    try:
        while len(objpoints) < args.samples:
            ok, frame = cap.read()
            if not ok or frame.shape[:2] != (720, 1280):
                sys.exit("No 1280x720 frame received")
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            found, corners = cv2.findChessboardCorners(gray, pattern, None)
            vis = frame.copy()
            if found:
                corners_sub = cv2.cornerSubPix(
                    gray,
                    corners,
                    (11, 11),
                    (-1, -1),
                    (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001),
                )
                cv2.drawChessboardCorners(vis, pattern, corners_sub, found)
            cv2.putText(
                vis,
                f"Captured: {len(objpoints)}/{args.samples} (SPACE=capture, q=calibrate)",
                (20, 40),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.8,
                (0, 255, 0) if found else (0, 0, 255),
                2,
            )
            cv2.imshow("DCXW100 Calibration", vis)
            key = cv2.waitKey(15) & 0xFF
            if key == ord(" ") and found:
                objpoints.append(objp)
                imgpoints.append(corners_sub)
                print(f"Captured frame {len(objpoints)}/{args.samples}")
            elif key == ord("q"):
                break
    finally:
        cap.release()
        cv2.destroyAllWindows()

    if len(objpoints) < 8:
        print("Need at least 8 frames to calibrate.", file=sys.stderr)
        sys.exit(1)

    rms, mtx, dist, _, _ = cv2.calibrateCamera(objpoints, imgpoints, gray.shape[::-1], None, None)
    if not np.isfinite(rms) or not np.isfinite(mtx).all() or not np.isfinite(dist).all():
        sys.exit("Invalid calibration result")
    print(f"Calibration RMS reprojection error: {rms:.4f} px")

    proj = np.zeros((3, 4), dtype=float)
    proj[:3, :3] = mtx
    calib = {
        "image_width": int(gray.shape[1]),
        "image_height": int(gray.shape[0]),
        "camera_name": "dcxw100_overhead",
        "camera_matrix": {"rows": 3, "cols": 3, "data": mtx.ravel().tolist()},
        "distortion_model": "plumb_bob",
        "distortion_coefficients": {"rows": 1, "cols": 5, "data": dist.ravel()[:5].tolist()},
        "rectification_matrix": {"rows": 3, "cols": 3, "data": np.eye(3).ravel().tolist()},
        "projection_matrix": {"rows": 3, "cols": 4, "data": proj.ravel().tolist()},
    }
    out_path = Path(args.out).expanduser()
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(yaml.safe_dump(calib, sort_keys=False), encoding="utf-8")
    out_path.with_suffix(".quality.yaml").write_text(yaml.safe_dump({
        "rms_px": float(rms), "views": len(imgpoints), "square_m": args.square,
        "inner_corners": list(pattern), "format": "MJPG", "fps_requested": 30}))
    print(f"Saved ROS2 camera_info YAML to: {out_path}")


if __name__ == "__main__":
    main()
