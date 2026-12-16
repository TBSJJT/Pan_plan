"""Opt-in WSL2 input. Keep only the newest JPEG from a Windows DirectShow camera."""
from pathlib import Path
from queue import Empty, Full, Queue
from threading import Thread
import os
import subprocess

import cv2
import numpy as np


class WindowsMJPG:
    def __init__(self):
        default = "/mnt/c/Users/27995/AppData/Local/PanPlan/camera/ffmpeg.exe"
        ffmpeg = Path(os.environ.get("P1_WINDOWS_FFMPEG", default))
        if not ffmpeg.is_file():
            raise FileNotFoundError("Set P1_WINDOWS_FFMPEG to the Windows ffmpeg.exe path under /mnt/c")
        device = os.environ.get("P1_DSHOW_CAMERA", "USB Camera")
        self.latest = Queue(1)
        self.jpeg = None
        self.proc = subprocess.Popen([
            str(ffmpeg), "-hide_banner", "-loglevel", "error", "-stdin", "-f", "dshow",
            "-video_size", "1280x720", "-framerate", "30", "-vcodec", "mjpeg",
            "-i", "video=" + device, "-an", "-c:v", "copy", "-f", "mjpeg", "pipe:1"
        ], stdin=subprocess.PIPE, stdout=subprocess.PIPE, cwd=str(ffmpeg.parent))
        self.worker = Thread(target=self._receive, daemon=True)
        self.worker.start()

    def _receive(self):
        buf = bytearray()
        try:
            while block := self.proc.stdout.read1(65536):
                buf.extend(block)
                while (end := buf.find(b"\xff\xd9")) >= 0:
                    start = buf.find(b"\xff\xd8", 0, end)
                    if start >= 0:
                        self._offer(bytes(buf[start:end+2]))
                    del buf[:end+2]
                if len(buf) > 8*1024*1024:
                    break
        finally:
            self._offer(None)

    def _offer(self, frame):
        try:
            self.latest.put_nowait(frame)
        except Full:
            try:
                self.latest.get_nowait()
            except Empty:
                pass
            self.latest.put_nowait(frame)

    def grab(self):
        try:
            self.jpeg = self.latest.get(timeout=6)
        except Empty:
            self.jpeg = None
        if self.jpeg is None:
            self.release()
            return False
        return True

    def retrieve(self):
        frame = cv2.imdecode(np.frombuffer(self.jpeg, np.uint8), cv2.IMREAD_COLOR)
        ok = frame is not None and frame.shape == (720,1280,3)
        if not ok:
            self.release()
        return ok, frame

    def read(self):
        return self.retrieve() if self.grab() else (False, None)

    def release(self):
        if self.proc.poll() is None:
            try:
                self.proc.stdin.write(b"q\n")
                self.proc.stdin.flush()
            except (BrokenPipeError, OSError):
                pass
            try:
                self.proc.wait(timeout=3)
            except subprocess.TimeoutExpired:
                self.proc.terminate()
                self.proc.wait(timeout=3)
        self.worker.join(timeout=2)
        self.proc.stdout.close()
        self.proc.stdin.close()


def check():
    import time
    cam = WindowsMJPG()
    times = []
    try:
        for i in range(330):
            ok, frame = cam.read()
            if not ok:
                raise RuntimeError("No 1280x720 MJPG image from Windows USB Camera")
            if i >= 30:
                times.append(time.monotonic())
    finally:
        cam.release()
    gaps = np.diff(times) * 1000
    fps = 1000 / gaps.mean()
    print(f"WSL2 decoded 1280x720, 300 frames, {fps:.2f} fps, "
          f"p95 gap {np.percentile(gaps,95):.2f} ms, max {gaps.max():.2f} ms")
    if fps < 27 or gaps.max() > 150:
        raise SystemExit("Check USB throughput, exposure and CPU load")


if __name__ == "__main__":
    check()
