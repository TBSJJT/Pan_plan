"""Isolated ROS launch integration smoke test using a new PTY, never a hardware port."""
import os
import pty
import signal
import struct
import subprocess
import time
import tty

import rclpy
from std_srvs.srv import SetBool
from delivery_base.protocol import crc16_modbus


def main():
    os.environ.update(ROS_LOCALHOST_ONLY="1", ROS_DOMAIN_ID="171")
    os.environ.setdefault("RMW_IMPLEMENTATION", "rmw_cyclonedds_cpp")
    master, slave = pty.openpty()
    tty.setraw(slave)
    os.set_blocking(master, False)
    rclpy.init(args=[])
    probe = rclpy.create_node("p0_probe")
    client = probe.create_client(SetBool, "/asmc/enable")
    proc = subprocess.Popen(["ros2", "launch", "asmc_controller", "antislip_closed_loop.launch.py",
                             "serial_port:=" + os.ttyname(slave)], start_new_session=True)
    start = time.monotonic()
    rx = bytearray()
    seq = 0

    def pump(seconds, send=True):
        nonlocal seq
        until = time.monotonic() + seconds
        tx = []
        next_frame = time.monotonic()
        while time.monotonic() < until:
            assert proc.poll() is None
            if send and time.monotonic() >= next_frame:
                seq += 1
                payload = struct.pack("<BBBBHI4i4h3h3hhHH", 170, 85, 1, 48, seq,
                                      int(1000*(time.monotonic()-start)), *([0]*10), 4096,
                                      0, 0, 0, 0, 12000, 5)
                os.write(master, payload + struct.pack("<H", crc16_modbus(payload)))
                next_frame += .01
            rclpy.spin_once(probe, timeout_sec=.002)
            try:
                rx.extend(os.read(master, 10000))
            except BlockingIOError:
                continue
            while len(rx) >= 12:
                frame = bytes(rx[:12])
                del rx[:12]
                assert frame[:2] == b"\xaa\x55" and crc16_modbus(frame[:10]) == int.from_bytes(frame[10:], "little")
                tx.append((time.monotonic(), *struct.unpack_from("<hh", frame, 6)))
        return tx

    try:
        assert client.wait_for_service(timeout_sec=12)
        initial = pump(1.)
        assert initial and not any(l or r for _, l, r in initial)
        future = client.call_async(SetBool.Request(data=True))
        moving = []
        for _ in range(20):
            moving.extend(pump(.15))
            if future.done():
                moving.extend(pump(.2))
                break
        assert future.done() and future.result().success, future.result()
        assert any(l and r for _, l, r in moving)
        loss = time.monotonic()
        stopped = pump(.55, False)
        assert stopped and not any(l or r for t, l, r in stopped if t-loss > .20)
        first = next(t-loss for t,l,r in stopped if not l and not r)
        assert first < .20
        restored = pump(.55)
        assert restored and not any(l or r for _,l,r in restored)
        print(f"PASS: default stop, explicit arm, telemetry loss to zero {first*1000:.1f} ms, recovery locked")
    finally:
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
            try:
                proc.wait(timeout=6)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGKILL)
                proc.wait()
        probe.destroy_node()
        rclpy.shutdown()
        os.close(master)
        os.close(slave)


if __name__ == "__main__":
    main()
