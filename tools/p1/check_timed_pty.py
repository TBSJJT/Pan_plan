"""Offline Humble -> bridge -> virtual serial. No physical port or car ROS domain."""
import os
import pty
from pathlib import Path
import signal
import struct
import subprocess
import sys
import time
import tty

os.environ.update(ROS_DOMAIN_ID="187", ROS_LOCALHOST_ONLY="1", RMW_IMPLEMENTATION="rmw_cyclonedds_cpp")
from delivery_base.protocol import crc16_modbus

tool = Path(__file__).with_name("timed_twist.py")
master, slave = pty.openpty()
tty.setraw(slave)
os.set_blocking(master, False)
port = os.ttyname(slave)
assert port.startswith('/dev/pts/')
bridge = subprocess.Popen(["ros2","run","delivery_base","stm32_bridge","--ros-args","-p","port:="+port,
                           "-p","status_period:=60.0"], start_new_session=True)
seq = 0
rx = bytearray()
start = time.monotonic()
def pump(dt, feedback):
    global seq
    end = time.monotonic()+dt
    tx = []
    due = time.monotonic()
    while time.monotonic() < end:
        assert bridge.poll() is None
        now = time.monotonic()
        if feedback and now >= due:
            seq += 1
            payload = struct.pack("<BBBBHI4i4h3h3hhHH",170,85,1,48,seq,int((now-start)*1000),
                                  *([0]*10),4096,0,0,0,0,12000,5)
            os.write(master,payload+struct.pack("<H",crc16_modbus(payload)))
            due += .01
        try:
            rx.extend(os.read(master,4096))
        except BlockingIOError:
            time.sleep(.001)
        while len(rx)>=12:
            frame=bytes(rx[:12])
            del rx[:12]
            assert frame[:2]==b"\xaa\x55" and crc16_modbus(frame[:10])==int.from_bytes(frame[10:],"little")
            tx.append((now,frame[2],*struct.unpack_from("<hh",frame,6)))
    return tx

def check(v,w,mode):
    proc=subprocess.Popen([sys.executable,str(tool),"--vx",str(v),"--wz",str(w),"--duration","1.2",
                           "--ramp",".25","--execute"],stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True)
    begin=time.monotonic()
    rows=[]
    send=True
    cut=None
    try:
        while proc.poll() is None and time.monotonic()-begin<8:
            rows.extend(pump(.03,send))
            if not cut and mode!="normal" and any(x or y for t,k,x,y in rows):
                cut=time.monotonic()
                if mode=="interrupt":
                    proc.send_signal(signal.SIGINT)
                else:
                    send=False
        assert proc.poll() is not None
        out=proc.stdout.read()
        print(out.strip(),flush=True)
        rows.extend(pump(.10,True))
        moving=[r for r in rows if r[2:]!=(0,0)]
        assert moving and all(k==16 for _,k,_,_ in moving)
        assert all(x==y==0 for t,k,x,y in rows[-5:])
        if mode=="normal":
            assert proc.returncode==0
            assert any((x,y)==(round(v*1000),round(w*1000)) for t,k,x,y in moving)
            assert 1.05 < moving[-1][0]-moving[0][0] < 1.30
        else:
            assert proc.returncode!=0 and "ABORT:" in out and moving[-1][0]-cut < .26
            assert ("operator interrupt" if mode=="interrupt" else "missing/stale") in out
        print("PASS",mode,v,w,len(moving),"nonzero frames; zero tail",flush=True)
    finally:
        if proc.poll() is None:
            proc.kill()
            proc.wait()
try:
    pump(1.7,True)
    check(.15,0,"normal")
    check(.15,.333,"normal")
    check(-.12,-.4,"normal")
    check(.12,.4,"drop")
    check(.15,0,"interrupt")
finally:
    if bridge.poll() is None:
        os.killpg(bridge.pid,signal.SIGINT)
        bridge.wait(timeout=6)
    os.close(master)
    os.close(slave)
