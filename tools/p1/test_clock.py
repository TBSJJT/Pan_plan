"""Synthetic bench tests with a storage-order timestamp discontinuity."""
import subprocess,sys,json
from pathlib import Path
import rosbag2_py as bag
from rclpy.serialization import serialize_message
from sensor_msgs.msg import CameraInfo
from geometry_msgs.msg import PoseStamped,TwistStamped
from clock_audit import audit
import pytest

@pytest.mark.parametrize("rollback,distance,rc",[(False,1.005,0),(False,.98,2),(True,1.,2)])
def test_one_m(tmp_path,rollback,distance,rc):
    path=str(tmp_path/"gt")
    writer=bag.SequentialWriter()
    writer.open(bag.StorageOptions(uri=path,storage_id="sqlite3"),bag.ConverterOptions("cdr","cdr"))
    streams={"/overhead/camera_info":CameraInfo,"/gt/pose":PoseStamped,"/gt/twist":TwistStamped}
    for name,t in streams.items():
        writer.create_topic(bag.TopicMetadata(name=name,type=t.__module__.split(".")[0]+"/msg/"+t.__name__,serialization_format="cdr"))
    for j in range(121):
        tm=10**10+j*33333333
        for name,t in streams.items():
            stamp=tm
            if rollback and j>=60 and t==CameraInfo:
                stamp-=1700000000
            m=t()
            m.header.stamp.sec,m.header.stamp.nanosec=divmod(stamp,10**9)
            if t==PoseStamped:
                m.pose.position.y=distance*min(1,max(0,(j-30)/60))
            writer.write(name,serialize_message(m),stamp)
    del writer
    assert audit(path)["header_backsteps"]==int(rollback)
    target=tmp_path/"qc.json"
    res=subprocess.run([sys.executable,str(Path(__file__).with_name("quality.py")),"--gt",path,"--distance-m","1","--out",str(target)])
    assert res.returncode==rc
    assert json.loads(target.read_text())["distance_error_mm"]==pytest.approx((distance-1)*1000)

