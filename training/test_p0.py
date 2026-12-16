"""Deterministic regression cases. No hardware, network or fitted performance claims."""
from pathlib import Path
from types import SimpleNamespace
import math

import numpy as np
import pytest
import torch
from extract_bag_to_csv import compute_ground_truth_slip, estimate_time_offset_xcorr
from delivery_base.slip import bounded_gain, slip_gain, wheel_command, wheel_label
from eval_closed_loop_bag import evaluate, LAT, REF
from models import slip_weighted_loss
from train_and_export import make_windows
from slip_estimator.inference import OnnxSlipEngine


@pytest.mark.parametrize("w,g", [(.3,.2), (.2,.3), (-.3,-.2), (-.2,-.3), (.3,0), (-.3,0)])
def test_roundtrip(w,g):
    s, valid = wheel_label(w,g)
    assert valid
    assert w * slip_gain(s) == pytest.approx(g)
    if g:
        assert wheel_command(g,w,bounded_gain(w,s)) == pytest.approx(w)
    assert abs(wheel_command(.2, .2, bounded_gain(.2, 1.))) <= .8


def test_invalid_and_spin():
    assert not wheel_label(0., .3)[1]
    assert not wheel_label(-.2, .3)[1]
    assert wheel_command(-.2, .2, .25) == -.2
    a = np.array
    sr, sl, beta, mask = compute_ground_truth_slip(
        a([.3, .2, -.3]), a([.0, -.2, -.3]), a([0.,0.,-.25]),
        a([0.,0.,.05]), a([0.,1.,0.]), .133)
    assert mask.tolist() == [[True,False,False],[True,True,False],[True,True,True]]
    assert sr[0] == 1.0 and sl[1] == pytest.approx(sr[1])
    assert -.25 * math.tan(beta[2]) == pytest.approx(.05)


def test_mirror_and_mask():
    ep = dict(u_narx=np.zeros((128,4)), x_gru=np.zeros((128,10)), y=np.zeros((128,3)),
              mask=np.tile([1,0,0],(128,1)))
    _, _, masks = make_windows([ep], "u_narx", 0, 1)
    assert masks[1,0].tolist() == [0,1,0]
    pred = torch.tensor([[[1., 9., 8.]]])
    loss = slip_weighted_loss(pred, torch.zeros_like(pred), torch.tensor([[[1.,0.,0.]]]))
    assert loss.item() == 1


def test_placeholder_blocked():
    d = Path(__file__).resolve().parents[1] / "src/slip_estimator/models"
    with pytest.raises(ValueError, match="Placeholder"):
        OnnxSlipEngine("narx", d/"narx_baseline.onnx", d/"scaler.json", require_real=True)


def test_xcorr():
    t = np.arange(0., 10., .01)
    x = np.exp(-((t-4.)/.1)**2) - np.exp(-((t-6.)/.1)**2)
    assert estimate_time_offset_xcorr(t,x,t+.08,x) == pytest.approx(.08)
    with pytest.raises(ValueError):
        estimate_time_offset_xcorr(t,x,t,x*0.)


def pose(x, y=0., yaw=0.):
    q = SimpleNamespace(x=0.,y=0.,z=math.sin(yaw/2),w=math.cos(yaw/2))
    return SimpleNamespace(pose=SimpleNamespace(position=SimpleNamespace(x=x,y=y), orientation=q))


def test_metrics():
    t = np.linspace(0.,1.,51)
    d = {REF:[(u,pose(u)) for u in t],
         "gt":[(u+.5,pose(2.,-3.+.8*u,math.pi/2)) for u in t],
         "/odom":[(u,pose(.9*u)) for u in t], "/odom/raw":[(u,pose(u)) for u in t],
         LAT:[(.1,SimpleNamespace(data=.02))]}
    r,_ = evaluate(d,"gt",.5)
    assert r["iae_m_s"] == pytest.approx(.1)
    assert r["max_m"] == pytest.approx(.2)
    assert r["odom_rmse_reduction_pct"] == pytest.approx(50.)
    assert r["latency_ms"]["p95"] == .02
    del d["gt"][12:35]
    with pytest.raises(ValueError):
        evaluate(d,"gt",.5)


def test_real_bag_io(tmp_path, monkeypatch):
    import json
    import sys
    import rosbag2_py as bag
    from rclpy.serialization import serialize_message
    from geometry_msgs.msg import PoseStamped, TwistStamped
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import JointState, Imu
    from std_msgs.msg import Float32
    from extract_bag_to_csv import extract_and_save
    from eval_closed_loop_bag import main
    from train_and_export import load_csv_episodes

    topics = {REF:PoseStamped, "/gt/pose":PoseStamped, "/gt/twist":TwistStamped,
              "/odom":Odometry, "/odom/raw":Odometry, LAT:Float32,
              "/wheel_states":JointState, "/imu/data_raw":Imu}
    path = str(tmp_path/"bag")
    writer = bag.SequentialWriter()
    writer.open(bag.StorageOptions(uri=path,storage_id="sqlite3"),bag.ConverterOptions("cdr","cdr"))
    for name, cls in topics.items():
        writer.create_topic(bag.TopicMetadata(name=name, type=cls.__module__.split(".")[0]+"/msg/"+cls.__name__,
                                              serialization_format="cdr"))
    for i in range(151):
        ns = 10**10 + i*20_000_000
        for name, cls in topics.items():
            msg = cls()
            if hasattr(msg, "header"):
                msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(ns,10**9)
            if cls in (PoseStamped, Odometry):
                v = {REF:.3,"/gt/pose":.2,"/odom":.21,"/odom/raw":.3}[name]
                pos = msg.pose if cls == PoseStamped else msg.pose.pose
                pos.position.x, pos.orientation.w = i*.02*v, 1.
            elif cls == TwistStamped:
                msg.twist.linear.x = .2
            elif cls == JointState:
                msg.velocity = [6.]*4
            elif cls == Float32:
                msg.data = .03
            writer.write(name,serialize_message(msg),ns)
    del writer
    out = tmp_path/"data"
    extract_and_save(path, None, str(out/"trial.csv"), auto_xcorr=False)
    assert load_csv_episodes(out,.266,require_v2=True)[0]["y"][2,0] == pytest.approx(1/3)
    with pytest.raises(ValueError, match="track_width"):
        load_csv_episodes(out,.31,require_v2=True)
    monkeypatch.setattr(sys,"argv",["score","--nocomp-bag",path,"--comp-bag",path,
                                    "--comp-gt-bag",path,"--comp-gt-offset","0","--out",str(out/"ab.png")])
    main()
    report = json.loads((out/"ab.json").read_text())
    assert report["comp"]["iae_m_s"] == pytest.approx(.45)
    assert report["comp"]["odom_rmse_reduction_pct"] == pytest.approx(90)
    assert (out/"ab.png").stat().st_size > 1000


@pytest.mark.parametrize("model", ["narx", "gru"])
def test_online_offline_features(model):
    from features import compute_dimensionless_features
    d = Path(__file__).resolve().parents[1] / "src/slip_estimator/models"
    file = "gru_imu_slip.onnx" if model == "gru" else "narx_baseline.onnx"
    e = OnnxSlipEngine(model, d/file, d/"scaler.json", skid_steer_chi=1.31)
    values = np.array([[.12,.13,.11,.13,.1,.2,.32], [.17,.21,.19,.22,.17,.21,.23],
                       [-.21,.22,-.18,.21,.11,.04,.02], [0.,0.,0.,0.,0.,0.,0.]])
    u, x = compute_dimensionless_features(*values.T, dt=.02, skid_chi=1.31)
    ort = e.session
    class Capture:
        def run(self, unused, inputs):
            self.last = inputs
            return ort.run(unused, inputs)
    e.session = Capture()
    for k, row in enumerate(values):
        prediction = e.step(*row)
        if model == "narx":
            q = e.session.last["narx_feat"][0,:4] * e.narx_std + e.narx_mean
            np.testing.assert_allclose(q, u[k], atol=1e-6)
        else:
            q = e.session.last["x_step"][0,0] * e.gru_std + e.gru_mean
            np.testing.assert_allclose(q, x[k], atol=1e-6)
    assert prediction.s_r == prediction.s_l == prediction.beta_rad == 0.


def test_imu_wheel_dropouts_and_source_timestamp():
    from slip_estimator.slip_estimator_node import SlipEstimatorNode
    class Pub:
        def __init__(self):
            self.messages = []
        def publish(self, msg):
            self.messages.append(msg)
    res = SimpleNamespace(s_r=.2, s_l=.3, beta_rad=.1, latency_ms=.02)
    live = {"imu":True, "wheel":True}
    resets = []
    n = SimpleNamespace(freshness=SimpleNamespace(fresh=lambda k,t:live[k],
                        last={"wheel":(1000000000,0),"imu":(1001000000,0)}),
                        _sample_ns=None, _latest_wheels=(0.,)*4, _latest_imu=(0.,)*3,
                        engine=SimpleNamespace(step=lambda *a,**kw:res, reset=lambda:resets.append(1)),
                        pub_slip=Pub(), pub_lat=Pub(), _frame_count=0, _lat_sum_ms=0., _lat_max_ms=0., timeout=.1)
    for i in range(3):
        SlipEstimatorNode._infer_loop(n)
    assert n._frame_count == 1 and n.pub_slip.messages[0].header.stamp.sec == 1
    live["imu"] = False
    SlipEstimatorNode._infer_loop(n)
    assert n._frame_count == 1 and resets == [1]
    live["imu"] = True
    n.freshness.last["imu"] = (1100000000,0)
    SlipEstimatorNode._infer_loop(n)
    assert n._frame_count == 1


def test_manifest_hash_and_geometry(tmp_path):
    import hashlib
    from slip_estimator.provenance import validate_export
    from delivery_base.slip import SCHEMA
    p = tmp_path/"fixture.bin"
    p.write_bytes(b"integrity-test")
    meta = dict(data_source="real", label_schema=SCHEMA, track_width_m=.266,
                wheel_radius_m=.05, skid_steer_chi=1., dt=.02,
                model_sha256={"narx":hashlib.sha256(p.read_bytes()).hexdigest()})
    validate_export("narx",p,meta,.266,.05,1.,.02)
    with pytest.raises(ValueError, match="geometry"):
        validate_export("narx",p,meta,.266,.05,1.2,.02)
    p.write_bytes(b"changed")
    with pytest.raises(ValueError, match="hash"):
        validate_export("narx",p,meta,.266,.05,1.,.02)
