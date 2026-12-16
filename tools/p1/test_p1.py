"""Offline contract tests. Synthetic and fixture-only files stay in pytest temp directories."""
from types import SimpleNamespace
import json
import sys

import numpy as np
import pytest
from chassis import estimate, wheel_delta, WHEEL_JOINT_NAMES
from quality import quality
from gt_vision.smoother import rot_matrix_to_planar_xy_yaw, SavitzkyGolayPoseDifferentiator
from generate_synth_dataset import simulate_episode, save_episode_csv
from train_and_export import load_csv_episodes


def test_synthetic_v2(tmp_path):
    ep = simulate_episode("outdoor_large", 42, 4., track_width_m=.65, wheel_radius_m=.14)
    save_episode_csv(ep, tmp_path/"test.csv")
    arr = np.genfromtxt(tmp_path/"test.csv",delimiter=",",names=True)
    assert arr.shape == (200,)
    assert np.array_equal(arr["moving"],np.hypot(arr["vx_gt"],arr["vy_gt"]) >= .05)
    trial = load_csv_episodes(tmp_path,.65,skid_chi=1.1,wheel_radius_m=.14)[0]
    assert np.array_equal(trial["mask"], np.stack([arr["valid_"+k] for k in ("r","l","beta")],axis=1))
    with pytest.raises(ValueError,match="Synthetic"):
        load_csv_episodes(tmp_path,.65,require_v2=True)


def test_turn_direction_and_radius():
    def samples(delta):
        return [(i*.01,SimpleNamespace(name=WHEEL_JOINT_NAMES,position=delta*np.clip((i-100)/100,0,1)))
                for i in range(301)]
    line=wheel_delta(samples(np.full(4,40.)))
    spin=wheel_delta(samples(np.array([-1,1,-1,1])*np.pi*.26*1.2/.05))
    r=estimate([("line",-2,-line),("line",2,line),("spin",-360,-spin),("spin",360,spin)],.26)
    assert r["wheel_radius_m"]==pytest.approx(.05)
    assert r["skid_steer_chi"]==pytest.approx(1.2)
    with pytest.raises(ValueError):
        estimate([("line",2,line),("spin",360,-spin)],.26)


def test_lever_and_ema():
    assert rot_matrix_to_planar_xy_yaw((.1,-.2,2.),(1,0,0,0),0,.1,.2)==pytest.approx((0,0,0))
    m = SavitzkyGolayPoseDifferentiator(vel_ema_alpha=.5)
    m.update(0.,0.,0.,0.)
    m.update(.1,.1,0.,0.)
    s=m.update(.2,.3,0.,0.)
    assert s.vx_body==pytest.approx(1.75)
    assert m.update(.2,.3,0.,0.)==s
    assert m.update(1.,.3,0.,0.).vx_body==0.


def test_bag_quality(tmp_path):
    import rosbag2_py as bag
    from geometry_msgs.msg import PoseStamped,TwistStamped
    from sensor_msgs.msg import Imu, JointState
    from rclpy.serialization import serialize_message
    path=str(tmp_path/"pilot")
    writer=bag.SequentialWriter()
    writer.open(bag.StorageOptions(uri=path,storage_id="sqlite3"),bag.ConverterOptions("cdr","cdr"))
    topics={"/gt/pose":PoseStamped,"/gt/twist":TwistStamped,"/imu/data_raw":Imu,"/wheel_states":JointState}
    for name,cls in topics.items():
        writer.create_topic(bag.TopicMetadata(name=name,type=cls.__module__.split(".")[0]+"/msg/"+cls.__name__,
                                              serialization_format="cdr"))
    for i in range(1501):
        for name,cls in topics.items():
            if name.startswith("/gt/") and i%3:
                continue
            msg=cls()
            ns=10**10+i*10**7+(80000000 if name.startswith("/gt/") else 0)
            msg.header.stamp.sec,msg.header.stamp.nanosec=divmod(ns,10**9)
            w=float(np.exp(-((i-350)/20)**2)-np.exp(-((i-1080)/20)**2))
            if cls==Imu:
                msg.angular_velocity.z=w
            elif cls==TwistStamped:
                msg.twist.angular.z=w
            elif cls==JointState:
                msg.name=list(WHEEL_JOINT_NAMES)
                msg.position=[float(np.clip((i-100)/1000,0,1)*40)]*4
            writer.write(name,serialize_message(msg),ns)
    del writer
    result=quality(path,path)
    assert not result["review"] and result["gt_lag_s"]==pytest.approx(.08)
    assert quality(None,path,True)["static_speed_p95_mps"]==0.
    from chassis import read_ros2_bag_topics
    assert wheel_delta(read_ros2_bag_topics(path,["/wheel_states"])["/wheel_states"])==pytest.approx([40.]*4)


def test_export_pair(tmp_path,monkeypatch):
    import hashlib
    import torch
    import few_shot_finetune as ft
    from models import IMUGRUSlipNet
    from delivery_base.slip import SCHEMA
    from slip_estimator.inference import OnnxSlipEngine
    ckpt=tmp_path/"test.pt"
    torch.save(IMUGRUSlipNet().state_dict(),ckpt)
    meta=dict(data_source="dry-run",label_schema=SCHEMA,dt=.02,gru_hidden_dim=32,
              gru_mean=[0]*10,gru_std=[1]*10,narx_mean=[0]*4,narx_std=[1]*4,
              checkpoint_sha256=hashlib.sha256(ckpt.read_bytes()).hexdigest())
    scaler=tmp_path/"scaler.json"
    scaler.write_text(json.dumps(meta))
    folder=tmp_path/"input"
    save_episode_csv(simulate_episode("outdoor_large",32,3.,track_width_m=.65,wheel_radius_m=.14),folder/"test.csv")
    out=tmp_path/"out/gru.onnx"
    args=["ft","--indoor-ckpt",str(ckpt),"--scaler",str(scaler),"--outdoor-dir",str(folder),
          "--out-onnx",str(out),"--epochs","1"]
    monkeypatch.setattr(sys,"argv",args)
    ft.main()
    manifest=out.with_name("scaler.json")
    cfg=json.loads(manifest.read_text())
    assert cfg["model_sha256"]=={"gru":hashlib.sha256(out.read_bytes()).hexdigest()}
    assert [cfg[k] for k in ("track_width_m","wheel_radius_m","skid_steer_chi")]==[.65,.14,1.1]
    assert json.loads(scaler.read_text())==meta
    with pytest.raises(ValueError,match="Placeholder"):
        OnnxSlipEngine("gru",out,manifest,.65,1.1,require_real=True,wheel_radius_m=.14)
    monkeypatch.setattr(sys,"argv",args+["--data-source","real"])
    with pytest.raises(SystemExit):
        ft.main()
    # Exercise deployment validation in isolation using an in-memory contract fixture.
    # Never re-label a generated file, or relax validation in production.
    from slip_estimator.provenance import validate_export
    validate_export("gru",out,dict(cfg,data_source="real"),.65,.14,1.1,.02)
    with pytest.raises(ValueError,match="geometry"):
        validate_export("gru",out,dict(cfg,data_source="real"),.266,.14,1.1,.02)
