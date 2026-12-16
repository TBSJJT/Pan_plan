"""Check continuity, time alignment, static noise and net displacement."""
import argparse
import json
import sys
from pathlib import Path
import numpy as np
from clock_audit import audit
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "training"))
from extract_bag_to_csv import read_ros2_bag_topics, estimate_time_offset_xcorr


def quality(robot, gt, static=False):
    issues, report, times = [], {}, {}
    for bag, source in [(gt,"/overhead/camera_info"), (robot,"/wheel_states")]:
        if not bag:
            continue
        timing = audit(bag, source)
        report[source + "_clock"] = timing
        if timing["checked"]:
            issues.extend(source + " " + item for item in timing["review"])
    data = read_ros2_bag_topics(gt, ["/gt/pose", "/gt/twist"])
    if robot:
        data.update(read_ros2_bag_topics(robot, ["/wheel_states", "/imu/data_raw"]))
    for key, rows in data.items():
        t = times[key] = np.array([u for u,_ in rows])
        if len(t)<3 or not np.isfinite(t).all() or np.min(np.diff(t))<=0:
            raise ValueError(f"{key}: missing or non-monotonic samples")
        dt = np.diff(t)
        rate = 1/dt.mean()
        report[key] = dict(count=len(t), mean_hz=rate, p95_ms=np.percentile(dt,95)*1000,
                           max_gap_ms=dt.max()*1000, duration_s=t[-1]-t[0])
        if rate < (25 if key.startswith("/gt/") else 90) or dt.max()>.15:
            issues.append(key+" rate/gap")
    xy = np.array([[m.pose.position.x,m.pose.position.y] for _,m in data["/gt/pose"]])
    v = np.array([[m.twist.linear.x,m.twist.linear.y,m.twist.angular.z] for _,m in data["/gt/twist"]])
    if not np.isfinite(v).all() or not np.isfinite(xy).all():
        raise ValueError("Invalid GT values")
    tp = times["/gt/pose"]
    if tp[-1]-tp[0] >= 2:
        first = xy[tp <= tp[0]+.5]
        last = xy[tp >= tp[-1]-.5]
        shift = np.median(last,axis=0)-np.median(first,axis=0)
        report["endpoint_xy_m"] = shift.tolist()
        report["endpoint_distance_m"] = float(np.linalg.norm(shift))
        report["endpoint_span_m"] = [float(np.max(np.ptp(a,axis=0))) for a in (first,last)]
    report["net_xy_m"] = (xy[-1]-xy[0]).tolist()
    report["net_distance_m"] = float(np.linalg.norm(xy[-1]-xy[0]))
    if static:
        report["static_speed_p95_mps"] = float(np.percentile(np.linalg.norm(v[:,:2],axis=1),95))
        report["static_wz_p95_radps"] = float(np.percentile(np.abs(v[:,2]),95))
        report["static_xy_std_m"] = xy.std(axis=0).tolist()
    elif robot:
        a,b = times["/imu/data_raw"], times["/gt/twist"]
        wz = np.array([m.angular_velocity.z for _,m in data["/imu/data_raw"]])
        lag = estimate_time_offset_xcorr(a,wz,b,v[:,2])
        use = (a>=b[0]-lag) & (a<=b[-1]-lag)
        if use.sum()<100:
            raise ValueError("Insufficient overlap")
        corr = float(np.corrcoef(wz[use],np.interp(a[use]+lag,b,v[:,2]))[0,1])
        report.update(gt_lag_s=lag, yaw_corr=corr if np.isfinite(corr) else None, overlap_s=float(np.ptp(a[use])))
        if not np.isfinite(corr) or corr<.75 or abs(lag)>=1.95:
            issues.append("Unreliable yaw alignment")
        offsets = []
        mid=(max(a[0],b[0])+min(a[-1],b[-1]))/2
        for ia,ib in ((a<mid,b<mid),(a>=mid,b>=mid)):
            try:
                if ia.sum()<3 or ib.sum()<3:
                    raise ValueError("short")
                offsets.append(estimate_time_offset_xcorr(a[ia],wz[ia],b[ib],v[ib,2]))
            except ValueError:
                offsets.append(None)
        report["half_lags_s"] = offsets
        if None in offsets or abs(offsets[0]-offsets[1])>.03:
            issues.append("Check drift or repeat turns at start and end")
    report["review"] = issues
    return report


if __name__ == "__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--robot")
    p.add_argument("--gt",required=True)
    p.add_argument("--static",action="store_true")
    p.add_argument("--distance-m",type=float,help="Independent measured endpoint separation")
    p.add_argument("--out",type=Path)
    args=p.parse_args()
    result=quality(args.robot,args.gt,args.static)
    if args.distance_m is not None:
        if not np.isfinite(args.distance_m) or args.distance_m<=0 or args.static:
            p.error("Use a positive distance without --static")
        if not result["/overhead/camera_info_clock"]["checked"]:
            result["review"].append("Camera clock unverified")
        if "endpoint_distance_m" not in result:
            result["review"].append("Need >=2 s and stationary endpoints")
        else:
            error = result["endpoint_distance_m"] - args.distance_m
            result["reference_distance_m"] = args.distance_m
            result["distance_error_mm"] = float(error*1000)
            result["distance_error_percent"] = float(error/args.distance_m*100)
            if abs(error)>args.distance_m*.01:
                result["review"].append("Distance error >1%")
            if max(result["endpoint_span_m"])>.01:
                result["review"].append("Endpoint varied by >10 mm")
    text=json.dumps(result,indent=2,allow_nan=False)
    print(text)
    if args.out:
        args.out.parent.mkdir(exist_ok=True,parents=True)
        args.out.write_text(text)
    sys.exit(2 if result["review"] else 0)
