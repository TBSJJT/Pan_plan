"""Estimate R_eff and skid chi from independent tape/angle measurements and encoder bags."""
import argparse
import csv
import json
import math
from pathlib import Path
import sys

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "training"))
from extract_bag_to_csv import read_ros2_bag_topics
from delivery_base.odometry import WHEEL_JOINT_NAMES
from clock_audit import audit


def wheel_delta(rows):
    if len(rows) < 20:
        raise ValueError("Too few wheel samples")
    t = np.array([r[0] for r in rows])
    if not np.isfinite(t).all() or t[-1]-t[0] < 2 or np.any(np.diff(t)<=0) or np.max(np.diff(t)) > .15:
        raise ValueError("Invalid wheel time series or gap over 150 ms")
    angles = np.array([[msg.position[msg.name.index(k)] for k in WHEEL_JOINT_NAMES] for _,msg in rows])
    if not np.isfinite(angles).all() or np.max(np.abs(np.diff(angles,axis=0))) > 6:
        raise ValueError("Encoder reset, wrap or nonfinite sample")
    start, end = angles[t < t[0]+.5], angles[t > t[-1]-.5]
    if max(np.ptp(start, axis=0).max(), np.ptp(end,axis=0).max()) > .10:
        raise ValueError("Leave at least 1 s stationary at both ends")
    return np.median(end,axis=0) - np.median(start,axis=0)


def estimate(trials, track):
    if not math.isfinite(track) or track <= 0:
        raise ValueError("Measure actual track in metres")
    radii, turns = [], []
    for kind, truth, delta in trials:
        if not np.isfinite(delta).all() or not math.isfinite(truth) or not truth:
            raise ValueError("Need a nonzero signed distance or angle")
        if kind == "line":
            if np.any(delta * truth <= 0):
                raise ValueError("Wrong wheel direction or stationary wheel during straight trial")
            radii.append(truth / np.mean(delta))
        elif kind in ("spin", "arc"):
            diff = np.mean(delta[[1,3]]) - np.mean(delta[[0,2]])
            if diff * truth <= 0:
                raise ValueError("Check wheel order and signed yaw")
            turns.append((kind, diff/math.radians(truth)))
        else:
            raise ValueError("Expected line, spin or arc")
    if not radii or not turns:
        raise ValueError("Need straight and turning trials")
    radius = float(np.median(radii))
    groups = {key:[radius*d/track for k,d in turns if k==key] for key in ("spin","arc")}
    use = "arc" if groups["arc"] else "spin"
    values = groups[use]
    return dict(wheel_radius_m=radius, track_width_m=track, skid_steer_chi=float(np.median(values)),
                chi_source=use, radius_trials_m=radii, chi_trials=groups,
                radius_range_m=float(np.ptp(radii)), chi_range=float(np.ptp(values)))


def main():
    a = argparse.ArgumentParser(description=__doc__)
    a.add_argument("manifest", type=Path)
    a.add_argument("--track", type=float, required=True)
    a.add_argument("--out", type=Path, required=True)
    args = a.parse_args()
    trials, details = [], []
    with args.manifest.open(encoding="utf-8-sig") as f:
        for row in csv.DictReader(f):
            bag = args.manifest.parent / row["bag"]
            timing = audit(bag, "/wheel_states")
            if timing["checked"] and timing["review"]:
                raise ValueError(f"{bag}: {timing['review']}")
            delta = wheel_delta(read_ros2_bag_topics(str(bag), ["/wheel_states"])["/wheel_states"])
            trials.append((row["kind"],float(row["signed_m_or_deg"]),delta))
            details.append(dict(row, wheel_delta_rad=delta.tolist()))
    r = estimate(trials,args.track)
    r["runs"] = details
    print(json.dumps(r, indent=2))
    args.out.mkdir(parents=True,exist_ok=False)
    (args.out/"calibration.json").write_text(json.dumps(r,indent=2))
    for pkg, file, node in [("delivery_base","stm32_bridge","stm32_bridge"),
                            ("asmc_controller","asmc_indoor","asmc_controller_node"),
                            ("slip_estimator","slip_estimator_indoor","slip_estimator_node")]:
        cfg = yaml.safe_load((ROOT/"src"/pkg/"config"/(file+".yaml")).read_text())
        cfg[node]["ros__parameters"].update({k:r[k] for k in ("wheel_radius_m","track_width_m","skid_steer_chi")})
        (args.out/(file+".yaml")).write_text(yaml.safe_dump(cfg,sort_keys=False))
    print("Review candidates only. No source or firmware changed.")


if __name__ == "__main__":
    main()
