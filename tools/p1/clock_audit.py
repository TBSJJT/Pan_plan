"""Check raw ROS 2 P1 SQLite timestamps in storage ID order, before sorting by time."""
import argparse
import json
from pathlib import Path
import sqlite3
import numpy as np
import yaml


def audit(bag, topic="/overhead/camera_info"):
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    root = Path(bag)
    metadata = yaml.safe_load((root / "metadata.yaml").read_text())["rosbag2_bagfile_information"]
    if metadata["storage_identifier"] != "sqlite3":
        return {"checked": False, "reason": "SQLite required"}
    samples = []
    for rel in metadata["relative_file_paths"]:
        path = (root / rel).resolve()
        if path.parent != root.resolve():
            raise ValueError("Expected bag file inside recording directory")
        con = sqlite3.connect(path.as_uri() + "?mode=ro", uri=True)
        try:
            row = con.execute("SELECT id,type FROM topics WHERE name=?", (topic,)).fetchone()
            if row is None:
                continue
            cls = get_message(row[1])
            for rec, data in con.execute(
                    "SELECT timestamp,data FROM messages WHERE topic_id=? ORDER BY id", (row[0],)):
                stamp = deserialize_message(data, cls).header.stamp
                samples.append((rec, stamp.sec * 10**9 + stamp.nanosec))
        finally:
            con.close()
    if len(samples) < 3:
        return {"checked": False, "reason": "Missing/short " + topic}
    t = np.asarray(samples, dtype=np.int64)
    dt = np.diff(t, axis=0) / 1e6
    issues = []
    for j, field in enumerate(("bag", "header")):
        if np.any(dt[:,j] < 0):
            issues.append(field + " clock rollback")
    if np.any(dt[:,1] == 0):
        issues.append("duplicate header")
    if dt[:,1].max() > 150:
        issues.append("header gap >150ms")
    hz = 1000 / dt[:,1].mean() if np.min(dt[:,1]) > 0 else None
    if hz is not None and hz < (25 if topic == "/overhead/camera_info" else 90):
        issues.append("low rate")
    return dict(checked=True, topic=topic, count=len(t), mean_hz=hz,
                duration_s=float((t[-1,1]-t[0,1])*1e-9) if hz else None,
                min_header_ms=float(dt[:,1].min()), max_header_ms=float(dt[:,1].max()),
                min_bag_ms=float(dt[:,0].min()),
                header_backsteps=int((dt[:,1]<0).sum()), bag_backsteps=int((dt[:,0]<0).sum()),
                review=issues)


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("bag")
    p.add_argument("--topic",default="/overhead/camera_info")
    p.add_argument("--out",type=Path)
    args = p.parse_args()
    result = audit(args.bag,args.topic)
    text = json.dumps(result,indent=2,allow_nan=False)
    print(text)
    if args.out:
        args.out.parent.mkdir(parents=True,exist_ok=True)
        args.out.write_text(text+"\n")
    raise SystemExit(0 if result["checked"] and not result["review"] else 2)

