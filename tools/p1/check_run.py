"""Read one P1 SQLite bag offline. No ROS publishers or configuration writes."""
import argparse
import math
from pathlib import Path

import numpy as np

from chassis import read_ros2_bag_topics, wheel_delta
from clock_audit import audit


def compute(delta, metres=None, degrees=None, radius_mm=None, track_mm=None):
    if metres is not None:
        if not math.isfinite(metres) or not metres or np.any(delta * metres <= 0):
            raise ValueError("直线距离要带符号，四轮增量均须与距离同号且非零。")
        return "本趟有效半径 (mm)", float(1000 * metres / np.mean(delta))
    if degrees is not None:
        if not math.isfinite(degrees) or not degrees:
            raise ValueError("实测累计转角应为非零度数。")
        if not all(x is not None and math.isfinite(x) and x > 0 for x in (radius_mm, track_mm)):
            raise ValueError("请提供直行标定得到的 --radius-mm 和实测 --track-mm。")
        diff = np.mean(delta[[1, 3]]) - np.mean(delta[[0, 2]])
        if diff * degrees <= 0:
            raise ValueError("角度与轮速差的符号不符。俯视逆时针取正，检查左右轮。")
        return "本趟 χ", float(radius_mm * diff / (track_mm * math.radians(degrees)))
    return None


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("bag", type=Path)
    unit = ap.add_mutually_exclusive_group()
    unit.add_argument("--metres", type=float)
    unit.add_argument("--degrees", type=float)
    ap.add_argument("--radius-mm", type=float)
    ap.add_argument("--track-mm", type=float)
    a = ap.parse_args()
    if not (a.bag / "metadata.yaml").is_file():
        ap.error("需要完整的录包目录，包括 metadata.yaml 和 db3。")
    qc = audit(a.bag, "/wheel_states")
    if not qc["checked"] or qc["review"]:
        ap.error(str(qc))
    print(f'{qc["count"]} 帧，{qc["mean_hz"]:.2f} Hz，最大间隔 {qc["max_header_ms"]:.2f} ms')
    rows = read_ros2_bag_topics(str(a.bag), ["/wheel_states"])["/wheel_states"]
    try:
        delta = wheel_delta(rows)
        for name, x in zip(("左前", "右前", "左后", "右后"), delta):
            print(f"{name}  {x:+9.4f} rad  {x/(2*math.pi):+8.4f} 圈")
        result = compute(delta, a.metres, a.degrees, a.radius_mm, a.track_mm)
    except ValueError as exc:
        ap.error(str(exc))
    if result:
        print(f"{result[0]} = {result[1]:.5f}")


if __name__ == "__main__":
    main()
