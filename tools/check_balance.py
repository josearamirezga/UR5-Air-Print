"""Measure tucked stand, extended stand and one production crawl stride."""
import json
import math
from pathlib import Path
import sys
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src/airprint"))
from airprint.model import DT, WORK
from airprint.walker import Walker, smooth


def stand_metrics(walker, advance):
    margin = math.inf
    load = math.inf
    tilt = 0.
    for _ in range(round(1. / DT)):
        advance()
        angles, distance, loads = walker.balance()
        tilt = max(tilt, math.degrees(angles))
        margin = min(margin, distance)
        load = min(load, float(min(loads)))
    assert tilt <= 2 and margin >= .02 and load > 5
    return {"seconds": 1, "max_tilt_deg": tilt, "min_support_margin_m": margin,
            "min_foot_load_n": load}


def main():
    # Start behind the table. The stride uses the same weight shift and swing functions as navigation.
    walker = Walker((-.16, 0., 0.))
    for _ in walker.hold(1.4):
        pass

    def hold():
        walker.step(walker.xy, walker.yaw, walker.nominal_feet)
    result = {"tucked": stand_metrics(walker, hold)}
    start = walker.d.qpos[:2].copy()
    max_lift = 0.
    for _ in walker.walk_to(np.array([-.03, 0.]), 0.):
        max_lift = max(max_lift, float(max(walker.foot[:, 2]) - .04))
    for _ in walker.hold(1.4):
        pass
    stride = float(np.linalg.norm(walker.d.qpos[:2] - start))
    assert abs(stride-.13) < .02 and max_lift > .035
    result["stride"] = {"measured_trunk_displacement_m": stride, "maximum_foot_lift_m": max_lift}

    for _ in walker.walk_to(np.array([.10, 0.]), 0.):
        pass
    for _ in walker.hold(1.4):
        pass
    target = WORK + np.array([0., 0., .05])
    tucked = walker.arm.copy()
    walker.arm = np.array([0., 2.55, -1.7, .7, 0., 0.])
    extended, error, down = walker.direction_ik(target, walker.d, 60)
    assert error < .0004 and down > .9995
    for k in range(750):
        walker.arm = tucked + (extended - tucked)*smooth((k+1)/750)
        hold()
    def track():
        walker.step(walker.xy, walker.yaw, walker.nominal_feet, target=target)
    for _ in range(125):
        track()
    result["extended"] = stand_metrics(walker, track)
    result["unintended_contacts"] = len(walker.bad_contacts)
    result["passed"] = True
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
