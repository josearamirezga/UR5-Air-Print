"""Disable one simulated foot's contact pair during a square and check the action backend stops."""
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src/airprint"))
from airprint.mobile import mobile_run
from airprint.toolpath import slice_job
from airprint.walker import spawn


def main():
    injected = False
    metrics = {}

    def lose_contact(phase, layer, contour, walker, planned, actual):
        nonlocal injected
        if phase == "trace" and not injected:
            geom = walker.foot_geom[0]
            walker.m.geom_contype[geom] = 0
            walker.m.geom_conaffinity[geom] = 0
            injected = True

    try:
        mobile_run(slice_job("square"), spawn(0), lose_contact, lambda: None, metrics)
    except RuntimeError as exc:
        reason = str(exc)
        if not injected or "Layer 1, contour 1: Foot lost contact" not in reason:
            raise
        assert metrics["completed_contours"] == 0
        print(json.dumps({"passed": True, "fault": "disabled right front foot contacts",
                          "message": reason, "completed_contours": 0}, indent=2))
        return
    raise AssertionError("Trace continued after the foot lost contact")


if __name__ == "__main__":
    main()
