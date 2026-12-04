"""Independently check a completed Gazebo or MuJoCo recording, without ROS."""
import argparse
import csv
import gzip
import json
import math
from collections import defaultdict
from itertools import groupby
from pathlib import Path

import numpy as np


UR_JOINTS = ["shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
             "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"]


def read_rows(path):
    source = gzip.open if path.suffix == ".gz" else open
    with source(path, "rt", newline="") as stream:
        yield from csv.DictReader(stream)


def xyz(row, prefix=""):
    return [float(row[prefix + axis + "_m"]) for axis in "xyz"]


def check(actual, recorded, label):
    if not np.allclose(actual, recorded, rtol=1e-9, atol=1e-10):
        raise ValueError(f"Recomputed {label} disagrees with recording")


def distances(points, line):
    """Distance to a union of finite 3D segments, in bounded-size batches."""
    steps = np.diff(line, axis=0)
    lengths = np.linalg.norm(steps, axis=1)
    direction = steps / np.where(lengths == 0, 1, lengths)[:, None]
    result = np.empty(len(points))
    batch = max(1, 250000 // len(steps))
    for i in range(0, len(points), batch):
        delta = points[i:i+batch, None, :] - line[:-1]
        along = np.clip((delta * direction).sum(axis=2), 0., lengths)
        delta -= along[:, :, None] * direction
        result[i:i+batch] = np.sqrt(np.min((delta * delta).sum(axis=2), axis=1))
    return result


def read_route(path, summary):
    lines = {}
    lengths, counts = defaultdict(float), defaultdict(int)
    route = list(read_rows(path))
    for sid, entries in groupby(route, lambda r: int(r["stroke"])):
        rows = list(entries)
        layer = int(rows[0]["layer"])
        kind = rows[0]["kind"]
        expected = ["travel", "approach"] + ["trace"] * (len(rows)-3) + ["retract"]
        if len(rows) < 4 or [r["phase"] for r in rows] != expected:
            raise ValueError(f"Unexpected phase order on stroke {sid}")
        if sid != len(lines)+1 or any(int(r["layer"]) != layer or r["kind"] != kind for r in rows):
            raise ValueError(f"Inconsistent route identifiers on stroke {sid}")
        path_xyz = np.array([xyz(r) for r in rows])
        for high, low in ((0,1), (-1,-2)):
            check(path_xyz[high] - path_xyz[low], [0,0,summary["lift_m"]], "vertical lift")
        line = path_xyz[1:-1]
        if kind == "contour":
            check(line[0], line[-1], "perimeter closure")
        lines[sid] = dict(layer=layer, kind=kind, xyz=line)
        counts[kind] += 1
        lengths[kind] += np.linalg.norm(np.diff(line, axis=0), axis=1).sum()
    check(len(lines), summary["strokes"], "stroke count")
    check(len({line["layer"] for line in lines.values()}), summary["layers"], "layer count")
    for kind, field in (("contour","contours"), ("infill","infill_strokes")):
        check(counts[kind], summary[field], field)
        check(counts[kind], summary["completed_"+field], "completed "+field)
        check(lengths[kind], summary[kind+"_length_m"], kind+" length")
    check(sum(lengths.values()), summary["length_m"], "process length")
    return route, lines


def sample_stats(data):
    errors = np.concatenate([group["error"] for group in data])
    peak = max(data, key=lambda group: group["error"].max())
    idx = peak["error"].argmax()
    return dict(samples=len(errors), rms_m=float(np.sqrt(np.mean(errors**2))),
                peak_m=float(peak["error"][idx]), layer=peak["layer"], stroke=peak["stroke"],
                clock_s=float(peak["clock"][idx]), xyz_m=peak["xyz"][idx].tolist())


def verify_samples(path, summary, lines):
    data = defaultdict(list)
    first_layer = {}
    seen = set()
    trace = (row for row in read_rows(path) if row["phase"] == "trace")
    for sid, rows in groupby(trace, lambda r: int(r["stroke"])):
        rows = list(rows)
        layer, kind = lines[sid]["layer"], lines[sid]["kind"]
        if sid in seen or any(int(r["layer"]) != layer or r["kind"] != kind for r in rows):
            raise ValueError(f"Unexpected trace samples on stroke {sid}")
        seen.add(sid)
        actual = np.array([xyz(row) for row in rows])
        ref = np.array([xyz(row,"ref_") for row in rows])
        clock = np.array([float(row["clock_s"]) for row in rows])
        geometric = distances(actual, lines[sid]["xyz"])
        ref_error = np.linalg.norm(actual-ref, axis=1)
        if layer == 1:
            first_layer[sid] = actual
        errors = {"geometric": geometric}
        if summary["mode"] == "mobile":
            errors["timed"] = ref_error
        else:
            check(ref_error, geometric, f"nearest reference on stroke {sid}")
        for metric, error in errors.items():
            check(error, [float(r[metric+"_error_m"]) for r in rows], f"{metric} stroke {sid}")
            data[metric].append(dict(error=error, xyz=actual, clock=clock, kind=kind,
                                     layer=layer, stroke=sid))

    tracking = {}
    for metric, groups in data.items():
        by_kind = {}
        for kind, recorded in summary["tracking"][metric].items():
            stats = sample_stats([g for g in groups if g["kind"] == kind])
            for key in stats:
                check(stats[key], recorded[key], f"{metric}/{kind}/{key}")
            by_kind[kind] = stats
        layers = {}
        for layer, records in groupby(groups, lambda g: g["layer"]):
            layers[layer] = sample_stats(list(records))
        tracking[metric] = dict(all=sample_stats(groups), by_kind=by_kind, by_layer=layers)
    primary = "timed" if summary["mode"] == "mobile" else "geometric"
    stats = tracking[primary]["all"]
    check(stats["samples"], summary["samples"], "trace samples")
    check(stats["rms_m"], summary["rms_error_m"], "overall RMS")
    check(stats["peak_m"], summary["peak_error_m"], "overall peak")
    check(stats["samples"] * stats["rms_m"]**2, summary["squared_error_sum"], "squared error sum")
    return tracking, first_layer, sorted(set(lines)-seen)


def joint_metrics(path, mode):
    names = None
    deltas, first = [], []
    for row in read_rows(path):
        if row["phase"] != "trace":
            continue
        if names is None:
            names = UR_JOINTS if mode == "fixed" else [k[4:] for k in row if k.startswith("ref_")]
        actual = np.array([float(row[n]) for n in names])
        desired = np.array([float(row["ref_" + n]) for n in names])
        deltas.append(actual - desired)
        if int(row["stroke"]) == 1:
            first.append([float(row["clock_s"]), *actual[-6:], *desired[-6:]])
    if not deltas or not np.isfinite(deltas).all():
        raise ValueError("Missing or invalid joint feedback")
    errors = np.asarray(deltas)
    stats = dict(samples=len(errors), names=names,
                 rms_rad=np.sqrt(np.mean(errors**2, axis=0)).tolist(),
                 peak_rad=np.max(np.abs(errors), axis=0).tolist())
    return stats, np.array(first)


def ur5_fk(q, summary):
    """Nominal CB3 standard DH chain from Universal Robots, in the workpiece frame."""
    a = [0, -.425, -.39225, 0, 0, 0]
    d = [.089159, 0, 0, .10915, .09465, .0823]
    alpha = np.pi / 2 * np.array([1, 0, 0, 1, -1, 0])
    # The controller Base is rotated pi rad about world Z.
    T = np.diag([-1., -1., 1., 1.])
    T[:3,3] = -np.asarray(summary["workpiece_origin_m"])
    for theta, r, z, twist in zip(q, a, d, alpha):
        c, s = math.cos(theta), math.sin(theta)
        u, v = math.cos(twist), math.sin(twist)
        T = T @ np.array([[c, -s*u, s*v, r*c], [s, c*u, -c*v, r*s],
                          [0, v, u, z], [0, 0, 0, 1]])
    T[:3,3] += T[:3,2] * summary["tcp_offset_m"]
    return T


def verify_fk(path, summary, lines):
    # Use repeated stroke endpoints (known route targets) instead of trying
    # to align MoveIt's intermediate interpolation samples to mesh vertices.
    endings = {}
    approach = []
    for row in read_rows(path):
        if row["phase"] == "trace":
            endings[int(row["stroke"])] = row
        elif not endings and row["phase"] == "approach":
            approach.append(xyz(row, "fk_"))
    if endings.keys() != lines.keys():
        raise ValueError("Missing stroke commands")
    ids = list(endings)
    selected = [ids[i] for i in np.linspace(0, len(ids)-1, min(5,len(ids)), dtype=int)]
    checks = []
    for sid in selected:
        row = endings[sid]
        q = [float(row[n]) for n in UR_JOINTS]
        T = ur5_fk(q, summary)
        calculated = T[:3,3]
        recorded = np.array(xyz(row, "fk_"))
        target = lines[sid]["xyz"][-1]
        agreement = float(np.linalg.norm(calculated - recorded))
        if agreement > 1e-6:
            raise ValueError(f"Nominal DH and URDF FK differ at stroke {sid}: {agreement:g} m")
        rotation = np.diag([1,-1,-1]) @ T[:3,:3]
        angle = math.acos(np.clip((np.trace(rotation)-1.) / 2, -1., 1.))
        checks.append(dict(layer=int(row["layer"]),stroke=sid,kind=lines[sid]["kind"],
                           q_rad=q, requested_m=target.tolist(), fk_m=calculated.tolist(),
                           position_error_m=float(np.linalg.norm(calculated-target)),
                           orientation_error_rad=angle, dh_vs_urdf_m=agreement))
    return checks, np.array(approach)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("--output", type=Path, help="default: the run's checks directory")
    parser.add_argument("--plots", action="store_true", help="also render PDF figures using Matplotlib")
    args = parser.parse_args()
    run = args.run
    summary = json.loads((run/"summary.json").read_text())
    if not summary["passed"] or summary.get("simulated_peer"):
        parser.error("Supply a completed physics simulation")
    route, lines = read_route(run/"route.csv", summary)
    tracking, observed, unsampled = verify_samples(run/"samples.csv.gz", summary, lines)
    joints, first = joint_metrics(run/"joints.csv.gz", summary["mode"])
    checks = dict(mode=summary["mode"], pattern=summary["pattern"], tracking=tracking,
                  joint_tracking=joints, unsampled_strokes=unsampled)
    approach = None
    if summary["mode"] == "fixed":
        checks["fk_endpoints"], approach = verify_fk(run/"commands.csv.gz", summary, lines)
    output = args.output or run/"checks"
    output.mkdir(parents=True,exist_ok=True)
    (output/"checks.json").write_text(json.dumps(checks,indent=2,allow_nan=False))
    if args.plots:
        from plot_run import plot_run
        plot_run(output, checks, route, lines, observed, first, approach)
    stats = tracking["geometric"]["all"]
    print(f"Checked {stats['samples']} trace samples. RMS {1000*stats['rms_m']:.4f} mm, "
          f"peak {1000*stats['peak_m']:.4f} mm. {len(unsampled)} unsampled strokes.")


if __name__ == "__main__":
    main()
