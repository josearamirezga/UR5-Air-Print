"""Prospective controller telemetry. All distances are in controller Base metres."""
import csv
import hashlib
import json
import math
import queue
import threading
import time
import uuid
from datetime import datetime, timezone
from pathlib import Path

from ethernet import pref_file
from profile_air import BUILD

XYZ = ["x_m", "y_m", "z_m"]
Q = [f"q{n}_rad" for n in range(1, 7)]
PHASES = ("ready_transfer", "travel", "approach", "trace", "retract")


def utc_now():
    return datetime.now(timezone.utc).isoformat(timespec="milliseconds")


def write_json(path, data):
    temp = path.with_suffix(".tmp")
    temp.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    temp.replace(path)


def write_plan(folder, job):
    """Save the validated Base-frame rows in the sequence used by the data channel."""
    path = folder / "planned.csv"
    with path.open("x", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(["row", "phase", "layer", "stroke", "kind", *XYZ, *Q, "speed_rad_s"])
        for seq, (phase, layer, stroke, q, pos, speed) in enumerate(job["rows"], 1):
            kind = job["stroke_kinds"].get(stroke, "")
            writer.writerow([seq, PHASES[phase], layer, stroke, kind, *pos, *q, speed])
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(65536), b""):
            digest.update(block)
    plan = {k: v for k, v in job.items() if k not in ("rows", "stroke_kinds", "calibration")}
    plan.update(planned_sha256=digest.hexdigest(), joint_targets=len(job["rows"]),
                frame="Base", build=BUILD, values="offline model predictions")
    write_json(folder / "plan.json", plan)
    return plan


def runs_folder():
    return pref_file().parent / "runs"


def nearest(p, a, b):
    delta = [y - x for x, y in zip(a, b)]
    size = sum(v * v for v in delta)
    projection = sum((y - x) * v for x, y, v in zip(a, p, delta))
    t = min(1, max(0, projection / size)) if size else 0
    return [x + t * v for x, v in zip(a, delta)]


class RunRecorder:
    """One disk writer per run. Socket handlers only enqueue received packets."""

    def __init__(self, job, backend, root=None):
        self.job = job
        name = datetime.now().strftime("%Y%m%d-%H%M%S") + "-" + uuid.uuid4().hex[:8]
        self.folder = Path(root or runs_folder()) / name
        self.folder.mkdir(parents=True)
        plan = write_plan(self.folder, job)
        self.summary = dict(
            backend=backend, outcome="incomplete", input_sha256=job["input_sha256"],
            planned_sha256=plan["planned_sha256"], planned_rows=len(job["rows"]),
            completed_rows=0, fault=0, samples=0, ambiguous_samples=0,
            unobserved_row_transitions=0, gaps_over_0_5_s=0, longest_gap_s=0.,
            error_metric="Sampled TCP distance to active Cartesian segment in Base. "
                         "Only consecutive running reports with the same completed-row index qualify.",
            clock="PC receipt time", started_utc=utc_now())
        self.stats = {k: dict(samples=0, squared_sum_m2=0., rms_error_m=None,
                              peak_error_m=None, peak_location=None)
                      for k in ("all", "contour", "infill")}
        self.observed_rows = set()
        self.summary["sampled_cross_track"] = self.stats
        self.summary_path = self.folder / "summary.json"
        write_json(self.summary_path, self.summary)
        self.stream = (self.folder / "samples.csv").open("x", newline="", encoding="utf-8")
        self.queue = queue.SimpleQueue()
        self.started = time.monotonic()
        self.previous = None
        self.error = ""
        self.worker = threading.Thread(target=self._write, name="Air Print recording", daemon=True)
        self.worker.start()

    def sample(self, stamp, done, state, fault, joints, pos):
        if not self.error:
            self.queue.put((utc_now(), stamp - self.started, done, state, fault, joints, pos))

    def finish(self, outcome, message):
        self.queue.put((outcome, message, utc_now(), time.monotonic() - self.started))

    def wait(self):
        self.worker.join()
        if self.error:
            raise OSError(self.error)

    def _sample(self, writer, event):
        utc, elapsed, done, state, fault, joints, pos = event
        s = self.summary
        previous_elapsed, previous_done, previous_state = self.previous or (0., 0, 0)
        gap = elapsed - previous_elapsed
        skipped = max(0, done - previous_done - 1)
        ambiguous = state != previous_state or done != previous_done or gap > .5
        rows = self.job["rows"]
        seq = layer = stroke = phase = kind = ""
        point = ["", "", ""]
        error = ""
        if state == 1 and done < len(rows):
            seq = done + 1
            phase_id, layer, stroke, _, end, _ = rows[done]
            phase = PHASES[phase_id]
            kind = self.job["stroke_kinds"].get(stroke, "")
            if not ambiguous and not fault and phase == "trace" and done:
                self.observed_rows.add(seq)
                point = nearest(pos, rows[done - 1][4], end)
                error = math.dist(pos, point)
                for key in ("all", kind):
                    stat = self.stats[key]
                    stat["samples"] += 1
                    stat["squared_sum_m2"] += error * error
                    if stat["peak_error_m"] is None or error > stat["peak_error_m"]:
                        stat.update(peak_error_m=error, peak_location=dict(
                            elapsed_s=elapsed, row=seq, layer=layer, stroke=stroke, kind=kind))
        writer.writerow([utc, elapsed, state, fault, done, seq, layer, stroke, kind, phase,
                         gap, skipped, int(ambiguous), *pos, *joints, *point, error])
        self.previous = elapsed, done, state
        s.update(completed_rows=done, fault=fault, longest_gap_s=max(gap, s["longest_gap_s"]))
        s["samples"] += 1
        s["ambiguous_samples"] += int(ambiguous)
        s["unobserved_row_transitions"] += skipped
        s["gaps_over_0_5_s"] += int(gap > .5)

    def _write(self):
        try:
            with self.stream:
                writer = csv.writer(self.stream)
                writer.writerow(["received_utc", "elapsed_s", "state", "fault", "completed_row",
                                 "candidate_row", "layer", "stroke", "kind", "phase", "gap_s",
                                 "skipped_transitions", "ambiguous", *XYZ, *Q,
                                 *("closest_" + axis for axis in XYZ), "sampled_error_m"])
                while True:
                    event = self.queue.get()
                    if len(event) == 4:
                        outcome, message, ended, duration = event
                        break
                    self._sample(writer, event)
                    self.stream.flush()
            for stat in self.stats.values():
                if stat["samples"]:
                    stat["rms_error_m"] = math.sqrt(stat["squared_sum_m2"] / stat["samples"])
            total = 0
            last_rows = {}
            for seq, row in enumerate(self.job["rows"], 1):
                if row[0] == 3:
                    total += 1
                if row[2]:
                    last_rows[row[2]] = seq
            completed = {"contour": 0, "infill": 0}
            for stroke, last in last_rows.items():
                if last <= self.summary["completed_rows"]:
                    completed[self.job["stroke_kinds"][stroke]] += 1
            self.summary.update(completed_strokes=completed, planned_trace_rows=total,
                                trace_rows_with_estimate=len(self.observed_rows))
            self.summary.update(outcome=outcome, message=message, ended_utc=ended, elapsed_s=duration)
            write_json(self.summary_path, self.summary)
        except Exception as exc:
            self.error = f"Recording incomplete at {self.folder}: {exc}"
