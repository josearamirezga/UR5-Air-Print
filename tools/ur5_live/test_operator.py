"""Test the standalone Tk operator and Ethernet recorder on loopback."""
import argparse
import csv
import gzip
import hashlib
import json
import math
import os
import tempfile
import time
import tkinter as tk
import xml.etree.ElementTree as ET
from pathlib import Path
from unittest.mock import patch

import operator_ui
from ethernet import pref_file
from make_bundle import NAME, POLYSCOPE, export_endpoint, hashes
from recording import RunRecorder


def check_export(folder):
    template = folder / "blank.urp"
    xml = f'<URProgram installation="default" lastSavedIn="{POLYSCOPE}"><kinematics/></URProgram>'
    template.write_bytes(gzip.compress(xml.encode()))
    for name in ("default.installation", "default.variables"):
        (folder / name).write_text("test fixture")
    out = export_endpoint(folder, "192.168.40.1", "192.168.40.2", template)
    script = (out / "airprint.script").read_text()
    assert 'global ap_pc = "192.168.40.1"' in script
    root = ET.fromstring(gzip.decompress((out / (NAME + ".urp")).read_bytes()))
    assert root.find(".//cachedContents").text == script
    assert json.loads((out / "manifest.json").read_text())["sha256"] == hashes(out)


def check_samples(job, folder):
    rec = RunRecorder(job, "synthetic_test", folder)
    done = next(i for i, r in enumerate(job["rows"]) if r[0] == 3)
    pos = list(job["rows"][done][4])
    pos[2] += .001
    for dt, state, fault in ((.1, 1, 0), (.35, 1, 0), (1., 1, 0), (1.1, 8, 32)):
        rec.sample(rec.started + dt, done, state, fault, job["start_q"], pos)
    rec.finish("fault", "Fixture")
    rec.wait()
    s = json.loads(rec.summary_path.read_text())
    assert s["fault"] == 32 and s["gaps_over_0_5_s"] == 1
    assert s["sampled_cross_track"]["all"]["samples"] == 1
    assert math.isclose(s["sampled_cross_track"]["all"]["rms_error_m"], .001, abs_tol=1e-7)
    assert s["sampled_cross_track"]["infill"]["peak_error_m"] is None
    assert s["planned_sha256"] == hashlib.sha256((rec.folder / "planned.csv").read_bytes()).hexdigest()


def run(folder, args):
    root = tk.Tk()
    if not args.screenshots:
        root.withdraw()
    app = operator_ui.Operator(root)

    def wait(predicate, seconds=8):
        end = time.monotonic() + seconds
        while not predicate():
            root.update()
            time.sleep(.01)
            if time.monotonic() > end:
                raise RuntimeError(app.status.get() + " / " + app.progress.get())
        root.update()

    def validate():
        wait(lambda: str(app.preview_btn["state"]) == "normal")
        app.preview_btn.invoke()
        wait(lambda: not app.validating, seconds=120)
        assert app.job, app.progress.get()
        wait(lambda: str(app.start_btn["state"]) == "normal")

    def begin():
        wait(lambda: str(app.start_btn["state"]) == "normal")
        app.start_btn.invoke()
        assert app.link.running, app.progress.get()
        # Observe the transport acknowledgement before Tk reflows the new record panel.
        deadline = time.monotonic() + 8
        while app.link.state != 1 and time.monotonic() < deadline:
            time.sleep(.005)
        assert app.link.state == 1, app.link.status

    def photo(name):
        import ctypes
        from PIL import ImageGrab
        root.update()
        hwnd = ctypes.windll.user32.GetAncestor(root.winfo_id(), 2)
        ImageGrab.grab(window=hwnd).save(args.out / name)

    try:
        app.host.set("127.0.0.2")
        app.robot.set("127.0.0.1")
        app.prefs_save()
        assert json.loads(pref_file().read_text())["host"] == "127.0.0.2"
        app.host.set(operator_ui.PC)
        app.robot.set(operator_ui.ROBOT)
        app.mode.set("Loopback rehearsal")
        app.change_mode()
        app.connect_btn.invoke()
        wait(lambda: app.link and app.link.q and len(app.link.clients) == 2)
        validate()
        assert app.job["contours"] == 1 and app.job["infill_strokes"] == 0
        check_samples(app.job, folder)
        app.pattern.set("Contours + infill")
        assert app.job is None
        app.spacing_mm.set("10")
        validate()
        assert app.job["infill_strokes"] > 0
        assert app.canvas.find_withtag("contour") and app.canvas.find_withtag("infill")
        assert app.canvas.find_withtag("travel")
        begin()
        app.pause()
        wait(lambda: app.link.state == 3)
        app.pause()
        wait(lambda: app.link.state == 1)
        wait(lambda: not app.link.running)
        record = app.link.recorder
        record.wait()
        result = json.loads(record.summary_path.read_text())
        assert result["outcome"] == "completed" and result["backend"] == "loopback"
        assert result["completed_rows"] == len(app.job["rows"])
        assert result["samples"] > 0
        with (record.folder / "samples.csv").open() as f:
            assert len(list(csv.DictReader(f))) == result["samples"]
        begin()
        app.stop_btn.invoke()
        wait(lambda: not app.link.running)
        app.link.recorder.wait()
        assert app.link.recorder.summary["outcome"] == "stopped"
        app.disconnect()
        app.connect()
        wait(lambda: app.link and app.link.q and len(app.link.clients) == 2)
        validate()
        begin()
        record = app.link.recorder
        app.disconnect()
        assert record.summary["outcome"] == "disconnected"
        if args.stl:
            app.connect()
            wait(lambda: app.link and app.link.q and len(app.link.clients) == 2)
            app.source.set(str(args.stl))
            app.spacing_mm.set("1")
            validate()
        if args.screenshots:
            app.recording.set("")
            photo("windows-operator.png")
            app.tabs.select(1)
            photo("windows-settings.png")
        return dict(backend="loopback", planner="synthetic" if args.synthetic else "MoveIt",
                    square_targets=result["completed_rows"], pause_resume=True, stop=True,
                    disconnect=True, recorder=True, verified_export_structure=True,
                    clip_preview_targets=len(app.job["rows"]) if args.stl else None)
    finally:
        app.close()


def synthetic_response(request, **kwargs):
    """Test fixture for hosts without ROS. No reachable joint route is generated."""
    import io
    req = json.loads(request.data)
    q = req["start_q"]
    rows = [[phase, layer, stroke, q, pos, .5] for phase, layer, stroke, pos in req["targets"]]
    rows[0][0] = 0
    rows.append([0, 0, 0, q, rows[0][4], .5])
    return io.BytesIO(json.dumps(dict(rows=rows, bounds=[0.] * 6, samples=0,
                                     min_clearance_m=0, min_joint_margin_rad=0,
                                     min_jacobian_ratio=0)).encode())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path)
    parser.add_argument("--stl", type=Path)
    parser.add_argument("--synthetic", action="store_true")
    parser.add_argument("--screenshots", action="store_true", help="Requires Pillow on Windows")
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory() as temp, patch.dict(os.environ, {"LOCALAPPDATA":temp}):
        folder = Path(temp)
        check_export(folder)
        if args.synthetic:
            with patch("planner.wake_planner"), patch("urllib.request.urlopen", synthetic_response):
                result = run(folder, args)
        else:
            result = run(folder, args)
        (args.out / "windows-operator-test.json").write_text(json.dumps(result, indent=2))
        print(result)


if __name__ == "__main__":
    main()
