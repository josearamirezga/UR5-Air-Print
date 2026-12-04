"""Check archival contours, clipped infill and transfer endpoints without ROS."""
from pathlib import Path
from itertools import groupby
import re
import sys
import math
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"src/airprint"))
from airprint.toolpath import slice_job, TRAVEL
from airprint.stl_slice import hatch_strokes

assets = Path(__file__).resolve().parents[1] / "src/airprint/assets"

square=slice_job("square")
ref=[(390,-220,124),(390,-220,89),(390,-80,89),(530,-80,89),(530,-220,89),(390,-220,89),(390,-220,124)]
apt = assets / "square.apt"
if apt.is_file():
    ref = [tuple(map(float, m)) for m in re.findall(
        r"GOTO / ([\d.\-]+) ([\d.\-]+) ([\d.\-]+)", apt.read_text())]
points=[(460+t.xyz[0]*1000,-150+t.xyz[1]*1000,75+t.xyz[2]*1000) for t in square.targets]
assert len(points)==len(ref)
assert all(math.dist(a,b)<1e-6 for a,b in zip(points,ref))
assert math.isclose(square.length_m,.560)
print("Square matches archival coordinates")
benchmark = assets / "printer_test.stl"
if benchmark.is_file():
    full = slice_job(benchmark)
    assert len(full.heights_mm)==60 and full.contours==281 and abs(full.length_m-10.3417)<.00001
    assert [i+1 for i,h in enumerate(full.adjustments_mm) if h]==[3,4,5,8,9,13]
    assert all(h in (0.,.001) for h in full.adjustments_mm)
    assert all(t.phase!='trace' or prev.contour==t.contour for prev,t in zip(full.targets,full.targets[1:]))
    print(f"Full mesh: 60 layers, 281 contours, {full.length_m:.5f} m")
else:
    print("Skipped optional printer_test.stl benchmark. Place the handoff STL in src/airprint/assets to run it.")


def ring(x, y, w, h):
    return [(x, y), (x+w, y), (x+w, y+h), (x, y+h), (x, y)]


def rectangle_contains(x, y, rect):
    return rect[0][0] < x < rect[2][0] and rect[0][1] < y < rect[2][1]


# Ring winding is intentionally identical. Include an island inside the hole
# and a separate island too narrow to hit the regular 1 mm rows.
rings = [ring(0, 0, 12, 10), ring(3, 2, 6, 6), ring(5, 4, 2, 2), ring(15, 3, .1, .1)]
for vertical in (False, True):
    paths = hatch_strokes(rings, 1., vertical)
    assert any(x > 15 for stroke in paths for x, y in stroke)
    assert any(rectangle_contains(x, y, rings[2]) for stroke in paths for x, y in stroke)
    for stroke in paths:
        for a, b in zip(stroke, stroke[1:]):
            for i in range(101):
                x, y = [u + i*(v-u)/100 for u, v in zip(a, b)]
                assert sum(rectangle_contains(x, y, r) for r in rings) % 2 == 1


def check_strokes(plan):
    ids = []
    total = 0.
    for stroke_id, targets in groupby(plan.targets, lambda t: t.contour):
        ids.append(stroke_id)
        stroke = list(targets)
        assert stroke[0].phase == "travel" and stroke[1].phase == "approach"
        assert stroke[-1].phase == "retract"
        for upper, lower in [(stroke[0], stroke[1]), (stroke[-1], stroke[-2])]:
            assert upper.xyz[:2] == lower.xyz[:2]
            assert math.isclose(upper.xyz[2] - lower.xyz[2], TRAVEL)
        if stroke[0].kind == "infill":
            constant_axis = stroke[0].layer % 2
            assert stroke[1].xyz[constant_axis] == stroke[2].xyz[constant_axis]
        else:
            assert stroke[1].xyz == stroke[-2].xyz
        for a, b in zip(stroke[1:], stroke[2:-1]):
            assert b.phase == "trace" and a.kind == b.kind
            total += math.dist(a.xyz, b.xyz)
    assert ids == list(range(1, plan.strokes + 1))
    assert math.isclose(plan.length_m, total)


filled = slice_job("square", mode="infill", spacing_mm=5.)
assert filled.contours == filled.infill_strokes == 1
assert math.isclose(filled.contour_length_m, square.length_m)
check_strokes(filled)
for bad in [dict(layer_mm=0.), dict(spacing_mm=math.nan), dict(mode="unknown")]:
    try:
        slice_job("square", **bad)
    except ValueError:
        continue
    raise AssertionError(f"Accepted invalid settings: {bad}")
print("Infill respects holes, nested islands, stroke IDs and raised transfers")

for filename in sys.argv[1:]:
    plan = slice_job(filename, mode="infill")
    check_strokes(plan)
    print(f"{Path(filename).name}: {len(plan.heights_mm)} layers, {plan.contours} contours, "
          f"{plan.infill_strokes} hatch strokes, {plan.length_m:.5f} m")
