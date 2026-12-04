"""Geometry is in metres in the workpiece frame. Screen controls accept STL units."""
from dataclasses import dataclass
from pathlib import Path
import math
from .stl_slice import read_stl, fit_part, slice_loops, box, hatch_strokes

UNITS = {"mm": 1., "cm": 10., "m": 1000., "in": 25.4}
TRAVEL = .035
SPEED = .035
PATTERNS = {"Contours only": "contours", "Contours + infill": "infill"}


@dataclass(frozen=True)
class Target:
    xyz: tuple
    phase: str
    layer: int
    contour: int
    kind: str = "contour"


@dataclass
class PathPlan:
    targets: list
    heights_mm: list
    adjustments_mm: list
    dimensions_mm: list
    scale: float
    contours: int
    length_m: float
    infill_strokes: int = 0
    infill_length_m: float = 0.
    mode: str = "contours"
    layer_mm: float = 1.
    spacing_mm: float = 1.

    @property
    def strokes(self):
        return self.contours + self.infill_strokes

    @property
    def contour_length_m(self):
        return self.length_m - self.infill_length_m


def validate_settings(mode, layer_mm, spacing_mm):
    if mode not in PATTERNS.values():
        raise ValueError("Choose contours or infill")
    if not .1 <= layer_mm <= 80:
        raise ValueError("Layer height must be 0.1 to 80 mm")
    if not .1 <= spacing_mm <= 140:
        raise ValueError("Hatch spacing must be 0.1 to 140 mm")


def slice_job(stl, units="mm", mode="contours", layer_mm=1., spacing_mm=1.):
    validate_settings(mode, layer_mm, spacing_mm)
    square = stl == "square"
    triangles = box((0,0,0), (240,240,48)) if square else read_stl(Path(stl))
    triangles, size, scale = fit_part(triangles, UNITS["mm" if square else units], (140,140,80))
    top = size[2]*scale
    heights = [14.] if square else [
        (i * layer_mm + min((i + 1) * layer_mm, top)) / 2
        for i in range(math.ceil(top / layer_mm))
    ]
    targets, offsets = [], []
    counts = {"contour": 0, "infill": 0}
    lengths = {"contour": 0., "infill": 0.}
    for layer, h in enumerate(heights, 1):
        try:
            loops = slice_loops(triangles,h)
            offset = 0.
        except ValueError as error:
            if "coincides with a face" not in str(error):
                raise ValueError(f"Layer {layer} at {h} mm: {error}") from error
            offset = min(.001,(top-h)/2)
            loops = slice_loops(triangles,h+offset)
        offsets.append(offset)
        strokes = [("contour", loop) for loop in loops]
        if mode == "infill":
            hatches = hatch_strokes(loops, spacing_mm, vertical=layer % 2 == 0)
            strokes.extend(("infill", hatch) for hatch in hatches)
        z = (h + offset) / 1000
        for kind, stroke in strokes:
            counts[kind] += 1
            stroke_id = sum(counts.values())
            points = [(x / 1000, y / 1000, z) for x, y in stroke]
            above_start = (*points[0][:2], z + TRAVEL)
            above_end = (*points[-1][:2], z + TRAVEL)
            targets.append(Target(above_start, "travel", layer, stroke_id, kind))
            targets.append(Target(points[0], "approach", layer, stroke_id, kind))
            targets.extend(Target(p, "trace", layer, stroke_id, kind) for p in points[1:])
            targets.append(Target(above_end, "retract", layer, stroke_id, kind))
            lengths[kind] += sum(math.dist(a, b) for a, b in zip(points, points[1:]))
    return PathPlan(targets, heights, offsets, size, scale, counts["contour"], sum(lengths.values()),
                    infill_strokes=counts["infill"], infill_length_m=lengths["infill"],
                    mode=mode, layer_mm=layer_mm, spacing_mm=spacing_mm)
