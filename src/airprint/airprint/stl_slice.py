"""Read STL coordinates, fit a part to the tracing volume and slice its perimeters."""

from collections import defaultdict
from math import ceil, dist, isfinite
from pathlib import Path
import struct


def read_stl(path):
    data = Path(path).read_bytes()
    if len(data) >= 84 and 84 + 50 * struct.unpack_from("<I", data, 80)[0] == len(data):
        triangles = [
            (row[3:6], row[6:9], row[9:12])
            for row in struct.iter_unpack("<12fH", memoryview(data)[84:])
        ]
    else:
        text = data.decode("ascii")
        vertices = []
        triangles = []
        for line in text.splitlines():
            words = line.lower().split()
            if words[:1] == ["vertex"]:
                if len(words) != 4:
                    raise ValueError("Invalid ASCII STL vertex")
                vertices.append(tuple(map(float, words[1:])))
            elif words[:1] == ["endfacet"]:
                if len(vertices) != 3:
                    raise ValueError("Each STL facet must have three vertices")
                triangles.append(tuple(vertices))
                vertices = []
        if vertices:
            raise ValueError("Unterminated STL facet")
    if not triangles or not all(isfinite(x) for t in triangles for v in t for x in v):
        raise ValueError("The STL needs triangles with finite coordinates")
    return triangles


def fit_part(triangles, unit_mm, limits):
    axes = list(zip(*(v for tri in triangles for v in tri)))
    low, high = [min(a) for a in axes], [max(a) for a in axes]
    dimensions = [(b - a) * unit_mm for a, b in zip(low, high)]
    if min(dimensions) <= 0 or not all(map(isfinite, dimensions)):
        raise ValueError("The STL must have a finite, positive extent on all three axes")
    if not all(isfinite(v) and v > 0 for v in limits):
        raise ValueError("The fit dimensions must be positive and finite")
    scale = min(1.0, *(limit / size for limit, size in zip(limits, dimensions)))
    origin = [(low[0] + high[0]) / 2, (low[1] + high[1]) / 2, low[2]]
    fitted = [
        [tuple((p[i] - origin[i]) * unit_mm * scale for i in range(3)) for p in triangle]
        for triangle in triangles
    ]
    return fitted, dimensions, scale


def simplify_loop(points):
    """Remove the straight-through intersections introduced by face triangulation."""
    corners = []
    for i, p in enumerate(points):
        a, b = points[i-1], points[(i+1) % len(points)]
        u = (p[0]-a[0], p[1]-a[1])
        v = (b[0]-p[0], b[1]-p[1])
        cross = abs(u[0]*v[1] - u[1]*v[0])
        if u[0]*v[0] + u[1]*v[1] <= 0 or cross > 1e-6 * dist(a, b):
            corners.append(p)
    if len(corners) < 3:
        raise ValueError("Degenerate cross-section")
    return corners + corners[:1]


def slice_loops(triangles, z):
    """Intersect triangles, stitch segments into closed loops, and preserve holes."""
    graph = defaultdict(set)
    for triangle in triangles:
        if all(abs(p[2] - z) < 1e-9 for p in triangle):
            raise ValueError("The slice coincides with a face. Choose a nearby layer.")
        hits = []
        for a, b in zip(triangle, triangle[1:] + triangle[:1]):
            if (a[2] <= z) != (b[2] <= z):
                t = (z - a[2]) / (b[2] - a[2])
                hits.append(tuple(round(a[i] + t*(b[i] - a[i]), 6) for i in (0, 1)))
        if len(hits) == 2 and hits[0] != hits[1]:
            a, b = hits
            if b in graph[a]:
                raise ValueError("Overlapping slice segments. Check the mesh or change the layer.")
            graph[a].add(b)
            graph[b].add(a)
    if not graph or any(len(neighbors) != 2 for neighbors in graph.values()):
        raise ValueError("The layer must have closed, unbranched contours")
    loops = []
    remaining = set(graph)
    for start in sorted(graph):
        if start not in remaining:
            continue
        points = [start]
        remaining.remove(start)
        current = min(graph[start])
        while current != start:
            remaining.remove(current)
            following, = graph[current] - {points[-1]}
            points.append(current)
            current = following
        loops.append(simplify_loop(points))
    return loops


def _cross(a, b, p):
    return (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0])


def _touches_boundary(a, b, edges):
    """Test a connector between interior points for a boundary crossing or touch."""
    left, right = sorted((a[0], b[0]))
    bottom, top = sorted((a[1], b[1]))
    for c, d in edges:
        if max(c[0], d[0]) < left or min(c[0], d[0]) > right:
            continue
        if max(c[1], d[1]) < bottom or min(c[1], d[1]) > top:
            continue
        if _cross(a, b, c) * _cross(a, b, d) <= 0 and _cross(c, d, a) * _cross(c, d, b) <= 0:
            return True
    return False


def hatch_strokes(loops, spacing_mm, vertical=False):
    """Clip parallel rows to all rings by even–odd parity and join safe turns."""
    if not isfinite(spacing_mm) or spacing_mm <= 0:
        raise ValueError("Hatch spacing must be finite and positive")
    if vertical:
        loops = [[(y, x) for x, y in loop] for loop in loops]
    edges = [(a, b) for loop in loops for a, b in zip(loop, loop[1:])]
    levels = {p[1] for loop in loops for p in loop}
    low, high = min(levels), max(levels)
    n = max(1, ceil((high - low - 1e-6) / spacing_mm))
    rows = [(low + high + (2 * i - n + 1) * spacing_mm) / 2 for i in range(n)]
    # A narrow disconnected island can fit entirely between the regular rows.
    for loop in loops:
        ys = [y for _, y in loop]
        bottom, top = min(ys), max(ys)
        if not any(bottom < y < top for y in rows):
            rows.append((bottom + top) / 2)

    strokes = []
    active = []
    for index, y in enumerate(sorted(rows)):
        if y in levels:
            # Avoid coincident horizontal edges and tangencies at a vertex.
            y += min(1e-5, (min(v for v in levels if v > y) - y) / 2)
        hits = sorted(
            a[0] + (y - a[1]) * (b[0] - a[0]) / (b[1] - a[1])
            for a, b in edges if (a[1] <= y) != (b[1] <= y)
        )
        if len(hits) % 2:
            raise ValueError("Unpaired hatch intersection")
        spans = []
        for left, right in zip(hits[::2], hits[1::2]):
            if right - left <= 1e-6:
                continue
            # Keep both endpoints inside the perimeter, including on thin ribs.
            inset = min(0.2 * spacing_mm, (right - left) / 4)
            span = [(left + inset, y), (right - inset, y)]
            spans.append(span[::-1] if index % 2 else span)

        # Prefer short connections between consecutive rows. A new stroke
        # causes a raised transfer whenever a straight connector crosses air.
        candidates = sorted(
            (dist(path[-1], span[end]), i, j, end)
            for i, path in enumerate(active)
            for j, span in enumerate(spans)
            for end in (0, 1)
        )
        extended = set()
        next_row = {}
        for gap, i, j, end in candidates:
            if gap > 4 * spacing_mm:
                break
            if i in extended or j in next_row:
                continue
            if _touches_boundary(active[i][-1], spans[j][end], edges):
                continue
            active[i].extend(spans[j] if end == 0 else spans[j][::-1])
            extended.add(i)
            next_row[j] = active[i]
        for j, span in enumerate(spans):
            if j not in next_row:
                strokes.append(span)
                next_row[j] = span
        active = [next_row[j] for j in range(len(spans))]

    if vertical:
        return [[(y, x) for x, y in stroke] for stroke in strokes]
    return strokes


def box(low, high):
    x, y, z = low
    X, Y, Z = high
    v = [(x,y,z), (X,y,z), (X,Y,z), (x,Y,z), (x,y,Z), (X,y,Z), (X,Y,Z), (x,Y,Z)]
    faces = [(0,3,2,1), (4,5,6,7), (0,1,5,4), (1,2,6,5), (2,3,7,6), (3,0,4,7)]
    return [[v[a],v[b],v[c]] for i,j,k,l in faces for a,b,c in ((i,j,k),(i,k,l))]


def write_stl(path, triangles):
    with Path(path).open("wb") as out:
        out.write(b"UR5 offline simulation, millimetres".ljust(80, b" "))
        out.write(struct.pack("<I", len(triangles)))
        for a, b, c in triangles:
            out.write(struct.pack("<12fH", 0, 0, 0, *a, *b, *c, 0))
