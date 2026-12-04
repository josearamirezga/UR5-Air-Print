"""Audit a binary STL for open edges, inconsistent winding and self-intersections.

This is a separate, exact check for the supplied clip. A zero-area triangle with
three distinct collinear vertices can be replaced by splitting its neighbor.
Splitting at the existing middle vertex preserves the represented surface. The
audit never rewrites the input file. --compare-paths checks the default 1 mm
slices and hatch against an independently reread copy of the repaired mesh.
"""
import argparse
from collections import Counter
from fractions import Fraction
from pathlib import Path
import struct
import sys
from tempfile import TemporaryDirectory


def subtract(x, y):
    return tuple(a - b for a, b in zip(x, y))


def dot(x, y):
    return sum(a * b for a, b in zip(x, y))


def cross(x, y):
    return (x[1] * y[2] - x[2] * y[1],
            x[2] * y[0] - x[0] * y[2],
            x[0] * y[1] - x[1] * y[0])


def normal(triangle):
    a, b, c = triangle
    return cross(subtract(b, a), subtract(c, a))


def turn(a, b, point):
    return ((b[0] - a[0]) * (point[1] - a[1])
            - (b[1] - a[1]) * (point[0] - a[0]))


def coplanar_overlap(a, b, plane_normal):
    """Clip a against b in a nondegenerate projection of their common plane."""
    axis = max(range(3), key=lambda i: abs(plane_normal[i]))
    polygon, clip = ([p[:axis] + p[axis + 1:] for p in tri] for tri in (a, b))
    shared = set(polygon).intersection(clip)
    if turn(*clip) < 0:
        clip.reverse()
    for i, end in enumerate(clip):
        start = clip[i - 1]
        kept = []
        for j, point in enumerate(polygon):
            previous = polygon[j - 1]
            x, y = turn(start, end, previous), turn(start, end, point)
            if x * y < 0:
                kept.append(tuple(Fraction(x * s - y * t, x - y)
                                  for s, t in zip(point, previous)))
            if y >= 0:
                kept.append(point)
        polygon = kept
    return any(point not in shared for point in polygon)


def intersection_interval(triangle, distances, axis):
    """Project a triangle's intersection with a plane onto the given axis."""
    points = []
    for i, point in enumerate(triangle):
        if distances[i] == 0:
            points.append(point[axis])
        before, after = distances[i - 1], distances[i]
        if before * after < 0:
            numerator = before * point[axis] - after * triangle[i - 1][axis]
            points.append(Fraction(numerator, before - after))
    return min(points), max(points)


def intersects(a, b, normal_a, normal_b):
    """Test for overlap beyond a common vertex or edge."""
    shared = set(a).intersection(b)
    if len(shared) == 3:
        return True
    distances_a = [dot(subtract(p, b[0]), normal_b) for p in a]
    distances_b = [dot(subtract(p, a[0]), normal_a) for p in b]
    if any(min(d) > 0 or max(d) < 0 for d in (distances_a, distances_b)):
        return False
    if not any(distances_a):
        return coplanar_overlap(a, b, normal_a)
    if len(shared) == 2:
        return False

    direction = cross(normal_a, normal_b)
    axis = max(range(3), key=lambda i: abs(direction[i]))
    a_min, a_max = intersection_interval(a, distances_a, axis)
    b_min, b_max = intersection_interval(b, distances_b, axis)
    low, high = max(a_min, b_min), min(a_max, b_max)
    if low == high and shared and next(iter(shared))[axis] == low:
        return False
    return low <= high


def split_zero_area(faces):
    """Split a long edge at the collinear vertex and preserve triangle winding."""
    split = []
    for i, triangle in enumerate(faces):
        if any(normal(triangle)):
            continue
        left, middle, right = sorted(triangle)
        if left == middle or middle == right:
            raise ValueError(f"Coincident vertices on face {i}")
        adjacent = [(j, t) for j, t in enumerate(faces)
                    if j != i and left in t and right in t]
        if len(adjacent) != 1:
            raise ValueError(f"Non-manifold edge on face {i}")
        j, neighbor = adjacent[0]
        k = next(k for k, v in enumerate(neighbor) if v not in (left, right))
        apex, a, b = neighbor[k], neighbor[(k + 1) % 3], neighbor[(k + 2) % 3]
        faces[j] = [apex, a, middle]
        faces[i] = [apex, middle, b]
        split.append(i)
    return split


def audit(path):
    data = path.read_bytes()
    if len(data) < 84:
        raise ValueError("Incomplete binary STL header")
    count = struct.unpack_from("<I", data, 80)[0]
    if len(data) != 84 + 50 * count or not count:
        raise ValueError("Expected a nonempty binary STL")
    triangles = [(r[3:6], r[6:9], r[9:12])
                 for r in struct.iter_unpack("<12fH", data[84:])]
    vertices = {v for triangle in triangles for v in triangle}
    # The largest binary denominator maps all input coordinates to exact integers.
    scale = max(value.as_integer_ratio()[1] for v in vertices for value in v)
    points = {v: tuple(int(value * scale) for value in v) for v in vertices}
    faces = [[points[v] for v in triangle] for triangle in triangles]
    repairs = split_zero_area(faces)
    edges = Counter()
    bounds = []
    for index, triangle in enumerate(faces):
        plane_normal = normal(triangle)
        if not any(plane_normal):
            raise ValueError(f"Unresolved collinear geometry at face {index}")
        for i, point in enumerate(triangle):
            edges[triangle[i - 1], point] += 1
        low = tuple(map(min, zip(*triangle)))
        high = tuple(map(max, zip(*triangle)))
        bounds.append((low, high, index, triangle, plane_normal))
    if any(n != 1 or edges[b, a] != 1 for (a, b), n in edges.items()):
        raise ValueError("Open, non-manifold or inconsistently oriented edge")

    active = []
    checked = 0
    for item in sorted(bounds):
        low, high, index, triangle, plane_normal = item
        active = [old for old in active if old[1][0] >= low[0]]
        for start, end, j, other, other_normal in active:
            if any(end[i] < low[i] or start[i] > high[i] for i in (1, 2)):
                continue
            checked += 1
            if intersects(triangle, other, plane_normal, other_normal):
                raise ValueError(f"Self-intersection between faces {index} and {j}")
        active.append(item)
    print(f"Retriangulated collinear faces (zero-based) {repairs} in memory.")
    print(f"{len(vertices)} vertices, {len(edges)//2} closed oriented edges, {count} faces.")
    print(f"Checked {checked} pairs with overlapping bounds. No self-intersections.")
    return [[tuple(x / scale for x in p) for p in tri] for tri in faces]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("stl", type=Path)
    parser.add_argument("--compare-paths", action="store_true")
    args = parser.parse_args()
    repaired = audit(args.stl)
    if args.compare_paths:
        sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src" / "airprint"))
        from airprint.stl_slice import write_stl
        from airprint.toolpath import slice_job
        with TemporaryDirectory() as folder:
            copy = Path(folder) / "retriangulated.stl"
            write_stl(copy, repaired)
            original = slice_job(args.stl, mode="infill")
            if original != slice_job(copy, mode="infill"):
                raise ValueError("Sliced paths differ after retriangulation")
            print(f"Identical plans, {len(original.targets)} targets each.")


if __name__ == "__main__":
    main()
