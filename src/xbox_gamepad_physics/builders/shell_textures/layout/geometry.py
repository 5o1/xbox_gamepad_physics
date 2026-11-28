"""UV raster and exact positive-area triangle intersection primitives."""
from collections import defaultdict
import numpy as np


def raster(triangles, shape=(2048, 2048)):
    height, width = shape
    mask = np.zeros((height, width), bool)
    for points in triangles:
        a, b, c = points
        denominator = np.cross(b-a, c-a)
        low = np.maximum(0, np.floor(points.min(0)-.5).astype(int))
        high = np.minimum([width-1, height-1], np.ceil(points.max(0)-.5).astype(int))
        if np.any(high < low) or abs(float(denominator)) < 1e-10:
            continue
        x, y = np.meshgrid(np.arange(low[0], high[0]+1)+.5,
                           np.arange(low[1], high[1]+1)+.5)
        dx, dy = x-a[0], y-a[1]
        first = (dx*(c[1]-a[1])-dy*(c[0]-a[0]))/denominator
        second = ((b[0]-a[0])*dy-(b[1]-a[1])*dx)/denominator
        good = (first >= -1e-9) & (second >= -1e-9) & (first+second <= 1+1e-9)
        mask[low[1]:high[1]+1, low[0]:high[0]+1] |= good
    return mask


def strict_overlap(a, b):
    """Separating axes with exact integer projections; shared edges are disjoint."""
    a = [tuple(map(int, point)) for point in a]
    b = [tuple(map(int, point)) for point in b]
    for triangle in (a, b):
        p, q, r = triangle
        if (q[0]-p[0])*(r[1]-p[1])-(q[1]-p[1])*(r[0]-p[0]) == 0:
            return False
    for triangle in (a, b):
        for j in range(3):
            dx = triangle[(j+1) % 3][0]-triangle[j][0]
            dy = triangle[(j+1) % 3][1]-triangle[j][1]
            nx, ny = -dy, dx
            if nx == ny == 0:
                continue
            pa = [nx*x+ny*y for x, y in a]
            pb = [nx*x+ny*y for x, y in b]
            if max(pa) <= min(pb) or max(pb) <= min(pa):
                return False
    return True


def overlap_pairs(uv, triangles, size=2048):
    """Return every positive-area intersection of the actual stored float32 UVs."""
    uv = np.asarray(uv, np.float32).astype(float)
    if not np.isfinite(uv).all():
        raise ValueError('UV coordinates must be finite')
    # Every in-atlas float32 in the prototype is exactly on this grid. General
    # smaller coordinates use a larger power-of-two grid rather than rounding.
    grid = 2**30
    while not np.array_equal(np.rint(uv*grid)/grid, uv):
        grid *= 2
        if grid > 2**149:
            raise ValueError('UVs are not finite float32 values')
    integer = [[tuple(int(round(float(v)*grid)) for v in p) for p in uv[t]]
               for t in triangles]
    points = uv[triangles]*size
    bins = defaultdict(list)
    for i, values in enumerate(points):
        low = np.floor(values.min(0)/64).astype(int)
        high = np.floor(values.max(0)/64).astype(int)
        for x in range(low[0], high[0]+1):
            for y in range(low[1], high[1]+1):
                bins[x, y].append(i)
    candidates = set()
    for rows in bins.values():
        for j, a in enumerate(rows):
            for b in rows[j+1:]:
                candidates.add((min(a, b), max(a, b)))
    pairs = []
    for a, b in sorted(candidates):
        if np.any(points[a].max(0) < points[b].min(0)) or np.any(points[b].max(0) < points[a].min(0)):
            continue
        if strict_overlap(integer[a], integer[b]):
            pairs.append((a, b))
    return pairs
