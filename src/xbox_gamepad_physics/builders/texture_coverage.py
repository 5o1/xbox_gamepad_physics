"""Triangle coverage in texture coordinates shared by asset builders."""
import numpy as np


def covered_texels(tri, width, height):
    """Exact triangle-square SAT up to float64 roundoff, including touching."""
    tri = tri.astype(np.float64) * [width, height]
    lower = np.floor(tri.min(axis=0)).astype(int)-1
    upper = np.ceil(tri.max(axis=0)).astype(int)
    x, y = np.meshgrid(np.arange(lower[0], upper[0]+1), np.arange(lower[1], upper[1]+1))
    x, y = x.ravel(), y.ravel()
    centers = np.column_stack((x+.5, y+.5))
    keep = np.ones(len(x), dtype=bool)
    axes = [np.array([1., 0.]), np.array([0., 1.])]
    edges = np.roll(tri, -1, axis=0)-tri
    axes += [np.array([-edge[1], edge[0]]) for edge in edges if np.any(edge)]
    for axis in axes:
        projected = tri @ axis
        box = centers @ axis
        radius = .5*np.abs(axis).sum()
        keep &= (box+radius >= projected.min()-1e-9) & (box-radius <= projected.max()+1e-9)
    return x[keep], y[keep]
