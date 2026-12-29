"""Separate low foreground with no structural support from a surveyed static map.

The training game may include vehicles which remain stationary throughout the
visit.  Temporal persistence alone cannot qualify them as localization surfaces.
This module never changes the live obstacle layer or opens a previously blocked
cell. It classifies repeated voxels using the same rough prior as the survey.
"""
import numpy as np
from scipy import ndimage as nd


def low_foreground(points, prior, origin, resolution):
    """Return a per-voxel exclusion mask and a grid of affected locations.

    Above gently varying, open support, keep mapped structures, long connected
    rails, and low bases connected to several higher returns. Short isolated
    objects may be either a parked vehicle or a low block. They belong in the
    local obstacle layer when encountered, not in the permanent reference.
    """
    ground, roof, slope, blocked = prior.transpose(2, 0, 1)
    h, w = ground.shape
    ix, iy = np.floor((points[:, :2] - origin) / resolution).astype(int).T
    idx = np.flatnonzero((ix >= 0) & (iy >= 0) & (ix < w) & (iy < h))
    x, y = ix[idx], iy[idx]
    dz = points[idx, 2] - ground[y, x]
    guard = (blocked > 0) | (roof < 0.46) | (slope > 0.12)
    interior = nd.distance_transform_edt(~guard) * resolution > 0.14
    low = (dz > 0.042) & (dz < 0.46) & interior[y, x]
    upper = (dz >= 0.46) & (dz < 1.5)
    seed = np.zeros((h, w), bool)
    tall = np.zeros_like(seed)
    seed[y[low], x[low]] = True
    tall[y[upper], x[upper]] = True
    tall_near = nd.uniform_filter(tall.astype(float), 7) * 49 >= 2.9
    # Bridge sparse observations within 15 cm without merging opposite sides
    # of a lane. Measure extent on the original cells, before dilation.
    thick = nd.binary_dilation(seed, np.ones((3, 3)), iterations=max(1, round(0.05 / resolution)))
    labels, count = nd.label(thick, np.ones((3, 3)))
    size = np.bincount(labels[y[low], x[low]], minlength=count + 1)
    peaks = np.zeros(count + 1)
    np.maximum.at(peaks, labels[y[low], x[low]], dz[low])
    candidates = (size > 0) & (peaks > 0.082)
    candidates[np.unique(labels[tall_near])] = False
    for i, bounds in enumerate(nd.find_objects(labels * seed), 1):
        if not candidates[i] or not bounds:
            continue
        # Two passing vehicles can be one connected component. Overall
        # length alone would turn them into a permanent barricade. Reserve
        # the long-object exception for a narrow rail or a large platform.
        patch = (labels[bounds] == i) & seed[bounds]
        xy = np.argwhere(patch) * resolution
        if len(xy) < 3:
            continue
        centred = xy - xy.mean(axis=0)
        _, axes = np.linalg.eigh(centred.T @ centred)
        width, length = np.ptp(centred @ axes, axis=0) + resolution
        if length > 2.1 or (length > 1.15 and width < 0.24):
            candidates[i] = False
    uncertain = candidates[labels] & seed
    drop = np.zeros(len(points), bool)
    drop[idx] = low & uncertain[y, x]
    return drop, uncertain
