"""Build a metric nearest-plane index for an imported site, in bounded memory."""

import numpy as np
from scipy import ndimage as nd
from scipy.spatial import cKDTree


def write_index(folder, locations, shape, cell):
    """Exact truncated 3-D EDT with bounded scratch space.

    Store only the original occupied plane cells that fall into each slab.
    Squared integral distances allow both the nearest-plane limit and the
    quantized score table to be evaluated without a float64 distance volume.
    """
    w, h, d = map(int, shape)
    plane_size = w * h
    depth = min(28, max(1, 1_500_000 // plane_size))
    halo = max(6, int(np.ceil(0.515 / cell)))
    bins = np.arange(halo * halo + 1)
    lut = np.rint(255.0 * np.exp(-0.5 * bins * (cell / 0.145) ** 2)).astype(np.uint8)
    if lut[-1] != 0:
        raise ValueError("invalid distance truncation")
    with (folder / "nearest.bin").open("wb") as nearest, (folder / "scores.bin").open("wb") as scores:
        for start in range(0, d, depth):
            end = min(d, start + depth)
            first = max(0, start - halo)
            last = min(d, end + halo)
            block = np.full((last - first, h, w), -1, dtype="<i4")
            i, j = np.searchsorted(locations, [first * plane_size, last * plane_size])
            take = slice(start - first, end - first)
            if i == j:
                block[take].tofile(nearest)
                np.zeros_like(block[take], dtype="u1").tofile(scores)
                continue
            block.flat[locations[i:j] - first * plane_size] = np.arange(i, j, dtype=np.int32)
            nn = nd.distance_transform_edt(block < 0, return_indices=True, return_distances=False)
            nn = nn[:, take]
            hits = block[tuple(nn)]
            squared = np.zeros_like(hits)
            for axis, (low, high) in enumerate(((start - first, end - first), (0, h), (0, w))):
                view = [1, 1, 1]
                view[axis] = -1
                diff = nn[axis] - np.arange(low, high, dtype=np.int32).reshape(view)
                squared += np.square(diff, out=diff)
            hits[squared > 36] = -1
            hits.tofile(nearest)
            np.minimum(squared, halo * halo, out=squared)
            lut[squared].tofile(scores)
            del nn, block, hits, squared, diff


def surfaces(folder, points, origin, extent, neighbors=14):
    """Use the supplied grid extent and observed heights, never field dimensions.

    The truncation of the distance field is exact for the published types.
    Planes further than six cells are invalid, and uint8 correlation scores
    round to zero past 0.515 m. The slab halo covers both cutoffs.
    """
    cell = 0.08
    zmin, zmax = np.quantile(points[:, 2], [0.0005, 0.9995])
    low = np.r_[origin - 0.48, min(-0.40, zmin - 0.16)]
    high = np.r_[origin + extent + 0.48, max(0.80, zmax + 0.16)]
    base = np.floor(low / cell) * cell
    shape = np.ceil((high - base) / cell).astype(int)
    if (shape < 1).any() or (shape > 1000).any() or np.prod(shape) > 50_000_000:
        raise ValueError(f"Site volume beyond the localizer's limits {shape}")
    idx = np.floor((points - base) / cell).astype(np.int64)
    use = ((idx >= 0) & (idx < shape)).all(axis=1)
    selected = points[use]
    if len(selected) < neighbors:
        raise ValueError("Too little in-bounds geometry")
    flat = np.ravel_multi_index(idx[use].T[::-1], shape[::-1])
    locations, ids = np.unique(flat, return_inverse=True)
    if len(locations) > 2_000_000:
        raise ValueError("More than two million surface voxels")
    centers = np.stack([np.bincount(ids, v) for v in selected.T], axis=1)
    centers /= np.bincount(ids)[:, None]
    tree = cKDTree(selected)
    planes = np.empty((len(centers), 7), dtype="<f4")
    for start in range(0, len(planes), 16000):
        subset = centers[start : start + 16000]
        _, index = tree.query(subset, k=neighbors, workers=3)
        window = selected[index].astype(float)
        window -= window.mean(axis=1, keepdims=True)
        eigen, axes = np.linalg.eigh(window.transpose(0, 2, 1) @ window)
        quality = np.clip(1.0 - 3.5 * eigen[:, 0] / np.maximum(eigen[:, 1], 1.0e-8), 0.04, 1.0)
        planes[start : start + len(subset)] = np.column_stack((subset, axes[:, :, 0], quality))
    del tree, selected, idx, ids, flat, window, index, centers
    planes.tofile(folder / "planes.bin")
    write_index(folder, locations, shape, cell)
    return dict(
        origin=base.tolist(),
        size=shape.tolist(),
        resolution=cell,
        count=len(planes),
        neighbors=neighbors,
        included=int(use.sum()),
        observed=len(planes),
        interpolated=0,
        span=0,
        outside=int((~use).sum()),
    )
