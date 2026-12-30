"""Fuse sealed manual keyframes, then build a fresh, prior-free navigation map."""
import argparse
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from slam_frontend import voxel_ids
from slam_loop import optimize


def load_frames(path):
    with np.load(path, allow_pickle=False) as data:
        times, poses, points, offsets = [data[k] for k in ("times", "poses", "points", "offsets")]
    n = len(times)
    if (times.shape != (n,) or n < 4 or n > 2000 or poses.shape != (n, 4, 4) or
            offsets.shape != (n+1,) or offsets.dtype.kind not in 'iu' or
            offsets[0] != 0 or offsets[-1] != len(points) or
            points.shape != (len(points), 3) or not np.all(np.diff(offsets) >= 100) or
            not np.all(np.diff(times) > 0) or
            not all(np.isfinite(a).all() for a in (points, poses, times))):
        raise ValueError("invalid or incomplete manual survey")
    return times, poses, [points[a:b] for a,b in zip(offsets[:-1], offsets[1:])]


def fuse(poses, clouds, pitch=.035):
    """One vote per occupied voxel per keyframe. Drop one-off returns."""
    keys, sums = np.array([], dtype=np.int64), np.empty((0, 4))
    for start in range(0, len(clouds), 60):
        labels, rows = [keys], [sums]
        for pose, cloud in zip(poses[start:start+60], clouds[start:start+60]):
            # Also mask chassis echoes in previously recorded keyframes.
            cloud = cloud[np.sum(cloud[:, :2]**2, axis=1) > .415**2]
            if not len(cloud):
                continue
            world = cloud @ pose[:3, :3].T + pose[:3, 3]
            ids, inv = np.unique(voxel_ids(world, pitch), return_inverse=True)
            means = np.stack([np.bincount(inv, v)/np.bincount(inv) for v in world.T], axis=1)
            labels.append(ids)
            rows.append(np.column_stack((means, np.ones(len(ids)))))
        keys, inv = np.unique(np.concatenate(labels), return_inverse=True)
        sums = np.stack([np.bincount(inv, v) for v in np.vstack(rows).T], axis=1)
    sums = sums[sums[:, 3] >= 2]
    sums[:, :3] /= sums[:, 3:4]
    return sums.astype('<f4')


def trajectory(times, poses):
    return np.column_stack([times, poses[:, :3, 3], np.arctan2(poses[:, 1, 0], poses[:, 0, 0])])


def gravity_alignment(times, poses, samples):
    """Remove interpolated tilt drift using gravity measured at complete stops."""
    if (samples.ndim != 2 or samples.shape[1] != 3 or not np.isfinite(samples).all()
            or np.any(np.diff(samples[:, 0]) <= 0)):
        raise ValueError("invalid gravity observations")
    rests = []
    for group in np.split(samples, np.flatnonzero(np.diff(samples[:, 0]) > .22)+1):
        if len(group) < 3:
            continue
        centre = np.median(group, axis=0)
        deviation = np.linalg.norm(group[:, 1:]-centre[1:], axis=1)
        if np.linalg.norm(centre[1:]) < .05 and np.median(deviation) < .004:
            rests.append(centre)
    if len(rests) < 2:
        return poses, []
    anchors = np.array(rests)
    tilt = np.zeros((len(times), 3))
    for col in (0, 1):
        tilt[:, col] = np.interp(times, anchors[:, 0], anchors[:, col+1])
    # Each relative translation lives in the old (drifting) frame. Rotate
    # the increments instead of rotating distant poses about the global origin.
    increments = np.diff(poses[:, :3, 3], axis=0)
    midpoint = Rotation.from_rotvec(.5*(tilt[1:]+tilt[:-1]))
    result = poses.copy()
    result[1:, :3, 3] = poses[0, :3, 3] + np.cumsum(midpoint.apply(increments), axis=0)
    result[:, :3, :3] = Rotation.from_rotvec(tilt).as_matrix() @ poses[:, :3, :3]
    return result, anchors.tolist()


def reconstruct(folder):
    """Re-check all loops and fuse sealed frames before either platform export."""
    from slam_export import digest
    frames = folder/"frames.npz"
    times, poses, clouds = load_frames(frames)
    with np.load(frames, allow_pickle=False) as data:
        observations = data.get("gravity", np.empty((0, 3)))
    aligned, rests = gravity_alignment(times, poses, observations)
    corrected, report = optimize(aligned, clouds)
    report["gravity_anchors"] = rests
    before, after = trajectory(times, poses), trajectory(times, corrected)
    with np.load(frames, allow_pickle=False) as data:
        if 'track' in data:
            # Interpolate only the graph correction, retaining each measured pose.
            track = data['track']
            delta = after[:, 1:]-before[:, 1:]
            delta[:, 3] = np.unwrap(delta[:, 3])
            before, after = track, track.copy()
            for col in range(4):
                after[:, col+1] += np.interp(track[:, 0], times, delta[:, col])
    for name, path in [('odometry', before), ('trajectory', after)]:
        np.savetxt(folder/(name+'.csv'), path, delimiter=',', header='t,x,y,z,yaw',
                   comments='', fmt='%.9f')
    cloud = fuse(corrected, clouds)
    np.save(folder/"points.npy", cloud)
    report["frames_sha256"] = digest(frames)
    report["outputs"] = {name: digest(folder/name) for name in ("trajectory.csv", "points.npy")}
    if (folder/"legacy.json").exists():
        report["legacy_sha256"] = digest(folder/"legacy.json")
    report.update(keyframes=len(times), seconds=float(times[-1]-times[0]), points=len(cloud))
    (folder/"mapping.json").write_text(json.dumps(report, indent=2, allow_nan=False)+'\n')
    print(f"{len(poses)} keyframes, {len(report['stations'])} stations, "
          f"{report['accepted']} loop closures, {len(cloud)} persistent voxels", flush=True)
    return report, corrected


def finish(folder, dest):
    if dest.exists() or dest.is_symlink():
        raise FileExistsError(f"map {dest} already exists, use a fresh name")
    report, _ = reconstruct(folder)
    from slam_export import export
    meta = export(folder, dest)
    print(f"{dest} {meta['coverage']}", flush=True)
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("dest", type=Path)
    args = parser.parse_args()
    finish(args.folder, args.dest)
