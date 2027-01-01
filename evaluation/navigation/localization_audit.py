"""Offline audit of a continuous demo. Never publishes or consumes ROS topics."""
import argparse
import csv
import json
import re
from pathlib import Path

import numpy as np


def aligned(rows, truth):
    """Interpolate world -> base_footprint at the filter timestamp, never extrapolate."""
    ref = np.asarray(truth, dtype=float)
    assert np.all(np.diff(ref[:, 0]) > 0)
    pose = np.array([[float(r[k] or 'nan') for k in ('pose_t', 'x', 'y', 'yaw')] for r in rows])
    t = pose[:, 0]
    j = np.clip(np.searchsorted(ref[:, 0], t), 1, len(ref)-1)
    good = ((t >= ref[0, 0]) & (t <= ref[-1, 0]) &
            (ref[j, 0]-ref[j-1, 0] <= .041))
    expected = np.column_stack([np.interp(t, ref[:, 0], value) for value in
                                (ref[:, 1], ref[:, 2], np.unwrap(ref[:, 3]))])
    error = pose[:, 1:] - expected
    error[~good] = np.nan
    error[:, :2] *= 100
    error[:, 2] = np.rad2deg(np.arctan2(np.sin(error[:, 2]), np.cos(error[:, 2])))
    return error


def events(t, ok, start, end, loc, phase):
    """A run ends on the first good tick. Do not count startup or silently close a loss."""
    out = []
    for i in np.flatnonzero(ok[:-1] & ~ok[1:])+1:
        if not start <= t[i] < end:
            continue
        hits = np.flatnonzero(ok[i:] & (t[i:] <= end))
        back = float(t[i+hits[0]]) if len(hits) else None
        out.append(dict(t=float(t[i]), recovered=back, seconds=round((back or end)-t[i], 5),
                        state=loc[i], phase=phase[i]))
    return out


def main(folder):
    log = (folder/'run.log').read_text()
    laps = [json.loads(line.split(' ', 1)[1]) for line in log.splitlines()
            if line.startswith('LAP_COMPLETE ')]
    start = float(re.search(r'SHUTTLES READY ([\d.]+)', log)[1])
    with (folder/'trace.csv').open() as f:
        rows = [r for r in csv.DictReader(f) if r['yaw'] is not None]
    truth = []
    with (folder/'traffic.jsonl').open() as f:
        for line in f:
            if line.startswith('[0,') and line.endswith('\n'):
                sample = json.loads(line)
                if len(sample) == 5:
                    truth.append(sample[1:])
    t = np.array([float(r['t']) for r in rows])
    assert np.all(np.diff(t) >= 0)
    end = laps[-1]['end'] if laps and (laps[-1]['lap']==10 or laps[-1]['missing']) else float(t[-1])
    loc = np.array([r['loc'] for r in rows])
    phase = np.array([r['phase'] for r in rows])
    tracking = loc == 'TRACKING'
    init, fix, trusted = (np.array([r[k]=='1' for r in rows])
                          for k in ('initialized', 'fix', 'trusted'))
    error = aligned(rows, truth)
    xy = np.linalg.norm(error[:, :2], axis=1)
    yaw = np.abs(error[:, 2])
    valid = fix & np.isfinite(xy)
    intervals = {key: events(t, ok, start, end, loc, phase)
                 for key, ok in [('tracking', tracking), ('fix', fix),
                                 ('initialized', init), ('navigation', trusted)]}
    def describe(a, b):
        dt = np.diff(np.clip(t, a, b))
        mask = (t >= a) & (t < b)
        good = mask & valid
        def seconds(flag):
            return round(float(dt[flag[:-1]].sum()), 5)
        def stats(values):
            x = values[good]
            if not len(x):
                return {}
            return dict(mean=float(np.mean(x)), rmse=float(np.sqrt(np.mean(x*x))),
                        p50=float(np.median(x)), p95=float(np.percentile(x, 95)),
                        worst=float(np.max(x)), peak_t=float(t[good][np.argmax(x)]))
        return dict(start=a, end=b, duration=round(b-a, 5), ticks=int(mask.sum()), pairs=int(good.sum()),
                    unmatched=int((mask & fix & ~valid).sum()),
                    states={l: seconds(loc == l) for l in np.unique(loc[mask])},
                    no_fix=seconds(~fix), no_state=seconds(~init), unavailable=seconds(~trusted),
                    losses={k: int(sum(a <= item['t'] < b for item in v)) for k, v in intervals.items()},
                    xy_cm=stats(xy), yaw_deg=stats(yaw),
                    bias_cm=np.mean(error[good, :2], axis=0).tolist() if good.any() else [])
    windows = []
    for a in np.arange(start, end, 30.):
        windows.append(describe(a, min(end, a+30.)))
    # A CLEAR is a verified raise. Inspect both sides of the event, not
    # just the state observed by the dispatcher on that single tick.
    exits = []
    for gate, stamp in re.findall(r'^CLEAR (\d+) t=([\d.]+)', log, re.M):
        stamp = float(stamp)
        i, j, k = np.searchsorted(t,[stamp-.5,stamp,stamp+2.])
        if i==0 or k>=len(t):
            continue
        pose = np.array([[float(r[key] or 'nan') for key in ('x','y','yaw')] for r in rows[j:k]])
        change = np.abs(np.diff(np.unwrap(pose[:, 2])))
        near = np.linalg.norm(pose[:, :2]-pose[0, :2],axis=1) < .10
        moving = np.flatnonzero(~near)
        lead = int(moving[0]) if len(moving) else len(near)
        exits.append(dict(gate=int(gate), t=stamp, tracking=bool(tracking[i:k].all()),
                          fix=bool(fix[i:k].all()), initialized=bool(init[i:k].all()),
                          searches=int(rows[k-1]['searches'])-int(rows[i]['searches']),
                          turn_deg=round(float(np.rad2deg(np.nansum(change[:max(0,lead-1)]))),2),
                          departure_s=round(t[j+lead]-t[j],4) if len(moving) else None))
    out = dict(exits=exits, boot=describe(t[0], start), total=describe(start, end),
               laps=[dict(**lap, metrics=describe(lap['start'],lap['end'])) for lap in laps],
               events=intervals, windows=windows, max_tick_gap=float(np.max(np.diff(t))),
               max_truth_gap=float(np.max(np.diff(np.array(truth)[:, 0]))))
    (folder/'audit.json').write_text(json.dumps(out, indent=2, allow_nan=False))
    with (folder/'errors.csv').open('w') as f:
        writer = csv.writer(f)
        writer.writerow(['t','pose_t','phase','loc','fix','trusted','dx_cm','dy_cm','xy_cm','yaw_deg'])
        for i, r in enumerate(rows):
            if start <= t[i] < end:
                writer.writerow([t[i], r['pose_t'],phase[i],loc[i],int(fix[i]),int(trusted[i]),
                                *np.round([*error[i,:2],xy[i],error[i,2]],5)])
    print(out['total'])


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('folder', type=Path)
    main(parser.parse_args().folder)
