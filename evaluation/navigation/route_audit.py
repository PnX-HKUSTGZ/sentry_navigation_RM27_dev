"""Offline diagnostics for rolling circuit trials. No input to the navigator."""
import argparse
from collections import Counter
import csv
import json
from pathlib import Path
import re

import numpy as np


def travel(xy):
    """Non-overlapping returns and their length, independent of chassis yaw."""
    if len(xy) < 2:
        return dict(m=0., returns=0, retraced_m=0.)
    s = np.r_[0., np.cumsum(np.linalg.norm(np.diff(xy, axis=0), axis=1))]
    # Compare at 10 cm arc intervals. Ignore small braking/recovery movements.
    arc = np.arange(0., s[-1], .1)
    points = np.column_stack([np.interp(arc, s, x) for x in xy.T])
    count = 0
    distance = 0.
    i = 0
    while i + 30 < len(points):
        gap = np.linalg.norm(points[i+30:] - points[i], axis=1)
        hits = np.flatnonzero(gap <= .50)
        if hits.size:
            j = i + 30 + int(hits[-1])
            count += 1
            distance += arc[j] - arc[i]
            i = j
        else:
            i += 1
    return dict(m=round(float(s[-1]), 2), returns=count, retraced_m=round(distance, 2))


def summarize(folder):
    lines = (folder/'run.log').read_text().splitlines()
    with (folder/'trace.csv').open() as f:
        trace = [r for r in csv.DictReader(f) if r['yaw'] and r['fix'] == '1']
    t = np.array([float(r['t']) for r in trace])
    xy = np.array([[float(r['x']), float(r['y'])] for r in trace])
    laps, tasks = [], []
    active = None
    start = None

    def finish(end, result):
        i, j = np.searchsorted(t, [start, end])
        last, changes = None, 0
        for r in trace[i:j]:
            if r['phase'] == 'CROSS':
                last = None
            if r['phase'] != 'DRIVE':
                continue
            if last is not None and last != r['gate']:
                changes += 1
            last = r['gate']
        gates = active['gates']
        tasks.append(dict(**active, start=start, end=end, seconds=round(end-start, 3),
                          result=result, repeats=len(gates)-len(set(gates)),
                          switches=changes, **travel(xy[i:j])))

    for index, line in enumerate(lines):
        if line.startswith('SHUTTLES READY '):
            start = float(line.split()[2])
        elif line.startswith('LAP_COMPLETE '):
            laps.append(json.loads(line.split(' ', 1)[1]))
        elif m := re.fullmatch(r'LAP (\d+)\s+(\S+)', line):
            # A settled handoff lacks a PASS timestamp. Do not attribute it
            # to the following task without a measured boundary.
            if active:
                start = None
            active = dict(lap=int(m[1]), task=m[2], gates=[])
        elif active and line.startswith('CLEAR '):
            active['gates'].append(int(line.split()[1]))
        elif active and line.startswith('PASS t='):
            end = float(line.split()[1][2:])
            if start is not None:
                finish(end, 'pass')
            start, active = end, None
        elif active and line.startswith('FAILED '):
            # A monitoring wrapper may keep collecting after a failed
            # action. Its RETRY timestamp separates two distinct goals.
            retry = lines[index+1] if index+1 < len(lines) else ''
            boundary = float(retry.split()[3]) if retry.startswith('RETRY ') else None
            if start is not None and len(t):
                finish(float(t[-1]) if boundary is None else boundary, line)
            start, active = boundary, None
    report = dict(laps=len(laps), missing=[r['missing'] for r in laps],
                  seconds=[r['seconds'] for r in laps],
                  timeouts=sum(line.startswith('FAILED TASK_TIMEOUT') for line in lines),
                  measured_tasks=len(tasks), tasks=tasks)
    for k in ('repeats', 'switches', 'returns', 'retraced_m'):
        report[k] = round(sum(r[k] for r in tasks), 2)
    if (folder/'routes.csv').exists():
        with (folder/'routes.csv').open() as f:
            rows = [r for r in csv.DictReader(f) if r['ms']]
        if rows:
            ms = np.array([float(r['ms']) for r in rows])
            report.update(replans=len(rows), reasons=Counter(r['reason'] for r in rows),
                          plan_ms=dict(mean=ms.mean(), p95=np.percentile(ms, 95), peak=ms.max()))
    if (folder/'score.json').exists():
        pairs = json.loads((folder/'score.json').read_text())['pairs']
        main = [r for r in pairs if r['pair'][0] == 0]
        report.update(overlap_samples=sum(r['overlap_samples'] for r in main),
                      min_gap=min((r['min_gap'] for r in main if r['min_gap'] is not None),
                                  default=None))
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('folder', type=Path)
    print(json.dumps(summarize(parser.parse_args().folder), indent=2, allow_nan=False))
