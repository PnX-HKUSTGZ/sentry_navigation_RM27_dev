#!/usr/bin/env python3
"""Restart the complete estimator on independent post-action sensor intervals."""
import argparse
from collections import Counter
import json
import os
from pathlib import Path
import subprocess

import numpy as np

from occlusion import SIDES, conditions
from retrack import ROOT, compare, sha
from priors import names


def route_halves(route, margin):
    """Predeclare one bit per action, including duplicates and unexecuted legs."""
    if not np.isfinite(margin) or margin < 0.:
        raise ValueError("Invalid half-field margin")
    hints = []
    for name, x, *_ in route:
        if not np.isfinite(x):
            raise ValueError("Invalid route coordinate")
        # A target whose acceptance disk reaches the centre line does
        # not justify a side hint, even if the actual stop was far away.
        hints.append((name, -1 if x < -margin else 1 if x > margin else 0))
    return hints


def windows(legs, duration, sides=SIDES, *, declared=None):
    # Selection follows only the declared route and the action schedule.
    # Do not use the endpoint, stop grade, estimated pose or reference to
    # decide whether, when or on which side to attempt a restart.
    # An unhinted field-wide restart needs no names, route geometry,
    # prior position or knowledge of which half the vehicle reached.
    schedule = ({leg: side for side, names in sides.items() for leg in names}
                if sides is not None else None)
    if declared is not None and (schedule is not None or len(legs) > len(declared)):
        raise ValueError("Inconsistent route declarations")
    for i, leg in enumerate(legs):
        if declared is not None and leg['name'] != declared[i][0]:
            raise ValueError("Route and action order disagree")
        if leg.get('status') != 'SUCCEEDED' or (schedule is not None and leg['name'] not in schedule):
            continue
        # Sensor stamps have nanosecond resolution. A floating-point
        # sum such as 137.4 + 0.8 must not admit the next action's scan.
        start = round(leg['finish'], 9)
        stop = round(start + duration, 9)
        if i + 1 < len(legs):
            stop = min(stop, round(legs[i + 1].get('start', stop), 9))
        if not np.isfinite(start + stop) or start < 0. or stop <= start:
            raise ValueError("Invalid post-action interval")
        side = 0 if schedule is None else schedule[leg['name']]
        yield leg['name'], side if declared is None else declared[i][1], start, stop


def grade(rows, start):
    trusted = [r for r in rows if r['trusted'] and 'pose' in r]
    scored = [r for r in trusted if 'error_m' in r]
    first = trusted[0] if trusted else None
    bad = any(r['error_m'] >= .15 or abs(r['yaw_error_deg']) >= 5. for r in scored)
    state = ('rejected' if not trusted else 'incorrect' if bad else
             'unscored' if len(scored) < len(trusted) else 'accurate')
    return dict(state=state, scans=len(rows), full_scans=sum(r['full_scan'] for r in rows),
                input_points=sum(r.get('input_count', 0) for r in rows),
                retained_points=sum(r.get('count', 0) for r in rows),
                acquired=rows[-1]['acquisitions'], reason=rows[-1]['reason'],
                trusted=len(trusted), scored=len(scored),
                first_s=first['t']-start if first else None,
                first_m=first.get('error_m') if first else None,
                max_m=max((r['error_m'] for r in scored), default=None),
                max_deg=max((abs(r['yaw_error_deg']) for r in scored), default=None))


def decode_batch(payload, schedule, cuda, occluded):
    groups = [[] for _ in schedule]
    for line in payload.splitlines():
        row = json.loads(line)
        index = row.pop('window', None)
        if type(index) is not int or not 0 <= index < len(schedule):
            raise ValueError("Invalid interval identifier")
        start, stop = schedule[index][-2:]
        if not start <= round(row['t'], 9) < stop:
            raise ValueError("Out-of-interval scan")
        if cuda and row['backend'] != 'cuda':
            raise ValueError("Unverified CUDA backend")
        if occluded and not 0 <= row['count'] <= row['input_count']:
            raise ValueError("Invalid masked point count")
        if groups[index] and row['t'] < groups[index][-1]['t']:
            raise ValueError("Unordered scans")
        groups[index].append(row)
    if not all(groups):
        raise ValueError("Missing interval")
    return groups


def evaluate(trial, generation, program, duration, sides, options):
    meta = json.loads((trial/'trial.json').read_text())
    journal = trial/'sensors.bin'
    digest = sha(journal)
    if meta.get('journal') != digest:
        raise ValueError("Journal digest mismatch")
    terrain = json.loads((generation/'terrain.json').read_text())
    if terrain.get('observations') and terrain['observations'] == meta.get('observations'):
        raise ValueError("Hold the evaluation run out of map building")
    declared = (route_halves(meta['route'], options.route_margin)
                if options.route_margin is not None else None)
    schedule = [(name, hint, start, stop)
                for name, side, start, stop in windows(meta['legs'], duration, sides, declared=declared)
                for hint in ([side, 0] if side and options.unknown_side else [side])]
    if not schedule:
        raise ValueError(f"No scheduled post-action intervals in {trial}")
    requests = [[hint, start, stop, options.occlude, options.occlusion_phase]
                for _, hint, start, stop in schedule]
    args = [program, generation, journal, '--windows']
    if options.cuda:
        args.append('--cuda')
    out = subprocess.run(args, input=json.dumps(requests, allow_nan=False).encode(),
                         stdout=subprocess.PIPE, check=True)
    groups = decode_batch(out.stdout, schedule, options.cuda, options.occlude)
    # No scoring data was passed to any estimator. The replay process
    # has exited before we open the independent reference trace.
    results = []
    trace = trial/'trace.csv'
    for (name, hint, start, stop), rows in zip(schedule, groups, strict=True):
        compare(rows, trace)
        results.append(dict(leg=name, side=hint, start=start, stop=stop, **grade(rows, start)))
    return dict(run=trial.parent.name+'/'+trial.name, journal=digest, trace=sha(trace),
                actions=sha(trial/'trial.json'), intervals=results)


def summarize(trials):
    summary = {}
    for label, known in [('side', True), ('unknown', False)]:
        rows = [r for t in trials for r in t['intervals'] if bool(r['side']) == known]
        if not rows:
            continue
        times = [r['first_s'] for r in rows if r['first_s'] is not None]
        summary[label] = dict(total=len(rows), states=dict(Counter(r['state'] for r in rows)),
                              dense=sum(r['full_scans'] == r['scans'] for r in rows),
                              p95_s=float(np.percentile(times, 95)) if times else None,
                              peak_m=max((r['max_m'] for r in rows if r['max_m'] is not None), default=None))
    return summary


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('trials', type=Path, nargs='+')
    p.add_argument('--map', choices=names(reference=True), metavar='PRIOR', required=True)
    p.add_argument('--west', nargs='+', help='predeclared west post-action stops')
    p.add_argument('--east', nargs='+', help='predeclared east post-action stops')
    p.add_argument('--unknown-side', action='store_true', help='repeat without any side hint')
    selection = p.add_mutually_exclusive_group()
    selection.add_argument('--all-stops', action='store_true',
                   help='test every completed stop with no side hint or route selection')
    selection.add_argument('--route-halves', action='store_true',
                   help='declare the half from each planned goal, with no hint near the centre line')
    p.add_argument('--occlude', type=float, default=0., help='fixed blocked azimuth width in degrees')
    p.add_argument('--occlusion-phase', type=float, default=0., help='centre in the lidar frame')
    p.add_argument('--cuda', action='store_true')
    p.add_argument('--output', type=Path, required=True)
    a = p.parse_args()
    conditions([a.occlude], [a.occlusion_phase])
    sides = {-1: a.west or [], 1: a.east or []} if a.west or a.east else SIDES
    if set(sides[-1]) & set(sides[1]):
        p.error('A leg cannot be on both sides')
    if a.all_stops or a.route_halves:
        if a.west or a.east:
            p.error('Automatic stop selection cannot be combined with --west or --east')
        if a.all_stops and a.unknown_side:
            p.error('--all-stops already removes the side hint')
        sides = None
    generation = (ROOT/'.work'/a.map).resolve(strict=True)
    terrain = json.loads((generation/'terrain.json').read_text())
    if any(sha(generation/k) != v for k, v in terrain['assets'].items()):
        raise ValueError("Prior digest mismatch")
    program = Path(os.environ['NAV_BIN'])/'sentry_retrack'
    executable = sha(program)
    protocol = ROOT/'evaluation/baseline/protocol.json'
    rules = json.loads(protocol.read_text())
    duration = rules['settle_sim_s']
    a.route_margin = rules['max_error_m'] if a.route_halves else None
    trials = [evaluate(t, generation, program, duration, sides, a) for t in a.trials]
    if sha(program) != executable:
        raise ValueError("Executable changed during replay")
    result = dict(executable=executable, terrain=sha(generation/'terrain.json'),
                  map=a.map, cuda=a.cuda, protocol=sha(protocol), sides=sides,
                  removed_deg=a.occlude, phase_deg=a.occlusion_phase, route_margin_m=a.route_margin,
                  summary=summarize(trials), trials=trials)
    a.output.write_text(json.dumps(result, allow_nan=False, indent=2)+'\n')
    print(json.dumps(result['summary'], allow_nan=False))


if __name__ == '__main__':
    main()
