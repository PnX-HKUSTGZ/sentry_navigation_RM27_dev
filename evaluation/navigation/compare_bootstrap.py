#!/usr/bin/env python3
"""Pair cold starts by raw observations, action schedule and occlusion, without regrading."""
from collections import Counter, defaultdict
import argparse
import csv
import json
from pathlib import Path

import numpy as np


PROTOCOL = ('terrain', 'protocol', 'cuda', 'route_margin_m', 'sides')
SOURCE = ('journal', 'trace', 'actions')
INPUT = ('scans', 'full_scans', 'input_points', 'retained_points')
STATES = ('accurate', 'incorrect', 'unscored', 'rejected')


def collect(results):
    options, sources, windows = None, {}, {}
    for result in results:
        mode = {k: result[k] for k in (*PROTOCOL, 'map', 'executable')}
        if options is not None and mode != options:
            raise ValueError('Cannot pool different builds, maps or evaluation protocols')
        options = mode
        width, phase = result['removed_deg'], result['phase_deg']
        for trial in result['trials']:
            run = trial['run']
            hashes = {k: trial[k] for k in SOURCE}
            if sources.setdefault(run, hashes) != hashes:
                raise ValueError(f'Conflicting inputs for {run}')
            for row in trial['intervals']:
                key = (width, phase, run, row['leg'], row['start'], row['stop'], row['side'])
                if key in windows:
                    raise ValueError(f'Duplicate observation window {key}')
                if row['state'] not in STATES or row['side'] not in (-1, 0, 1):
                    raise ValueError(f'Unknown state or field side for {key}')
                if row['state'] == 'accurate' and (row['trusted'] <= 0 or
                        row['trusted'] != row['scored'] or row['max_m'] is None or
                        row['max_deg'] is None or row['first_s'] is None):
                    raise ValueError(f'Incomplete scoring for {key}')
                windows[key] = row
    if not windows:
        raise ValueError('No observation windows')
    return options, sources, windows


def metrics(rows):
    good = [r for r in rows if r['state'] == 'accurate']
    out = {'states': dict(Counter(r['state'] for r in rows))}
    if good:
        delay = [r['first_s'] for r in good]
        out.update(mean_s=float(np.mean(delay)), p95_s=float(np.percentile(delay, 95)),
                   max_m=max(r['max_m'] for r in good), max_deg=max(r['max_deg'] for r in good))
    return out


def compare(before, after):
    left, inputs, a = collect(before)
    right, other, b = collect(after)
    if (inputs != other or any(left[k] != right[k] for k in (*PROTOCOL, 'map'))
            or a.keys() != b.keys()):
        raise ValueError('Both sides must replay the same logs, map, hints, schedule and masks')
    groups = defaultdict(list)
    changes = []
    for key in sorted(a):
        i, j = a[key], b[key]
        if any(i[k] != j[k] for k in INPUT):
            raise ValueError(f'Different scan coverage for {key}')
        width, phase, run, name, start, stop, side = key
        groups[width, bool(side)].append(key)
        if i['state'] != j['state']:
            changes.append((*key, i['state'], i['reason'], j['state'], j['reason']))
    conditions = []
    for (width, hinted), keys in groups.items():
        transitions = Counter((a[k]['state'], b[k]['state']) for k in keys)
        conditions.append(dict(removed_deg=width, hinted=hinted, windows=len(keys),
                               phases=sorted({k[1] for k in keys}),
                               before=metrics([a[k] for k in keys]), after=metrics([b[k] for k in keys]),
                               pairs=[dict(before=u, after=v, count=n)
                                      for (u, v), n in sorted(transitions.items())]))
    return dict(before=left, after=right, conditions=conditions, inputs=inputs), changes


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for tag in ('before', 'after'):
        parser.add_argument('--'+tag, type=Path, nargs='+', required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()

    def read(paths):
        return (json.loads(p.read_text()) for p in paths)

    out, changes = compare(read(args.before), read(args.after))
    payload = json.dumps(out, indent=2, sort_keys=True, allow_nan=False)
    args.output.mkdir(parents=True, exist_ok=False)
    (args.output/'pairs.json').write_text(payload+'\n')
    with (args.output/'changes.csv').open('w', newline='') as f:
        writer = csv.writer(f, lineterminator='\n')
        writer.writerow(('removed_deg','phase_deg','run','leg','start','stop','side',
                         'before','before_reason','after','after_reason'))
        writer.writerows(changes)
    print(len(out['inputs']), 'runs,', len(changes), 'state changes')


if __name__ == '__main__':
    main()
