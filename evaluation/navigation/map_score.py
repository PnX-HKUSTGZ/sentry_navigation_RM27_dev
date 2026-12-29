#!/usr/bin/env python3
"""Audit a sealed map against the frozen drawing. No live ROS or map writes."""
import argparse
import json
import os
from pathlib import Path
import sys

import numpy as np
from scipy import ndimage as nd
from scipy.spatial import cKDTree

ROOT = Path(__file__).resolve().parents[2]
WORK = ROOT/".work"
sys.path.insert(0, str(ROOT/"tools"))
from terrain import sha, read_xyz


def grid(folder, metadata):
    if any(sha(folder/name) != h for name, h in metadata["assets"].items()):
        raise ValueError(f"Invalid assets in {folder}")
    return np.fromfile(folder/"terrain.bin", "<f4").reshape(metadata["height"], metadata["width"], 4)


def stats(values):
    if len(values) == 0:
        return dict(n=0)
    return dict(n=len(values), mean=float(np.mean(values)), p50=float(np.median(values)),
                p95=float(np.quantile(values, .95)), p99=float(np.quantile(values, .99)))


def occupancy(prediction, reference, region):
    world = reference[:, :, 3].astype(bool)
    obstacles = prediction[:, :, 3].astype(bool)
    wrong_free = region & world & ~obstacles
    wrong_blocked = region & ~world & obstacles
    distance = nd.distance_transform_edt(~world)
    clearance = nd.distance_transform_edt(~obstacles)
    return dict(cells=int(region.sum()), missed=int(wrong_free.sum()), extra=int(wrong_blocked.sum()),
                missed_interior=int((wrong_free & (clearance > 3.)).sum()),
                extra_interior=int((wrong_blocked & (distance > 3.)).sum()),
                missed_standable=int((wrong_free & (clearance >= 7.)).sum()),
                extra_standable=int((wrong_blocked & (distance >= 7.)).sum()))


def audit(folder):
    info = json.loads((folder/"terrain.json").read_text())
    if info["mode"] != "adapted":
        raise ValueError("Expected a sealed survey map")
    ref = WORK/"map"
    real = json.loads((ref/"terrain.json").read_text())
    prior = next((p for p in (WORK/"coarse", WORK/"drawing") if
                  (p/"terrain.json").is_file() and sha(p/"terrain.json") == info["prior"]), None)
    if prior is None:
        raise ValueError("Could not locate matching coarse prior")
    metadata = json.loads((prior/"terrain.json").read_text())
    for key in ("sources", "origin", "resolution", "width", "height"):
        if info[key] != metadata[key] or info[key] != real[key]:
            raise ValueError("Mismatched field: "+key)
    before, after = grid(prior, metadata), grid(folder, info)
    reference = grid(ref, real)
    support = np.load(folder/"evidence.npz", allow_pickle=False)["support"]
    common = support & (reference[:, :, 3] == 0)
    region = np.ones_like(common)
    report = dict(map_hash=sha(folder/"terrain.json"), reference=sha(ref/"terrain.json"),
                  input=prior.name, prior=info["prior"], observations=info["observations"],
                  acquisition=info["survey"])
    report["occupancy"] = {s: occupancy(g, reference, region) for s, g in
                           [("prior", before), ("learned", after)]}
    report["height_abs_m"] = {s: stats(np.abs(g[:, :, 0]-reference[:, :, 0])[common])
                              for s, g in [("prior", before), ("learned", after)]}
    if "drawing_builder" in metadata:
        y, x = np.indices(region.shape)
        xx = info["origin"][0]+(x+.5)*info["resolution"]
        yy = info["origin"][1]+(y+.5)*info["resolution"]
        for name, mask in (("unmapped", np.hypot(xx+11.55, yy-1.70) <= 1.13),
                           ("phantom", (np.abs(xx+8.85) <= .26) & (np.abs(yy-3.36) <= .23))):
            report[name] = {s: occupancy(g, reference, mask) for s, g in
                            [("prior", before), ("learned", after)]}
    pcd = Path(os.environ["RM27_BASE"])/"pcd/simulation/RMUC2027.pcd"
    if sha(pcd) != info["sources"][pcd.name]:
        raise ValueError("Wrong reference PCD")
    frozen = read_xyz(pcd)
    measured = read_xyz(folder/"measured.pcd")
    field = cKDTree(frozen)
    distance, _ = field.query(measured, workers=4)
    report["measured_to_drawing_m"] = stats(distance)
    reverse, _ = cKDTree(measured).query(frozen, workers=4)
    report["drawing_within_12cm"] = float(np.mean(reverse < .12))
    report["drawing_within_20cm"] = float(np.mean(reverse < .20))
    for name, f in [("prior", prior), ("learned", folder)]:
        points = np.fromfile(f/"planes.bin", "<f4").reshape(-1, 7)[:, :3]
        d, _ = cKDTree(points).query(frozen, workers=4)
        report[name+"_coverage_m"] = stats(d)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--map", type=Path, default=WORK/"adapted")
    parser.add_argument("--output", type=Path)
    options = parser.parse_args()
    report = audit(options.map)
    data = json.dumps(report, indent=2, allow_nan=False)
    if options.output:
        options.output.write_text(data+"\n")
    print(data)


if __name__ == "__main__":
    main()
