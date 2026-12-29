"""Offline consistency checks for the published two-run RMUC2027 benchmark."""
from collections import Counter, defaultdict
import csv
import hashlib
import json
import math
from pathlib import Path
import unittest


ROOT = Path(__file__).resolve().parents[1]
HERE = ROOT / "evaluation/baseline"
# The public fixture contains just the final observation per leg.
# Local full benchmark exports can still be checked directly.
RESULTS = HERE / "results"
if not (RESULTS / "trajectory.csv").is_file():
    RESULTS = ROOT / "tests/fixtures/baseline"
PROTOCOL = (HERE / "protocol.json").read_bytes()
SPEC = json.loads(PROTOCOL)


def read_rows(filename):
    with (RESULTS / filename).open() as stream:
        return list(csv.DictReader(stream))


class BaselineTest(unittest.TestCase):
    def test_runs(self):
        trials = read_rows("trials.csv")
        manifest = json.loads((RESULTS / "manifest.json").read_text())
        expected = set(SPEC["profiles"]) | {"minco_gt_pcd"}
        self.assertEqual(Counter(t["profile"] for t in trials), {p: 2 for p in expected})
        self.assertEqual(len({t["trial"] for t in trials}), len(trials))
        self.assertEqual([m["trial"] for m in manifest], [t["trial"] for t in trials])
        for field in ["source.sha256", "install.sha256"]:
            self.assertEqual(len({m["hashes"][field] for m in manifest}), 1)
        for m in manifest:
            self.assertEqual(m["exit"], 0)
            self.assertEqual(m["revision"], (ROOT / "simulation/revision").read_text().strip())
            self.assertEqual(m["hashes"]["protocol.json"], hashlib.sha256(PROTOCOL).hexdigest())
            for option in ["gui:=false", "gimbal_panel:=false", "use_rviz:=false", "use_sim_time:=true"]:
                self.assertIn(option, m["args"])

    def test_legs(self):
        tracks = defaultdict(list)
        for r in read_rows("trajectory.csv"):
            tracks[r["trial"], r["leg"]].append(r)
        legs = defaultdict(list)
        for r in read_rows("legs.csv"):
            legs[r["trial"]].append(r)
        trials = read_rows("trials.csv")
        self.assertEqual(set(legs), {t["trial"] for t in trials})
        for trial in trials:
            rows = legs[trial["trial"]]
            self.assertEqual(len(rows), len(SPEC["route"]))
            self.assertEqual(int(trial["resolved"]), sum(r["status"] != "NOT_RUN" for r in rows))
            self.assertEqual(int(trial["passed"]), sum(r["passed"] == "True" for r in rows))
            self.assertEqual(int(trial["nav_succeeded"]), sum(r["status"] == "SUCCEEDED" for r in rows))
            stopped = False
            for r, (name, x, y) in zip(rows, SPEC["route"]):
                self.assertEqual((r["name"], float(r["target_x"]), float(r["target_y"])), (name, x, y))
                self.assertEqual(r["status"] == "NOT_RUN", stopped)
                trace = tracks.pop((r["trial"], name), [])
                if stopped:
                    self.assertFalse(trace)
                    self.assertEqual(r["passed"], "False")
                    continue
                stopped = r["status"] != "SUCCEEDED"
                last = trace[-1]
                error = math.dist((x, y), (float(last["x_m"]), float(last["y_m"])))
                self.assertAlmostEqual(error, float(r["endpoint_m"]), delta=1e-6)
                self.assertAlmostEqual(float(last["speed_mps"]), float(r["last_speed_mps"]), delta=1e-6)
                passed = (not stopped and error <= SPEC["max_error_m"]
                          and float(r["stop_peak_mps"]) < SPEC["stop_below_mps"])
                self.assertEqual(passed, r["passed"] == "True")
                self.assertEqual(passed, r["verdict"] == "PASS")
        self.assertFalse(tracks)


if __name__ == "__main__":
    unittest.main()
