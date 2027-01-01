"""Read only the small release summaries. No ROS, simulator, vehicle or raw log access."""

import argparse
import csv
from hashlib import sha256
import json
from pathlib import Path
import shlex
from statistics import median

from compare_circuits import compare, select

ROOT = Path(__file__).resolve().parents[2]
DATA = ROOT / "evaluation/transfer"


def load(name):
    return json.loads((DATA / name).read_text())


def require(ok, note):
    if not ok:
        raise ValueError(note)


def batch_commands(report):
    # One copyable command per three cases. Do not execute commands here.
    for rows in report["batches"].values():
        for offset in range(0, len(rows), 3):
            cmd = ["./tools/nav", "batch", "-j", "3", "--stagger-s", "0.8", "--review",
                   "--wait-mode", "steady"]
            for r in rows[offset:offset + 3]:
                args = ["six_gate", "--map", r["map_name"], "--sensor-profile", r["profile"],
                        "--real-trace", r["real_trace"], "--sensor-seed", str(r["seed"]),
                        "--drive-delay-ms", str(report["protocol"]["drive_delay_ms"]),
                        "--drive-estimate-ms", str(report["protocol"]["estimate_ms"]),
                        "--actor", r["actor"]]
                cmd += ["--case", f"v313-{r['seed']}=" + shlex.join(args)]
            print(shlex.join(cmd))


def phase_comparison(ref):
    with (DATA / "traffic-phase.csv").open() as f:
        rows = list(csv.DictReader(f))
    require(len({r["trial_sha256"] for r in rows}) == len(rows) == 72, "phase sample count")
    for phase in ("standard", "early", "late"):
        for version in ("258", "313", "338", "340"):
            sample = [r for r in rows if r["phase"] == phase and r["version"] == version]
            seeds = {int(r["seed"]) for r in sample}
            require(len(sample) == 6 and seeds == {1341, 1642, 1643, 2343, 2642, 2643}, "phase pairing")
            for r in sample:
                other = ref[int(r["seed"])]
                require(r["map_sha256"] == other["map_sha256"], "phase map")
                require((float(r["min_gap_cm"]) <= 0) == bool(int(r["contact"])), "phase contact")
                if phase == "standard" and version == "313":
                    require(r["trial_sha256"] == other["trial_sha256"]
                            and int(r["strict"]) == other["full_verified"], "unmatched trial")
                if int(r["strict"]):
                    require(r["passed"] == "13" and r["contact"] == "0" and not r["missing_gates"]
                            and r["drive_valid"] == r["field_valid"] == "1", "phase verdict")
            print(phase, version, "strict / contact", sum(int(r["strict"]) for r in sample),
                  sum(int(r["contact"]) for r in sample))


def review(report, ref):
    for v in (258, 271, 313, 321, 333, 335):
        other = load(f"v{v}.json")
        groups = [f"laps{v}" if v == 258 else f"original{v}", f"extra{v}", f"fresh{v}"]
        result = compare(other, report, groups, list(report["batches"]))["left"]
        require(result["unknown_contact_trials"] == 0 and result["trials"] == 18, "missing review")
        print(result["label"], "strict / complete / targets / contact / median s",
              *(result[k] for k in ("verified", "completed_with_six_gates", "passed",
                                     "contact_trials", "verified_median_s")))
    good = [r for r in ref.values() if r["full_verified"]]
    print("V313 median XY RMSE cm / CPU s per sim s / NW s",
          *(median(r[k] for r in good) for k in ("xy_rmse_cm", "cpu_s_per_sim_s", "north_west_s")))
    print("V313 min vehicle cm", min(r["min_vehicle_gap_cm"] for r in ref.values()))
    single, traffic = load("v313-single.json"), load("v313-traffic.json")
    for key in ("commit", "binaries", "protocol_sha256", "config_sha256", "sim_revision"):
        require(single[key] == traffic[key] == report[key], "different " + key)
    for row in single["batches"]["base313"]:
        print("single", row["real_trace"] or row["profile"], row["full_verified"],
              "live / all RMSE cm", row["live_xy_rmse_cm"], row["xy_rmse_cm"])
    hh = traffic["six_gate_handoffs"]
    require(len(hh) == len(ref) and {r["seed"] for r in hh} == set(ref), "handoff sample")
    for r in hh:
        original = ref[r["seed"]]
        require(r["trial_sha256"] == original["trial_sha256"]
                and r["covered"] == r["count"] == min(12, original["passed"]), "handoff mismatch")
    print("handoff count / min cm / max drift mm", sum(r["count"] for r in hh),
          min(r["min_cm"] for r in hh), max(r["max_drift_mm"] for r in hh))
    pull = [r for r in traffic["cases"] if r["scenario"].startswith("field_pull_")]
    print("departure strict / trials / contact seeds", sum(r["ok"] for r in pull), len(pull),
          [r["seed"] for r in pull if r["contacts"]])
    study = load("v313-clearance.json")
    require(study["sha256"] == sha256((DATA / "v313.json").read_bytes()).hexdigest(), "CAD source")
    groups = study["batches"]
    for name, rows in report["batches"].items():
        require(sum(len(r["passages"]) for r in rows) == groups[name]["visits"], "gate sample")
    print("visits", sum(g["visits"] for g in groups.values()))
    for key in ("lower_mm", "lateral_mm_and_yaw_deg"):
        for case in next(iter(groups.values()))[key]:
            values = [g[key][case] for g in groups.values()]
            print(key, case, "min mm / contacts", min(r["min_mm"] for r in values),
                  sum(r["contact_visits"] for r in values))
    phase_comparison(ref)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--commands", action="store_true", help="print six simulation commands only")
    args = parser.parse_args()
    data = load("v313.json")
    for key, name in (("protocol_sha256", "evaluation/baseline/protocol.json"),
                      ("config_sha256", "config/navigation.yaml")):
        require(sha256((ROOT / name).read_bytes()).hexdigest() == data[key], name + " changed")
    paired = select(data, data["batches"])
    if args.commands:
        batch_commands(data)
    else:
        review(data, paired)
