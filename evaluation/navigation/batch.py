"""Run independent headless evaluations with one exclusive simulator lease."""
import argparse
from collections import deque
import csv
from datetime import datetime, timezone
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import random
import re
import secrets
import shlex
import shutil
import signal
import subprocess
import sys
import tempfile
import time

import psutil


HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
WORK = ROOT/".work"
DOMAINS = range(32, 92)


def inherited_lock(lock, mode, domain, repeat):
    """Ensure the worker locks the same open file as its parent."""
    fd = int(os.environ.pop("RM27_BATCH_FD"))
    info = json.loads(os.environ.pop("RM27_BATCH_INFO"))
    if (not os.path.samestat(os.fstat(fd), os.fstat(lock.fileno())) or mode != "evaluate" or
            domain != info["domain"] or domain not in DOMAINS or repeat != 1):
        raise RuntimeError("invalid batch lease or worker domain")
    os.set_inheritable(fd, False)
    return fd, info


def cases(rows, common, repeat, *, cpu=False):
    result = []
    names = set()
    for row in rows or ["run="]:
        name, sep, text = row.partition("=")
        if not sep or not re.fullmatch("[A-Za-z0-9][A-Za-z0-9_-]*", name):
            raise ValueError("use --case 'name=evaluate arguments'")
        extra = shlex.split(text)
        args = [*common, *extra]
        if extra and not extra[0].startswith("-"):
            if common and not common[0].startswith("-"):
                raise ValueError("specify the course once (per case or shared)")
            args = [extra[0], *common, *extra[1:]]
        if any(arg == "--" or (arg.startswith("--") and
               any(s.startswith(arg.split("=")[0]) for s in ("--domain", "--repeat", "--help")))
               or arg == "-h" for arg in args):
            raise ValueError("batch owns --domain and --repeat")
        if "--cad" not in args:
            args.append("--cad")
        # The development pool prewarms the GPU while each world starts.
        # Normal evaluate, interactive runs and driver settings are separate.
        if cpu and "--cuda" in args:
            raise ValueError("choose either batch --cpu or a CUDA request")
        if not cpu and "--cuda" not in args:
            args.append("--cuda")
        for i in range(repeat):
            label = name if repeat == 1 else f"{name}-{i+1:02d}"
            if label in names:
                raise ValueError("duplicate case "+label)
            names.add(label)
            result.append(dict(label=label, args=args))
    return result


def save(path, data):
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(data, indent=2, allow_nan=False)+"\n")
    tmp.replace(path)


def result(row, log, binaries):
    path = next((Path(s.split()[0]) for s in log.read_text().splitlines()
                 if s.startswith(str(WORK/"runs")+"/") and " ROS_DOMAIN_ID=" in s), None)
    if not path or not (path/"trial.json").is_file():
        row["error"] = "worker did not write a trial"
        return
    data = json.loads((path/"trial.json").read_text())
    pool = data["pool"]
    row.update(run=str(path.relative_to(WORK/"runs")), partition=pool["partition"])
    if (row["label"] != pool["label"] or row["domain"] != data["domain"] or
            data["code"] != binaries["sentry_node"] or
            ("sensor_profile" in data and data.get("sensor_code") != binaries["sentry_sensor_model"]) or
            ("drive_delay_ms" in data and data.get("drive_code") != binaries["sentry_drive_delay"])):
        raise RuntimeError("worker identity changed")
    row.update(sha256=hashlib.sha256((path/"trial.json").read_bytes()).hexdigest(),
               map_sha256=data["terrain"], config_sha256=data["config"])
    if data.get("joint_recorder"):
        if data["recorder_code"] != binaries["sentry_joint_recorder"]:
            raise RuntimeError("observer changed during trial")
        row["joint_recorder"] = data["joint_recorder"]
        if "encoder_comparison" in data:
            row["encoder_comparison"] = data["encoder_comparison"]
    if "observer_cpu_s" in data:
        row["observer_cpu_s"] = data["observer_cpu_s"]
    row["cuda_requested"] = data["cuda"]
    if data["cuda"] != ("--cuda" in row["args"]):
        raise RuntimeError("worker search setting changed")
    # A present CUDA driver does not prove that even one kernel ran.
    # Do not silently attribute a CPU fallback to the accelerator.
    status = path/"status.jsonl"
    if status.is_file():
        seen = set()
        with status.open() as stream:
            for line in stream:
                diag = json.loads(line)
                if diag.get("hypotheses", 0) and diag.get("backend"):
                    seen.add(diag["backend"])
                if diag.get("search_fallback"):
                    row.setdefault("search_fallback", diag["search_fallback"])
        row["search_backend"] = ",".join(sorted(seen)) or "unobserved"
    legs = [s for s in data["legs"] if s.get("finish") is not None]
    row.update(wall_s=data.get("wall_s"), ready_s=data.get("ready_wall_s"),
               passed=sum(bool(s.get("passed")) for s in legs), targets=len(data["legs"]),
               sim_action_s=sum(s["finish"]-s["start"] for s in legs),
               wall_action_s=sum(s["wall_s"] for s in legs), cpu=data.get("cpu_s_per_sim_s"))
    if data.get("error"):
        row["error"] = data["error"]
    model = data.get("sensor_model", {})
    row.update(sensor_overload=model.get("overload"), drive_expired=data.get("drive_model", {}).get("expired"))


def gpu_load(lines):
    # nvidia-smi under WSL can omit individual counters. Never report
    # an unsupported field as zero or mistake host load for kernel time.
    devices = {}
    for row in csv.reader(lines):
        if len(row) != 4 or not row[0].strip().isdigit():
            continue
        counters = devices.setdefault(row[0].strip(), {})
        for field, raw in zip(("util_pct", "used_mib", "power_w"), row[1:]):
            try:
                value = float(raw)
            except ValueError:
                continue
            if math.isfinite(value) and value >= 0:
                counters.setdefault(field, []).append(value)
    return {k: {n: dict(samples=len(v), mean=sum(v)/len(v), peak=max(v))
                for n, v in stats.items()} for k, stats in devices.items() if stats}


def pressure_usec():
    """Cumulative time with at least one runnable thread waiting on a CPU."""
    try:
        with Path("/proc/pressure/cpu").open() as f:
            return int(f.readline().split("total=")[1])
    except (OSError, ValueError, IndexError):
        return None


def cpu_groups(allowed):
    """Respect the caller's affinity and keep Linux SMT siblings together."""
    groups = {}
    for cpu in sorted(allowed):
        try:
            key = (Path(f"/sys/devices/system/cpu/cpu{cpu}/topology") /
                   "thread_siblings_list").read_text().strip()
        except OSError:
            key = str(cpu)
        groups.setdefault(key, []).append(cpu)
    return list(groups.values())


def partition(groups, jobs, layout):
    if layout == "shared":
        return [{} for _ in range(jobs)]
    if len(groups) < jobs*2:
        raise ValueError("CPU partitioning requires two available physical cores per world")
    if layout == "worlds":
        return [dict(world=[cpu for g in groups[i::jobs] for cpu in g]) for i in range(jobs)]
    if layout != "split":
        raise ValueError("unknown CPU layout")
    # Reserve a pool for the navigator and the two delay/scan workers.
    # No priority changes. Only our own children receive the masks.
    reserved = min(jobs, max(1, len(groups)//5))
    return [dict(world=[cpu for g in groups[:-reserved] for cpu in g],
                 control=[cpu for g in groups[-reserved:] for cpu in g]) for _ in range(jobs)]


def execute(folder, plan, lock, binary):
    program = shutil.which("nvidia-smi")
    with tempfile.TemporaryFile("w+t") as samples:
        monitor = None
        if program:
            try:
                monitor = subprocess.Popen(
                    [program, "--query-gpu=index,utilization.gpu,memory.used,power.draw",
                     "--format=csv,noheader,nounits", "--loop=1"],
                    stdout=samples, stderr=subprocess.DEVNULL, start_new_session=True)
            except OSError:
                pass
        try:
            execute_workers(folder, plan, lock, binary)
        finally:
            if monitor is not None:
                if monitor.poll() is None:
                    monitor.terminate()
                    try:
                        monitor.wait(timeout=2)
                    except subprocess.TimeoutExpired:
                        monitor.kill()
                        monitor.wait()
                samples.seek(0)
                load = gpu_load(samples)
                if load:
                    plan.setdefault("host", {})["gpu"] = load
                    save(folder/"batch.json", plan)


def execute_workers(folder, plan, lock, binary):
    running = {}
    rng = random.SystemRandom()
    available = rng.sample(DOMAINS, len(DOMAINS))
    pending = deque(plan["cases"])
    start = time.monotonic()
    initial_pressure = pressure_usec()
    psutil.cpu_percent()
    cpu, available_mib = [], []
    next_sample = start + 1.
    next_launch = start
    swap_start = psutil.swap_memory().used
    try:
        while True:
            for n, (proc, row, log) in list(running.items()):
                if proc.poll() is None:
                    continue
                del running[n]
                row.update(exit=proc.returncode, finish_s=time.monotonic()-start)
                result(row, log, plan["binaries"])
                print(row["label"], "exit", proc.returncode, row.get("search_backend", "unobserved"),
                      row.get("run", row.get("error")), flush=True)
                if row.get("search_fallback"):
                    print(row["label"], "CUDA fallback", row["search_fallback"], flush=True)
                save(folder/"batch.json", plan)
            for n in range(plan["jobs"]):
                if n in running:
                    continue
                if not pending or time.monotonic() < next_launch:
                    break
                row = pending.popleft()
                if not available:
                    busy = {info["domain"] for _, info, _ in running.values()}
                    available = [domain for domain in DOMAINS if domain not in busy]
                    rng.shuffle(available)
                domain = available.pop()
                info = dict(batch=plan["id"], label=row["label"], jobs=plan["jobs"], domain=domain,
                            joint_recorder=plan["joint_recorder"], wait_mode=plan["wait_mode"],
                            affinity=plan["affinity"][n])
                env = dict(os.environ, RM27_BATCH_FD=str(lock.fileno()),
                           RM27_BATCH_INFO=json.dumps(info), NAV_BIN=str(binary))
                row.update(domain=domain, start_s=time.monotonic()-start)
                log = folder/(row["label"]+".log")
                command = [sys.executable, str(HERE/"run.py"), "evaluate",
                           *row["args"], "--domain", str(domain)]
                if info["affinity"]:
                    command = ["taskset", "-c", ",".join(map(str, info["affinity"]["world"])), *command]
                with log.open("x") as out:
                    proc = subprocess.Popen(command, env=env, pass_fds=(lock.fileno(),),
                                            stdout=out, stderr=subprocess.STDOUT,
                                            start_new_session=True)
                running[n] = (proc, row, log)
                next_launch = time.monotonic() + plan["stagger_s"]
                print(row["label"], "domain", domain, "request",
                      "cuda" if "--cuda" in row["args"] else "cpu", "log", log, flush=True)
                save(folder/"batch.json", plan)
            if not running and not pending:
                break
            if time.monotonic() >= next_sample:
                cpu.append(psutil.cpu_percent())
                available_mib.append(psutil.virtual_memory().available//2**20)
                next_sample = time.monotonic()+1.
            time.sleep(.1)
    finally:
        for proc, _, _ in running.values():
            if proc.poll() is None:
                proc.terminate()
        for proc, _, _ in running.values():
            proc.wait()
        plan["execution_s"] = time.monotonic()-start
        if cpu:
            plan["host"] = dict(logical_cpus=psutil.cpu_count(), samples=len(cpu),
                                mean_cpu_pct=sum(cpu)/len(cpu), peak_cpu_pct=max(cpu),
                                minimum_available_mib=min(available_mib),
                                swap_delta_mib=(psutil.swap_memory().used-swap_start)/2**20)
            pressure = pressure_usec()
            if initial_pressure is not None and pressure is not None and pressure >= initial_pressure:
                plan["host"]["cpu_pressure_pct"] = (pressure-initial_pressure)*1.e-4/plan["execution_s"]
        save(folder/"batch.json", plan)


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("-j", "--jobs", type=int, default=3,
                        help="maximum simultaneous headless worlds (default 3)")
    parser.add_argument("--repeat", type=int, default=1, help="count per case")
    parser.add_argument("--cpu", action="store_true",
                        help="disable CUDA search in the development pool (default CUDA with CPU fallback)")
    parser.add_argument("--joint-recorder", choices=("python", "native", "audit"), default="native",
                        help="passive encoder capture for scoring (native), or audit both on the same inputs")
    parser.add_argument("--cpu-layout", choices=("shared", "worlds", "split"), default="shared",
                        help="share CPUs, partition by world, or reserve CPUs for control and relays")
    parser.add_argument("--wait-mode", choices=("regular", "steady"), default="regular",
                        help="scorer callback wait with per-call deadline or a steady wall timer")
    parser.add_argument("--stagger-s", type=float,
                        help="minimum interval between world launches (default 0.8 s for 4+ worlds)")
    parser.add_argument("--case", action="append", help="repeatable 'name=extra evaluate arguments'")
    parser.add_argument("--output", type=Path, help="new folder for a manifest and worker logs")
    parser.add_argument("--review", action="store_true", help="run full checks and write review.html")
    parser.add_argument("--review-jobs", type=int,
                        help="CPU workers after the last world stops (default up to 6)")
    parser.add_argument("common", nargs=argparse.REMAINDER,
                        help="shared evaluate arguments after --, put course first")
    args = parser.parse_args()
    if not 1 <= args.jobs <= len(DOMAINS) or args.repeat < 1:
        parser.error("invalid worker or repetition count")
    if args.review_jobs is not None and (not args.review or args.review_jobs < 1):
        parser.error("--review-jobs requires --review and a positive count")
    if args.stagger_s is not None and (not math.isfinite(args.stagger_s) or args.stagger_s < 0.):
        parser.error("expected a nonnegative finite --stagger-s")
    try:
        rows = cases(args.case, args.common[1:] if args.common[:1] == ["--"] else args.common,
                     args.repeat, cpu=args.cpu)
    except ValueError as exc:
        parser.error(str(exc))
    if args.cpu_layout != "shared" and not shutil.which("taskset"):
        parser.error("--cpu-layout requires taskset")
    jobs = min(args.jobs, len(rows))
    try:
        affinity = partition(cpu_groups(os.sched_getaffinity(0)), jobs, args.cpu_layout)
    except ValueError as exc:
        parser.error(str(exc))
    identifier = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S-")+secrets.token_hex(3)
    out = args.output or WORK/"batches"/identifier
    out.mkdir(parents=True, exist_ok=False)
    print("batch", out, flush=True)
    plan = dict(id=identifier, jobs=jobs, cases=rows, binaries={}, cpu_layout=args.cpu_layout,
                affinity=affinity, joint_recorder=args.joint_recorder, wait_mode=args.wait_mode)
    plan["stagger_s"] = args.stagger_s if args.stagger_s is not None else (.8 if plan["jobs"] >= 4 else 0.)
    started = time.monotonic()
    with tempfile.TemporaryDirectory(dir=WORK, prefix="batch-") as tmp, (WORK/"simulation.lock").open("a") as lock:
        # Pin the executable generation before queueing. Each worker also
        # verifies the simulator cache and the map through the normal runner.
        files = ["sentry_node", "sentry_sensor_model", "sentry_drive_delay"]
        if args.joint_recorder != "python":
            files.append("sentry_joint_recorder")
        for file in files:
            source = Path(os.environ["NAV_BIN"])/file
            target = Path(tmp)/file
            shutil.copy2(source, target)
            plan["binaries"][file] = hashlib.sha256(target.read_bytes()).hexdigest()
            if plan["binaries"][file] != hashlib.sha256(source.read_bytes()).hexdigest():
                raise RuntimeError("executable changed during snapshot")
        shutil.copy2(ROOT/"config/navigation.yaml", Path(tmp)/"navigation.yaml")
        plan["config_sha256"] = hashlib.sha256((Path(tmp)/"navigation.yaml").read_bytes()).hexdigest()
        save(out/"batch.json", plan)
        fcntl.flock(lock, fcntl.LOCK_EX)
        plan["wait_s"] = time.monotonic()-started
        execute(out, plan, lock, tmp)
    runs = [WORK/"runs"/r["run"] for r in rows if r.get("run")]
    if len({r["partition"] for r in rows if r.get("run")}) != len(runs):
        raise RuntimeError("reused Gazebo partition")
    if any(r["config_sha256"] != plan["config_sha256"] for r in rows if r.get("run")):
        raise RuntimeError("batch configuration changed")
    plan["sim_actions_per_wall_s"] = sum(r.get("sim_action_s", 0) for r in rows)/plan["execution_s"]
    save(out/"batch.json", plan)
    print(f'{len(runs)} trials in {plan["execution_s"]:.2f}s, queue {plan["wait_s"]:.2f}s', flush=True)
    ok = all(r.get("exit") == 0 and not r.get("error") for r in rows)
    if args.review and runs:
        start = time.monotonic()
        plan["review_jobs"] = args.review_jobs or min(6, os.cpu_count() or 1)
        subprocess.run([ROOT/"tools/nav", "report", *runs, "--full", "--review",
                        "--jobs", str(plan["review_jobs"]), "--output", out/"report"], check=True)
        with (out/"report/runs.csv").open() as stream:
            checks = {(r["run"], r["source_sha256"]): r for r in csv.DictReader(stream)}
        for row in rows:
            check = checks.get((row.get("run"), row.get("sha256")), {})
            row["full_verified"] = check.get("full_verified") == "True"
            for key in ("xy_rmse_cm", "field_imu_hz", "field_lidar_hz", "field_head_p95_ms", "scan_p95_ms"):
                if check.get(key):
                    row[key] = float(check[key])
        plan["review_s"] = time.monotonic()-start
        plan["verified_per_hour"] = 3600*sum(r["full_verified"] for r in rows)/(
            plan["execution_s"]+plan["review_s"])
        ok &= all(r["full_verified"] for r in rows)
    save(out/"batch.json", plan)
    return 0 if ok else 1


if __name__ == "__main__":
    def interrupted(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, interrupted)
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        sys.exit(130)
