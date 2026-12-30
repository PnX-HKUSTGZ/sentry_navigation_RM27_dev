"""Online, non-blocking loop checks shared by the simulation and field recorder.

The odometry frame never jumps. A worker reads a frozen prefix of keyframes.
Only an accepted graph can replace the displayed map. Finalization always
rechecks the complete recording, including any late scans.
"""

from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
import math
import time

import numpy as np

from slam_finalize import gravity_alignment
from slam_loop import Sweeps, optimize, revisits


@dataclass
class Solution:
    start: int
    timestamp: float
    index: int
    report: dict
    poses: np.ndarray
    transform: np.ndarray
    edge: dict | None
    cache: object
    elapsed: float


def solve(start, times, poses, clouds, observations, build, checks):
    begin = time.monotonic()
    aligned, _ = gravity_alignment(times, poses, observations)
    corrected, report = optimize(aligned, clouds, cache=checks)
    # Segment boundaries can move slightly after gravity correction. Refer to
    # the current visit by its raw index range, not by the last matched edge.
    matches = [e for e in report["loops"] if e["j"] >= start]
    edge = max(matches, key=lambda e: e["overlap"], default=None)
    tail = corrected[-1] @ np.linalg.inv(poses[-1])
    cache = build(times, corrected, clouds) if build and edge else None
    return Solution(
        start, times[-1], len(times), report, corrected, tail, edge, cache, time.monotonic() - begin
    )


class LiveLoops:
    def __init__(self, build=None, on_event=None):
        self.build, self.on_event = build, on_event
        self.times, self.poses, self.clouds = [], [], []
        self.groups = Sweeps()
        self.pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix="loop")
        self.job = self.queued = self.solution = None
        self.failed = None
        self.events = []
        self.transform = np.eye(4)
        self.distance = 0.0
        self.attempt = 0
        self.target = None
        self.phase = "waiting"
        self.nearby = []
        self.checking = None
        self.recorded = set()
        self.processed = 0
        self.checks = {}

    def emit(self, phase, **fields):
        event = dict(phase=phase, time=self.times[-1], frames=len(self.times), **fields)
        self.events.append(event)
        if self.on_event:
            self.on_event(event)

    def _launch(self, request):
        start, n, gravity = request
        self.checking = start
        self.job = self.pool.submit(
            solve,
            start,
            np.array(self.times[:n]),
            np.array(self.poses[:n]),
            tuple(self.clouds[:n]),
            gravity,
            self.build,
            self.checks,
        )

    def poll(self, wait=False):
        """Commit only on the owner thread. Return the new preview, if any."""
        if self.job is None or (not wait and not self.job.done()):
            return None
        job, self.job = self.job, None
        self.checking = None
        cache = None
        try:
            result = job.result()
        except Exception as exc:
            self.failed = str(exc)
            self.emit("error", reason=self.failed)
            self.phase = "error"
        else:
            self.processed += 1
            accepted = result.edge is not None
            phase = "confirmed" if accepted else "rejected"
            active = result.start == self.groups.start
            if accepted:
                self.solution = result
                self.transform = result.transform
                cache = result.cache
                self.recorded.add(result.start)
                self.failed = None
                self.emit(
                    phase,
                    start=result.start,
                    seconds=result.elapsed,
                    edge=result.edge,
                    accepted=result.report["accepted"],
                    checked_at=float(result.timestamp),
                )
            else:
                self.emit(
                    phase,
                    start=result.start,
                    seconds=result.elapsed,
                    reasons=result.report["rejected"],
                    checked_at=float(result.timestamp),
                )
            if active:
                self.phase = phase
        if self.queued:
            request, self.queued = self.queued, None
            if request[0] not in self.recorded:
                self._launch(request)
        return cache

    def append(self, t, pose, cloud, gravity=()):
        """Append one immutable keyframe. Never wait for matching here."""
        if self.times and t <= self.times[-1]:
            raise ValueError("non-monotonic keyframe time")
        if self.poses:
            self.distance += float(np.linalg.norm(pose[:3, 3] - self.poses[-1][:3, 3]))
        self.times.append(t)
        self.poses.append(pose)
        self.clouds.append(cloud)
        g = self.groups
        previous = g.start
        g.add(pose[:3, 3], math.atan2(pose[1, 0], pose[0, 0]))
        if g.start != previous:
            self.attempt = 0
            self.phase = "mapping"
        xyz = np.asarray([p[:3, 3] for p in self.poses])
        self.nearby = revisits(xyz, g.completed, g.current()["anchor"])
        target = self.nearby[0][1] + 1 if self.nearby else None
        if target is not None and target != self.target:
            self.emit("nearby", target=target)
        self.target = target
        if not self.nearby:
            self.phase = "station" if g.qualified else "mapping"
            return
        if not self.attempt:
            self.phase = "nearby"
        span = math.degrees(g.high - g.low)
        # Attempt once during a half-turn, retry a rejected visit after more
        # structure has been seen. Repeated full turns cannot multiply loops.
        if not g.qualified or g.start in self.recorded or self.phase in ("confirmed", "checking"):
            return
        if self.attempt >= 2 or span < (180 if not self.attempt else 310):
            return
        self.attempt += 1
        self.phase = "checking"
        self.emit("checking", target=target, start=g.start, sweep_deg=round(span, 1))
        request = (g.start, len(self.times), np.array(gravity, dtype=float).reshape(-1, 3))
        if self.job is None:
            self._launch(request)
        else:
            # An overloaded machine retains at most one queued snapshot.
            if self.queued:
                self.emit("deferred", start=self.queued[0])
            self.queued = request

    def status(self, raw_pose):
        g = self.groups
        now = self.transform @ raw_pose
        solution = self.solution
        stations = g.stations()
        home = float(np.linalg.norm(now[:3, 3] - self.poses[0][:3, 3]))
        swept = math.degrees(g.high - g.low)
        return dict(
            phase=self.phase,
            stations=len(stations),
            sweep_deg=round(swept, 1),
            path_m=round(self.distance, 2),
            home_m=round(home, 2),
            target=self.target,
            checking=self.checking is not None,
            first_at_home=bool(
                stations
                and np.linalg.norm(self.poses[stations[0]["anchor"]][:3, 3] - self.poses[0][:3, 3])
                < 0.55
            ),
            confirmed_home=bool(
                self.phase == "confirmed"
                and solution
                and solution.start == g.start
                and home <= 0.55
                and any(
                    e["j"] >= g.start
                    and np.linalg.norm(self.poses[e["i"]][:3, 3] - self.poses[0][:3, 3]) <= 0.55
                    for e in solution.report["loops"]
                )
            ),
            accepted=solution.report["accepted"] if solution else 0,
            rejected=sum(e["phase"] == "rejected" for e in self.events),
            match=solution.edge if solution else None,
            checks=self.processed,
            error=self.failed,
        )

    def corrected(self, i):
        if self.solution and i < self.solution.index:
            return self.solution.poses[i]
        return self.transform @ self.poses[i]

    def close(self):
        try:
            while self.job is not None:
                self.poll(wait=True)
        finally:
            self.pool.shutdown(wait=True)

    def summary(self):
        return dict(
            stations=len(self.groups.stations()),
            checks=self.processed,
            accepted=self.solution.report["accepted"] if self.solution else 0,
            events=self.events,
        )
