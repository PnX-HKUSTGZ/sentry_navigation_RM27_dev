"""Restart this launch on Gazebo time rewind, including dynamically spawned entities."""

import signal
import subprocess
import sys
import threading

import psutil
from gz.msgs10.clock_pb2 import Clock
from gz.transport13 import Node


def shutdown(child):
    """Let Gazebo's exit trigger the normal ROS launch shutdown exactly once."""
    if child.poll() is not None:
        return
    server = None
    try:
        descendants = psutil.Process(child.pid).children(recursive=True)
        server = next((p for p in descendants if " ".join(p.cmdline()).startswith("gz sim ")), None)
        (server or child).send_signal(signal.SIGINT)
    except (psutil.NoSuchProcess, ProcessLookupError):
        child.send_signal(signal.SIGINT)
    try:
        child.wait(timeout=6)
    except subprocess.TimeoutExpired:
        # EGL teardown can block inside the server during a world reset.
        # Only the Gazebo descendant found under this launch may be reaped.
        if server is not None and server.is_running():
            print("Gazebo shutdown timed out, stopping the old server.", flush=True)
            try:
                server.kill()
            except psutil.NoSuchProcess:
                pass
        else:
            child.send_signal(signal.SIGINT)
        child.wait(timeout=12)


def main():
    stop = threading.Event()
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    signal.signal(signal.SIGINT, lambda *_: stop.set())
    transport = Node()
    while not stop.is_set():
        rewind = threading.Event()
        last = None

        def clock(msg):
            nonlocal last
            stamp = msg.sim.sec * 1_000_000_000 + msg.sim.nsec
            if last is not None and stamp < last:
                rewind.set()
            last = stamp

        if not transport.subscribe(Clock, "/clock", clock):
            raise RuntimeError("Cannot monitor Gazebo clock")
        child = subprocess.Popen(["ros2", "launch", *sys.argv[1:]])
        try:
            while child.poll() is None and not stop.is_set() and not rewind.wait(.05):
                pass
            if child.poll() is not None:
                return child.returncode
            if not stop.is_set():
                print("Gazebo time reset. Restarting world, robot and adapters.", flush=True)
                # Let the current physics/render reset complete before SIGINT.
                stop.wait(.5)
        finally:
            transport.unsubscribe("/clock")
            shutdown(child)


if __name__ == "__main__":
    sys.exit(main())
