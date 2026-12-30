"""Synthetic sensor clock for offline tests only.

The test generator and the emulated sensor receiver share one steadily
advancing epoch. Host wall-clock adjustments during CI do not become motion.
Explicit clock fault tests still inject bad stamps at the same decoder boundary.
"""

from contextlib import ExitStack, contextmanager
import time as host
from unittest.mock import patch


class Clock:
    def __init__(self):
        self.epoch = host.time() - host.monotonic()

    def time(self):
        return self.epoch + host.monotonic()

    def time_ns(self):
        return round(self.time() * 1e9)

    monotonic = staticmethod(host.monotonic)


sensor = Clock()


@contextmanager
def synthetic_epoch():
    with ExitStack() as scope:
        for mod in ("station", "guard"):
            scope.enter_context(patch("real_nav." + mod + ".time", sensor))
        yield
