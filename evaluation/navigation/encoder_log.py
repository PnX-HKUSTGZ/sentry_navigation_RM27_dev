"""Read an independent, monotonically appended encoder recording in the scorer."""
import math
import struct


HEADER = b"RM27ENC1"
ROW = struct.Struct("<5d")
BUDGET = 32*1024**2


class EncoderReader:
    def __init__(self, path):
        self.path = path
        self.offset = len(HEADER)
        self.last = -1.

    def read_into(self, joints, *, final=False):
        """Mirror the 3.9 ms passive sampling interval used in the trace."""
        with self.path.open("rb") as f:
            if f.read(len(HEADER)) != HEADER:
                raise ValueError("Invalid native encoder header")
            end = f.seek(0, 2)
            if end > BUDGET or end < self.offset:
                raise ValueError("Invalid native encoder size")
            count, tail = divmod(end-self.offset, ROW.size)
            if final and tail:
                raise ValueError("Truncated native encoder recording")
            f.seek(self.offset)
            data = f.read(count*ROW.size)
        if len(data) != count*ROW.size:
            raise ValueError("Incomplete encoder read")
        for stamp, y, r, wy, wr in ROW.iter_unpack(data):
            if not math.isfinite(stamp+y+r+wy+wr) or stamp <= self.last:
                raise ValueError("Invalid encoder sample order or data")
            if not joints or stamp-joints[-1][0] >= .0039:
                joints.append((stamp, y, r))
            self.last = stamp
        self.offset += len(data)
        if final and self.offset == len(HEADER):
            raise ValueError("No measured encoders")


def compare_recorders(native, original):
    """Compare actual simultaneous measurements, allowing different startup/shutdown."""
    import numpy as np
    if not original.startswith(HEADER) or (len(original)-len(HEADER)) % ROW.size:
        raise ValueError("Invalid original encoder recording")
    with native.open("rb") as f:
        if f.read(8) != HEADER:
            raise ValueError("Invalid native encoder recording")
        a = np.fromfile(f, dtype="<f8").reshape(-1, 5)
    b = np.frombuffer(original, dtype="<f8", offset=len(HEADER)).reshape(-1, 5)
    if any(len(v) < 2 or not np.isfinite(v).all() or (np.diff(v[:, 0]) <= 0.).any() for v in (a, b)):
        raise ValueError("Insufficient or disordered encoder evidence")
    start, stop = max(a[0, 0], b[0, 0]), min(a[-1, 0], b[-1, 0])
    a, b = (v[(v[:, 0]>=start) & (v[:, 0]<=stop)] for v in (a, b))
    stamps, i, j = np.intersect1d(a[:, 0], b[:, 0], return_indices=True, assume_unique=True)
    if not len(stamps):
        raise ValueError("No common encoder measurements")
    return dict(start_s=start, stop_s=stop, native=len(a), original=len(b), common=len(stamps),
                unequal=int(np.count_nonzero(np.any(a[i, 1:] != b[j, 1:], axis=1))))
