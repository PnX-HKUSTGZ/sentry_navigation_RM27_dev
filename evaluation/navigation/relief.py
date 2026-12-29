"""Post-run terrain diagnostics. Input is an ordered sequence of chassis heights."""

import math

PROMINENCE_M = .048


def relief(heights):
    """Keep the endpoints and peaks/valleys confirmed by a 48 mm reversal.

    Count whole height changes between extrema, never just the portion above
    the threshold. A monotone climb and a monotone descent both have zero
    excess. Excess includes terrain forced by connectivity, walls or traffic.
    """
    samples = iter(heights)
    start = next(samples, None)
    if start is None or not math.isfinite(start):
        return {}
    start = low = high = float(start)
    extrema = [start]
    direction = 0
    end = None
    for z in samples:
        if not math.isfinite(z):
            return {}
        end = float(z)
        low = min(low, end)
        high = max(high, end)
        if direction >= 0 and high - end >= PROMINENCE_M:
            if high - extrema[-1] >= PROMINENCE_M:
                extrema.append(high)
            direction, low = -1, end
        elif direction <= 0 and end - low >= PROMINENCE_M:
            if extrema[-1] - low >= PROMINENCE_M:
                extrema.append(low)
            direction, high = 1, end
    if end is None:
        return {}
    extrema.append(end)
    rises = [b - a for a, b in zip(extrema, extrema[1:])]
    variation = math.fsum(abs(dz) for dz in rises)
    return dict(height_net_m=end-start, height_variation_m=variation,
                height_excess_m=max(0., variation - abs(end-start)),
                climbs=sum(dz >= PROMINENCE_M for dz in rises),
                descents=sum(-dz >= PROMINENCE_M for dz in rises))


def leg_relief(trace, begin, finish):
    """Do not count the stop observation window or bridge a missing trace."""
    if begin is None or finish is None or finish <= begin:
        return {}
    mask = (trace[:, 0] >= begin) & (trace[:, 0] <= finish)
    times = trace[mask, 0]
    if (len(times) < 2 or times[0] - begin > .12 or finish - times[-1] > .12 or
            any(not 0. < b - a <= .12 for a, b in zip(times, times[1:]))):
        return {}
    return relief(trace[mask, 3])
