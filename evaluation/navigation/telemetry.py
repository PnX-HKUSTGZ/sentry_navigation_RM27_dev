"""Read-only RViz layers for the RMUC arena. No simulator pose inputs."""
import math

import numpy as np
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker

ICE = (.87, .94, 1.)
MINT = (.23, .94, .81)
AMBER = (1., .67, .25)


def dashboard(add, state, ready, fleet, now):
    def label(idx, x, y, text, color=ICE, size=.48):
        m = add(idx, Marker.TEXT_VIEW_FACING, color)
        m.pose.position = Point(x=float(x), y=float(y), z=2.)
        m.scale.z = size
        m.text = text

    fresh = 0 <= now-state.get("t", -10) < .5
    s = state if fresh else {}
    v = math.hypot(*s["velocity"][:2]) if ready and "velocity" in s else None
    tracks = s.get("tracks", []) if ready else []
    def number(n, digits=2):
        return f"{n:.{digits}f}" if n is not None else "--"

    rows = [
        ("LOCALIZATION", s.get("loc", "NO DATA")),
        ("MATCH SCORE", number(s.get("tracking_score"), 3)),
        ("SPEED", number(v)+" m/s"),
        ("SCAN TIME", number(s.get("scan_ms"), 1)+" ms"),
        ("PLAN TIME", number(s.get("plan_ms"), 1)+" ms"),
        ("PATH LEFT", number(s.get("left") if ready else None)+" m"),
        ("TRACKS", str(len(tracks)) if ready and fresh else "--"),
        ("CONTROL", s.get("why") or s.get("phase", "--")),
    ]
    for i, (title, value) in enumerate(rows):
        y = 9.28-2.09*i
        label(40+2*i, 19.35, y, title, MINT, .41)
        label(41+2*i, 19.35, y-.81, value, AMBER if i == 7 else ICE,
              min(.62, 9./max(len(value), 1)))
    label(56, 19.35, 11.25, "S1   /   LIVE", MINT, .55)
    label(57, -10.8, -7.15, "LIDAR   /   S1", (.32, .69, 1.))
    label(58, -3.8, -7.15, "PLANNED PATH", MINT)
    label(59, 4., -7.15, "PLANNER COST", AMBER)
    label(60, 12., -7.15, "TRACKS   /   VEL", (1., .4, .58))
    label(61, 4.4, -8.65, "S1   MAIN      /      S2 - S5   PATROL      /      ORANGE   AVOIDANCE"
          if fleet else "V313     /     STATIC COST     +     DYNAMIC INFLATION")
    # Display the actual local command in the map frame, scaled to 0.5 s.
    arrow = add(63, Marker.ARROW, (.03, .75, .43))
    if ready and "cmd" in s and "pose" in s and math.hypot(*s["cmd"][:2]) > .08:
        x, y = s["pose"][:2]
        vx, vy = s["cmd"][:2]
        arrow.points = [Point(x=float(x), y=float(y), z=1.25),
                        Point(x=float(x+.5*vx), y=float(y+.5*vy), z=1.25)]
        arrow.scale.x, arrow.scale.y, arrow.scale.z = .10, .24, .18
    else:
        arrow.action = Marker.DELETE
    lines = add(62, Marker.LINE_LIST, (.91, .05, .33))
    lines.scale.x = .06
    for _, x, y, vx, vy, radius, *_ in tracks:
        ring = [Point(x=x+radius*math.cos(a), y=y+radius*math.sin(a), z=1.1)
                for a in np.linspace(0, 2*math.pi, 25)]
        for a, b in zip(ring, ring[1:]):
            lines.points.extend((a, b))
        lines.points.extend((Point(x=float(x), y=float(y), z=1.1),
                             Point(x=float(x+vx*.5), y=float(y+vy*.5), z=1.1)))
    if not lines.points:
        lines.action = Marker.DELETE
