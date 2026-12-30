"""Local panel protocol. No messages from RViz, previous sessions or prior goals grant motion."""

import json
import math
import time

from std_msgs.msg import String

ROOT = "/sentry_real"
PANEL = ROOT + "/panel"
ACTION = ROOT + "/action"
STATUS = ROOT + "/status"
INTENT = ROOT + "/intent"
GATE = ROOT + "/output"
HEARTBEAT = 0.35


def packet(session, **fields):
    return String(
        data=json.dumps(
            dict(session=session, sent=time.monotonic(), **fields),
            separators=(",", ":"),
            allow_nan=False,
            ensure_ascii=False,
        )
    )


def read(msg, session, age):
    try:
        if len(msg.data) > 250000:
            return None
        data = json.loads(msg.data)
        if (
            isinstance(data, dict)
            and data.get("session") == session
            and 0.0 <= time.monotonic() - data["sent"] < age
        ):
            return data
    except (TypeError, ValueError, KeyError, OverflowError):
        pass
    return None


def valid_token(t):
    return isinstance(t, str) and len(t) == 32 and all(c in "0123456789abcdef" for c in t)


def value(x):
    return type(x) in (int, float) and math.isfinite(x)
