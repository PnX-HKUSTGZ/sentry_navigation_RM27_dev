"""RMUC 2027 circuit scheduling and passage checks, independent of simulator truth."""

import math

REQUIRED = frozenset(range(6))


def repeat_laps(route, laps):
    """Drive from spawn to A once. Each lap ends at A, ready for the next leg."""
    if laps < 1 or len(route) < 2 or route[0][1:] != route[-1][1:]:
        raise ValueError("expected a closed route and a positive lap count")
    return [route[0]] + [
        [name if n == 1 else f"{name}_{n}", *goal]
        for n in range(1, laps + 1)
        for name, *goal in route[1:]
    ]


def through(first, last, length):
    """gate_along is signed in the map's axis, independent of travel direction."""
    return min(first, last) < -length / 2 and max(first, last) > length / 2


def completed(legs):
    return [
        p["gate"]
        for leg in legs
        if leg["passed"]
        for p in leg.get("passages", [])
        if p["received_fold"] and p["locked_in_motion"] and p["raised"] and p["through"]
    ]


def summarize(legs, size):
    """Exclude the initial trip to A. Never pool gate coverage between laps."""
    result = []
    for start in range(1, len(legs), size):
        part = legs[start : start + size]
        gates = completed(part)
        missing = sorted(REQUIRED.difference(gates))
        result.append(
            dict(
                lap=len(result) + 1,
                gates=gates,
                missing=missing,
                stops=sum(l["passed"] for l in part),
                passed=len(part) == size
                and not missing
                and legs[start - 1]["passed"]
                and all(l["passed"] for l in part),
            )
        )
    return result


# Separate from the precision-stop benchmark: pass the inner northern
# lane on the return, so the next lap starts with a bend instead of a U-turn.
FLOW = [
    ["north_west_arc", -9.4, 8.09],
    ["north_outer", 3.4, 8.42],
    ["east_base", 11.55, 3.55],
    ["south_inner", -2.20, -4.27],
    ["centre_west", -2.5, 4.25],
    ["west_turn", -4.60, 4.75],
    ["south_west", -10.0, -2.95],
    ["south_ramp", -4.72, -4.72],
    ["south_east", 9.06, -4.79],
    ["east_return", 9.50, 2.12],
    ["south_return", -2.20, -4.27],
    ["north_inner", 1.80, 7.58],
    ["west_return", -4.60, 4.75],
    ["finish", -9.4, 8.09],
]


# A separate position-only benchmark, with a full stop at every waypoint.
FLAT_STOPS = [
    ["start", -11.7, 3.1], ["west_lane", -9.5, 3.0],
    ["south_lane", -9.5, -.6], ["east_lane", -6.1, -.6],
    ["north_lane", -6.1, 3.1], ["finish", -11.7, 3.1],
]


class Loop:
    """Constant-memory goal scheduler for the interactive demo."""

    def __init__(self, route, gates, *, flat_stops=False):
        self.flat_stops = flat_stops
        self.route = repeat_laps(route, 1)
        self.gates = gates
        self.index = 0
        self.lap = 1
        self.visited = set()
        self.pending = None
        self.due = 0.0

    def observe(self, state):
        gate = state["gate"]
        if state.get("fixed_fold"):
            if self.pending and state["phase"] == "PLAN" and state.get("why") == "FOLDED_EXIT":
                if self.pending[2] and state.get("locked") and state.get("trusted"):
                    self.visited.add(self.pending[0])
                self.pending = None
            if not state.get("locked") or not state.get("trusted"):
                self.pending = None
                return
        if gate not in REQUIRED:
            return
        if state["phase"] == "CROSS" and state.get("locked") and "gate_along" in state:
            along = state["gate_along"]
            if self.pending is None or self.pending[0] != gate:
                self.pending = (gate, along, False)
            _, first, crossed = self.pending
            self.pending = (gate, first, crossed or through(first, along, self.gates[gate]["length"]))
        elif state["phase"] == "RAISE" and state.get("upright") and state.get("ack_up"):
            if self.pending and self.pending[0] == gate and self.pending[2]:
                self.visited.add(gate)
            self.pending = None

    def passing(self, state):
        if self.flat_stops:
            return False
        if self.due is not None or state["phase"] != "DRIVE" or state["gate"] != -1:
            return False
        if not state["trusted"] or state["left"] > 2.05:
            return False
        distance = math.dist(state["pose"][:2], self.route[self.index][1:3])
        return distance < 1.75

    def next_goal(self, t):
        if self.due is None or t < self.due:
            return None
        self.due = None
        return self.route[self.index]

    def arrived(self, t):
        self.index += 1
        if self.index == len(self.route):
            missing = set() if self.flat_stops else REQUIRED - self.visited
            if missing:
                return sorted(missing)
            self.lap += 1
            self.visited.clear()
            self.index = 1  # already back at start
        self.pending = None
        self.due = t
        return []
