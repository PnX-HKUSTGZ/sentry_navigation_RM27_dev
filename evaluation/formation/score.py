"""Score the Gazebo record offline. No access to command transport."""

import sys
import json
import numpy as np


def score(file):
    z = np.load(file)
    logs = z["logs"]
    cmds = z["cmds"]
    t, x, y, yaw = z["truth"].T
    xy = np.c_[x, y]
    result = dict(file=file, commands=len(cmds), contacts=len(z["contacts"]))
    if "attitudes" in z and len(z["attitudes"]):
        attitudes = z["attitudes"]
        i = np.argmin(abs(attitudes[:, 0] - float(z["start"])))
        result["start_rpy_deg"] = attitudes[i, 1:].round(4).tolist()
    if "outcome" in z:
        result["outcome"] = str(z["outcome"])
    if len(logs):
        estimate = np.column_stack([np.interp(logs[:, 0], t, d) for d in (x, y)])
        result.update(
            first_fix_s=round(logs[0, 0], 3),
            loc_p95_cm=round(
                np.percentile(np.linalg.norm(logs[:, 1:3] - estimate, axis=1), 95) * 100, 2
            ),
        )
    if "brake_rows" in z and (rows := json.loads(str(z["brake_rows"]))):
        row = rows[0]
        moving = np.linalg.norm(cmds[:, 1:], axis=1) > 0.001
        first = np.flatnonzero(moving)[0]
        zero = first + np.flatnonzero(~moving[first:])[0]
        t0 = cmds[zero, 0]
        at = np.array([np.interp(t0, t, d) for d in (x, y)])
        end = xy[t > t[-1] - 0.4].mean(axis=0)
        d = np.linalg.norm(end - at)
        pre = (t >= t0 - 0.6) & (t < t0)
        v = np.linalg.norm(np.polyfit(t[pre] - t0, xy[pre], 1)[0])
        error = abs(d - row["distance_m"])
        result.update(
            axis=row["axis"],
            truth_m=round(d, 4),
            measured_m=round(row["distance_m"], 4),
            truth_mps=round(v, 4),
            measured_mps=round(row["speed_mps"], 4),
            passed=bool(
                error < 0.02
                and abs(v - row["speed_mps"]) < 0.05
                and not moving[zero:].any()
                and not result["contacts"]
            ),
        )
        return result
    if not len(cmds) or not len(z["path"]):
        return result
    moving = np.linalg.norm(cmds[:, 1:], axis=1) > 0.001
    if not moving.any():
        return result
    start = cmds[moving, 0][0]
    times = t - start
    speed = np.linalg.norm(np.diff(xy, axis=0), axis=1) / np.diff(t)
    post = z["posts"]
    apex = z["path"][z["apex"]]
    errors = np.linalg.norm(xy[:, None] - apex, axis=2)
    ix = errors.argmin(axis=0)
    finish = np.linalg.norm(xy - z["path"][-1], axis=1)
    reaches = times[finish < 0.045]
    still = times[:-1][
        (np.maximum.accumulate(speed[::-1])[::-1] < 0.05)
        & (np.maximum.accumulate(finish[::-1])[::-1][:-1] < 0.045)
        & (t[:-1] < t[-1] - 0.45)
    ]
    near = np.linalg.norm(xy[:, None] - post, axis=2).min()
    outside = (x[ix] - post[:, 0]) * [1, -1, 1, -1]
    result.update(
        start_s=start,
        peak_mps=round(speed.max(), 3),
        enter_s=round(reaches[0], 3) if len(reaches) else None,
        settled_s=round(still[0], 3) if len(still) else None,
        final_cm=round(finish[-1] * 100, 2),
        min_center_m=round(near, 3),
        apex_s=times[ix].round(3).tolist(),
        roll_deg=round(np.degrees(abs(z["joints"][:, 2]).max()), 3),
        passed=bool(
            result.get("outcome", "").startswith("绕行完成")
            and len(still)
            and np.all(np.diff(ix) > 0)
            and np.all(errors.min(axis=0) < 0.15)
            and near > 0.54
            and np.min(outside) > 0.54
            and not result["contacts"]
            and logs[:, 5].max() == 4
        ),
    )
    return result


if __name__ == "__main__":
    for f in sys.argv[1:]:
        print(json.dumps(score(f), ensure_ascii=False))
