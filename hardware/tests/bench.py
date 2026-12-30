"""Portable rolling scan test. Run via ./real test-sensors in an isolated ROS domain."""

import argparse
import json
from pathlib import Path
import tempfile

from room import ROOT
from spin_run import bench


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cuda", action="store_true", help="allow CUDA for the global search")
    parser.add_argument(
        "--loop",
        action="store_true",
        help="also feed the isolated guarded Twist back into a synthetic chassis",
    )
    args = parser.parse_args()
    with tempfile.TemporaryDirectory(dir=ROOT / ".work") as scratch:
        site = Path(scratch) / "room"
        result = {
            "input": "generated rolling Livox CustomMsg 10 Hz with 200 Hz IMU",
            "mapping": bench(site, stride=2),
            "navigation": bench(site, nav=True, stride=8, cuda=args.cuda),
            "coverage": json.loads((site / "manifest.json").read_text())["coverage"],
        }
        if args.loop:
            from closed_drive import run

            result["closed_loop"] = {
                case: run(site, case) for case in ("clear", "crossing", "lost", "blind")
            }
    path = ROOT / ".work/sensors.json"
    path.write_text(json.dumps(result, indent=2, ensure_ascii=False) + "\n")
    print("已保存本次传感器测试统计", path)
    for mode, min_frames in (("mapping", 175), ("navigation", 80)):
        r = result[mode]
        if (
            r["accepted"] < min_frames
            or r["max_xy"] > 0.08
            or r["max_yaw_deg"] > 1.0
            or r["input_rejected"] > 3
        ):
            raise RuntimeError(f"{mode} 超出合成场景回归范围，请检查负载和时钟")
    if not result["navigation"]["route_ready"]:
        raise RuntimeError("重定位后未能生成固定朝向路径")


if __name__ == "__main__":
    main()
