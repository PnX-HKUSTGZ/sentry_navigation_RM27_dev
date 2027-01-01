"""Passive scoring only. No commands or poses published by this process."""

import json
import sys
import rclpy
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from actors import xy_time


def main():
    rclpy.init(args=[])
    node = rclpy.create_node("fleet_observer", enable_rosout=False)
    with open(sys.argv[1], "w", buffering=65536) as out:
        for i, name in enumerate(sys.argv[2:]):
            prefix = "/" + name if name else ""

            def pose(msg, k=i, include_height=name.startswith("shuttle_")):
                row = [k, *xy_time(msg)]
                if include_height:
                    row.append(msg.pose.pose.position.z)
                print(json.dumps(row), file=out)

            def status(msg, k=i):
                s = json.loads(msg.data)
                print(
                    json.dumps(
                        [k, s["t"], s["trusted"], s["why"], s.get("pose"), s["tracks"], s["phase"]]
                    ),
                    file=out,
                )

            if name.startswith("shuttle_"):
                node.create_subscription(Odometry, prefix + "/odometry", pose, qos_profile_sensor_data)
                continue
            node.create_subscription(
                Odometry, prefix + "/ground_truth/odometry", pose, qos_profile_sensor_data
            )
            node.create_subscription(String, prefix + "/sentry/status", status, 10)
        try:
            rclpy.spin(node)
        except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
            pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
