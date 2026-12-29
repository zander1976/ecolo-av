#!/usr/bin/env python3
"""
Say which cameras and lidars are shared on the world domain now (the Garage, step 6).

    ROS_DOMAIN_ID=101 tools/ros.sh [--local] python3 tools/shared_sensors.py

Once a second, a line: a JSON list of [sensor, computer], only those somebody publishes. The
Garage reads it for its dropdowns; it has no ROS of its own. It reads names only: no picture
and no scan crosses the network for it.
"""

import json
import re
import sys

SHARED = {
    'camera': re.compile(r'/world/sensors/(\w+)/camera/image_raw/compressed'),
    'lidar': re.compile(r'/world/sensors/(\w+)/lidar/points'),
}


def shared(topics):
    """Return the shared sensors among topic names, as sorted (sensor, computer)."""
    return sorted((sensor, m[1]) for topic in topics for sensor, name in SHARED.items()
                  if (m := name.fullmatch(topic)))


def main():
    """Print the list once a second, until the Garage stops us or is gone."""
    import rclpy
    rclpy.init()
    node = rclpy.create_node('garage_sensors', enable_rosout=False,
                             start_parameter_services=False)

    def say():
        try:
            print(json.dumps(shared(
                name for name, _ in node.get_topic_names_and_types()
                if node.count_publishers(name) > 0)), flush=True)
        except BrokenPipeError:
            sys.exit(0)
    node.create_timer(1.0, say)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
