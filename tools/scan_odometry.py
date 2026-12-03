"""Experimental offline C1 scan matching for a ROS 2 MCAP recording."""

import argparse
import csv
from pathlib import Path

import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan

from scan_matching import ScanOdometry


def estimate_bag(bag, output):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id="mcap"),
                rosbag2_py.ConverterOptions("", ""))
    reader.set_filter(rosbag2_py.StorageFilter(topics=["/scan"]))

    odometry = ScanOdometry()
    start = None
    with output.open("x", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["time_s", "x_m", "y_m", "yaw_rad", "matches", "median_residual_m", "status"])
        while reader.has_next():
            _, data, _ = reader.read_next()
            scan = deserialize_message(data, LaserScan)
            stamp = scan.header.stamp.sec * 1_000_000_000 + scan.header.stamp.nanosec
            if start is None:
                start = stamp
            result = odometry.update(scan, stamp)
            if result.status != "waiting":
                writer.writerow([(stamp - start) / 1e9, *odometry.pose, result.matches,
                                 result.residual if result.status != "initial" else "",
                                 result.status])


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    estimate_bag(args.bag, args.output)
