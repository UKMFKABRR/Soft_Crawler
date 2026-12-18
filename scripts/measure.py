#!/usr/bin/env python3
"""Measure travel over a timed interval using Gazebo's stamped rear-plate pose."""
import argparse
import csv
import math
import sys
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.utilities import remove_ros_args
from std_srvs.srv import Empty


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--reset', action='store_true', help='Call /reset_simulation before measuring')
    parser.add_argument('--start', type=float, default=3.0, help='Start time in sim seconds after reset')
    parser.add_argument('--duration', type=float, default=16.0, help='Trial length in sim seconds')
    parser.add_argument('--timeout', type=float, default=120.0, help='Wall time limit in seconds')
    parser.add_argument('--csv', help='Write time and measured rear-plate pose to a new CSV file')
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])
    if (not all(map(math.isfinite, [args.start, args.duration, args.timeout])) or
            args.start < 0 or args.duration <= 0 or args.timeout <= 0):
        parser.error('Provide a nonnegative start and positive duration and timeout.')

    rclpy.init()
    node = rclpy.create_node('crawler_measure')
    samples = []
    latest = None

    def record(msg):
        nonlocal latest
        stamp = msg.header.stamp
        t = stamp.sec + stamp.nanosec * 1e-9
        pose = msg.pose.pose
        q = pose.orientation
        yaw = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.z*q.z + q.y*q.y))
        if latest is not None and t < latest:
            samples.clear()
        latest = t
        if t + 1e-6 >= args.start:
            samples.append((t, pose.position.x, pose.position.y, pose.position.z, yaw))

    node.create_subscription(Odometry, '/crawler/odom', record, 100)
    try:
        if args.reset:
            service = node.create_client(Empty, '/reset_simulation')
            if not service.wait_for_service(timeout_sec=12.0):
                raise SystemExit('No /reset_simulation service. Start the simulation first.')
            request = service.call_async(Empty.Request())
            rclpy.spin_until_future_complete(node, request, timeout_sec=10.0)
            if not request.done() or request.result() is None:
                raise SystemExit('Gazebo reset failed.')
            latest = None
            samples.clear()
        deadline = time.monotonic() + args.timeout
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
            if len(samples) >= 2 and samples[-1][0] >= args.start + args.duration - 1e-6:
                break
        else:
            raise SystemExit('Trial timed out. Verify /crawler/odom and unpause Gazebo.')
        a, b = samples[0], samples[-1]
        if a[0] - args.start > 0.05:
            raise SystemExit('Missed the start of the trial. Repeat with --reset or set --start.')
        dt = b[0] - a[0]
        dx, dy = (b[1] - a[1])*1000, (b[2] - a[2])*1000
        print(f'{dt:.3f} s   dx {dx:.2f} mm   dy {dy:.2f} mm   '
              f'mean x speed {dx/dt:.2f} mm/s   heading {math.degrees(b[4]):.2f} deg')
        if args.csv:
            with open(args.csv, 'x', newline='', encoding='utf-8') as output:
                writer = csv.writer(output)
                writer.writerow(['sim_time_s', 'rear_x_m', 'rear_y_m', 'rear_z_m', 'yaw_rad'])
                writer.writerows(samples)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
