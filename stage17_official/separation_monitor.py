#!/usr/bin/env python3
"""
separation_monitor.py - Stage 17 inter-drone separation logger
==============================================================
Watches every drone's world pose and records the smallest distance between
any two drones. Purely an observer: it never commands anything and does not
read flower data (no-cheat safe).

Usage (separate terminal, ROS sourced, GZ_IP set):
    python3 separation_monitor.py --ros-args -p n_drones:=6

Outputs (in log_directory):
    separation_<ts>.csv          ts, min_dist_m, drone_a, drone_b, violating
    separation_summary_<ts>.txt  written on Ctrl+C: overall minimum, number of
                                 violation episodes, minimum per drone pair
A "violation episode" starts when the closest pair drops below threshold_m and
ends when every pair is back above it.
"""
import itertools
import math
import os
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from geometry_msgs.msg import PoseStamped


def min_pair(poses):
    """poses: {drone_id: (x, y, z)} -> (min_dist, a, b) or (None, None, None)."""
    best = (None, None, None)
    for a, b in itertools.combinations(sorted(poses), 2):
        d = math.dist(poses[a], poses[b])
        if best[0] is None or d < best[0]:
            best = (d, a, b)
    return best


class SeparationMonitor(Node):
    def __init__(self):
        super().__init__('separation_monitor')
        self.declare_parameter('n_drones', 2)
        self.declare_parameter('threshold_m', 1.0)
        self.declare_parameter('log_directory', '~/Desktop/FYP/mission_outputs/stage17')
        self.declare_parameter('rate_hz', 5.0)
        self.n = int(self.get_parameter('n_drones').value)
        self.thr = float(self.get_parameter('threshold_m').value)
        log_dir = Path(os.path.expanduser(str(self.get_parameter('log_directory').value)))
        log_dir.mkdir(parents=True, exist_ok=True)
        stamp = time.strftime('%Y%m%d_%H%M%S')
        self.csv_path = log_dir / f'separation_{stamp}.csv'
        self.sum_path = log_dir / f'separation_summary_{stamp}.txt'
        self.csv = open(self.csv_path, 'w')
        self.csv.write('ts,min_dist_m,drone_a,drone_b,violating\n')

        self.poses = {}
        self.overall = (None, None, None)          # (dist, a, b)
        self.pair_min = {}                         # (a,b) -> min dist
        self.episodes = 0
        self.in_violation = False
        self._rows = 0

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST)
        for i in range(self.n):
            self.create_subscription(PoseStamped, f'/model/drone_{i}/pose',
                                     lambda m, d=i: self._on_pose(d, m), qos)
        self.create_timer(1.0 / float(self.get_parameter('rate_hz').value), self._tick)
        self.get_logger().info(
            f'separation_monitor up: {self.n} drones, threshold {self.thr} m, log {self.csv_path}')

    def _on_pose(self, d, m):
        p = m.pose.position
        self.poses[d] = (p.x, p.y, p.z)

    def _tick(self):
        if len(self.poses) < 2:
            return
        dist, a, b = min_pair(self.poses)
        violating = dist < self.thr
        if violating and not self.in_violation:
            self.episodes += 1
            self.get_logger().warning(
                f'SEPARATION: D{a}-D{b} only {dist:.2f} m apart (< {self.thr} m)')
        self.in_violation = violating
        if self.overall[0] is None or dist < self.overall[0]:
            self.overall = (dist, a, b)
        for x, y in itertools.combinations(sorted(self.poses), 2):
            dd = math.dist(self.poses[x], self.poses[y])
            if (x, y) not in self.pair_min or dd < self.pair_min[(x, y)]:
                self.pair_min[(x, y)] = dd
        self.csv.write(f'{time.time():.3f},{dist:.3f},{a},{b},{int(violating)}\n')
        self._rows += 1
        if self._rows % 10 == 0:
            self.csv.flush()

    def write_summary(self):
        try:
            with open(self.sum_path, 'w') as f:
                f.write(f'drones: {self.n}   threshold: {self.thr} m\n')
                if self.overall[0] is None:
                    f.write('no data (fewer than 2 drones published a pose)\n')
                else:
                    f.write(f'overall minimum separation: {self.overall[0]:.3f} m '
                            f'(D{self.overall[1]}-D{self.overall[2]})\n')
                f.write(f'violation episodes (< {self.thr} m): {self.episodes}\n')
                f.write('minimum per pair (m):\n')
                for (a, b), d in sorted(self.pair_min.items(), key=lambda kv: kv[1]):
                    f.write(f'  D{a}-D{b}: {d:.3f}\n')
            self.get_logger().info(f'summary written: {self.sum_path}')
        except Exception as e:
            self.get_logger().warning(f'could not write summary: {e}')

    def destroy_node(self):
        try:
            self.csv.flush(); self.csv.close()
        except Exception:
            pass
        self.write_summary()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    n = SeparationMonitor()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
