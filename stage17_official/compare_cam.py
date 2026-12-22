#!/usr/bin/env python3
"""Side-by-side live view and MP4: HSV perception (left) vs YOLO (right), one drone.

Needs the mission running and yolo_node.py running for the same drone.
  python3 compare_cam.py --drone 3            # records until Ctrl+C
  python3 compare_cam.py --drone 3 --seconds 120
View live:  ros2 run rqt_image_view rqt_image_view /compare/drone_3/image
Video:      ~/Desktop/FYP/videos/compare/drone_3_<time>.mp4
"""
import argparse, os, time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String

from ros_img import to_cv, to_msg


class Compare(Node):
    def __init__(self, d, fps, out):
        super().__init__(f'compare_cam_{d}')
        self.left = self.right = None
        self.state = '-'
        self.writer, self.fps, self.out, self.n = None, fps, out, 0
        self.create_subscription(Image, f'/perception/drone_{d}/debug_image', self.on_l, qos_profile_sensor_data)
        self.create_subscription(Image, f'/yolo/drone_{d}/debug_image', self.on_r, qos_profile_sensor_data)
        self.create_subscription(String, f'/pollination/drone_{d}/state', self.on_s, 10)
        self.pub = self.create_publisher(Image, f'/compare/drone_{d}/image', 5)
        self.create_timer(1.0 / fps, self.tick)
        self.d = d
        self.get_logger().info(f'comparing drone_{d}: HSV (left) vs YOLO (right) -> {out}')

    def on_l(self, m): self.left = to_cv(m)
    def on_r(self, m): self.right = to_cv(m)
    def on_s(self, m): self.state = m.data.split()[0] if m.data.strip() else '-'

    def tick(self):
        if self.left is None and self.right is None:
            return
        h = 480
        panes = []
        for img, title in ((self.left, 'HSV colour pipeline'), (self.right, 'YOLO (trained on real video)')):
            if img is None:
                img = np.zeros((h, int(h * 4 / 3), 3), np.uint8)
            img = cv2.resize(img, (int(img.shape[1] * h / img.shape[0]), h))
            cv2.rectangle(img, (0, h - 34), (img.shape[1], h), (0, 0, 0), -1)
            cv2.putText(img, title, (10, h - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
            panes.append(img)
        frame = np.hstack(panes)
        cv2.putText(frame, f'drone_{self.d}  {self.state}', (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)
        self.pub.publish(to_msg(frame))
        if self.writer is None:
            self.writer = cv2.VideoWriter(self.out, cv2.VideoWriter_fourcc(*'mp4v'), self.fps,
                                          (frame.shape[1], frame.shape[0]))
            self.size = (frame.shape[1], frame.shape[0])
        if (frame.shape[1], frame.shape[0]) == self.size:
            self.writer.write(frame); self.n += 1

    def close(self):
        if self.writer is not None:
            self.writer.release()
        print(f'saved {self.n} frames to {self.out}')


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--drone', type=int, default=3)
    p.add_argument('--fps', type=float, default=10.0)
    p.add_argument('--seconds', type=float, default=0)
    a = p.parse_args()
    d = os.path.expanduser('~/Desktop/FYP/videos/compare')
    os.makedirs(d, exist_ok=True)
    out = os.path.join(d, f'drone_{a.drone}_{time.strftime("%Y%m%d_%H%M%S")}.mp4')
    rclpy.init()
    n = Compare(a.drone, a.fps, out)
    t0 = time.time()
    try:
        while rclpy.ok() and (a.seconds <= 0 or time.time() - t0 < a.seconds):
            rclpy.spin_once(n, timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    finally:
        n.close(); n.destroy_node(); rclpy.try_shutdown()


if __name__ == '__main__':
    main()
