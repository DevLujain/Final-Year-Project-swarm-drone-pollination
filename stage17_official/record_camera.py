#!/usr/bin/env python3
"""Record any ROS 2 image topic to an MP4 file. Stop with Ctrl+C.

  python3 record_camera.py /yolo/drone_0/debug_image
  python3 record_camera.py /perception/drone_0/debug_image --seconds 120
Saves to ~/Desktop/FYP/videos/<topic>_<time>.mp4
"""
import argparse, os, time

import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from ros_img import to_cv


class Recorder(Node):
    def __init__(self, topic, fps, out):
        super().__init__('stage17_recorder')
        self.fps, self.out = fps, out
        self.writer, self.n = None, 0
        self.create_subscription(Image, topic, self.cb, qos_profile_sensor_data)
        self.get_logger().info(f'recording {topic} -> {out}')

    def cb(self, msg):
        frame = to_cv(msg)
        if self.writer is None:
            h, w = frame.shape[:2]
            self.writer = cv2.VideoWriter(self.out, cv2.VideoWriter_fourcc(*'mp4v'),
                                          self.fps, (w, h))
        self.writer.write(frame)
        self.n += 1

    def close(self):
        if self.writer is not None:
            self.writer.release()
        print(f'saved {self.n} frames to {self.out}')


def main():
    p = argparse.ArgumentParser()
    p.add_argument('topic')
    p.add_argument('--fps', type=float, default=15.0)
    p.add_argument('--seconds', type=float, default=0, help='0 = until Ctrl+C')
    a = p.parse_args()
    d = os.path.expanduser('~/Desktop/FYP/videos')
    os.makedirs(d, exist_ok=True)
    name = a.topic.strip('/').replace('/', '_')
    out = os.path.join(d, f'{name}_{time.strftime("%Y%m%d_%H%M%S")}.mp4')
    rclpy.init()
    node = Recorder(a.topic, a.fps, out)
    t0 = time.time()
    try:
        while rclpy.ok() and (a.seconds <= 0 or time.time() - t0 < a.seconds):
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
