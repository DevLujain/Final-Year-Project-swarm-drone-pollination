#!/usr/bin/env python3
"""Stage 17 pollination camera: watch one drone pollinate from its downward camera.

Overlays the drone's live state on its camera image:
  GOTO_FLOWER (flying to the flower), DESCEND (approaching), BRUSH (pollinating),
  ASCEND_GENTLE / RETREAT (leaving), plus brush-to-flower distance (ToF sensor)
  and the number of flowers pollinated so far.
Saves one short MP4 clip per flower visit: 2 s before the approach starts,
through the brush contact, until it has climbed away.

  python3 pollination_cam.py --drone 0
  python3 pollination_cam.py --drone 0 --source yolo     # YOLO boxes as the base image
View live:  ros2 run rqt_image_view rqt_image_view /pollination_cam/drone_0/image
Clips:      ~/Desktop/FYP/videos/pollination/
"""
import argparse, math, os, time
from collections import deque

import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import Int32, String
from ros_img import to_cv, to_msg

WORKING = ('DESCEND', 'BRUSH', 'ASCEND_GENTLE', 'RETREAT')
LABEL = {'GOTO_FLOWER': ('FLYING TO FLOWER', (255, 170, 0)),
         'DESCEND': ('APPROACHING FLOWER', (0, 165, 255)),
         'BRUSH': ('POLLINATING', (60, 220, 60)),
         'ASCEND_GENTLE': ('LEAVING FLOWER', (220, 220, 220)),
         'RETREAT': ('LEAVING FLOWER', (220, 220, 220))}
SOURCES = {'raw': '/drone_{d}/camera/image_raw',
           'perception': '/perception/drone_{d}/debug_image',
           'yolo': '/yolo/drone_{d}/debug_image'}


class PollinationCam(Node):
    def __init__(self, d, source, fps, pre_s, post_s, record):
        super().__init__(f'pollination_cam_{d}')
        self.d, self.fps, self.record = d, fps, record
        self.state, self.full_state, self.pollinated, self.tof = '-', '-', 0, None
        self.arm = '-'
        self.buf = deque(maxlen=max(1, int(pre_s * fps)))
        self.post_n = int(post_s * fps)
        self.writer, self.tail, self.clips = None, 0, 0
        self.out_dir = os.path.expanduser('~/Desktop/FYP/videos/pollination')
        os.makedirs(self.out_dir, exist_ok=True)
        ns = f'drone_{d}'
        self.create_subscription(Image, SOURCES[source].format(d=d), self.on_image,
                                 qos_profile_sensor_data)
        self.create_subscription(String, f'/pollination/{ns}/state', self.on_state, 10)
        self.create_subscription(Int32, f'/pollination/{ns}/pollinated', self.on_poll, 10)
        self.create_subscription(String, f'/pollination/{ns}/arm', self.on_arm, 10)
        self.create_subscription(LaserScan, f'/{ns}/tof_brush/scan', self.on_tof,
                                 qos_profile_sensor_data)
        self.pub = self.create_publisher(Image, f'/pollination_cam/{ns}/image', 5)
        self.get_logger().info(f'drone_{d}: source={source}, clips -> {self.out_dir}')

    def on_state(self, m):
        self.full_state = m.data.strip()
        self.state = self.full_state.split()[0] if self.full_state else '-'

    def on_arm(self, m):
        self.arm = m.data

    def on_poll(self, m):
        self.pollinated = m.data

    def on_tof(self, m):
        r = [x for x in m.ranges if math.isfinite(x) and m.range_min <= x <= m.range_max]
        self.tof = min(r) if r else None

    def overlay(self, img):
        h, w = img.shape[:2]
        text, col = LABEL.get(self.state, (self.state, (200, 200, 200)))
        cv2.rectangle(img, (0, 0), (w, 70), (0, 0, 0), -1)
        cv2.putText(img, text, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.9, col, 2)
        info = f'drone_{self.d}   pollinated {self.pollinated}   arm {self.arm}'
        if self.tof is not None and self.state in WORKING + ('GOTO_FLOWER',):
            info += f'   brush-flower {self.tof:.2f} m'
        cv2.putText(img, info, (10, 58), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1)
        if self.writer is not None:
            cv2.circle(img, (w - 20, 20), 8, (0, 0, 255), -1)
        return img

    def on_image(self, msg):
        img = self.overlay(to_cv(msg))
        out = to_msg(img, msg.header)
        self.pub.publish(out)
        if not self.record:
            return
        working = self.state in WORKING
        if working and self.writer is None:
            self.clips += 1
            h, w = img.shape[:2]
            name = f'drone_{self.d}_visit{self.clips:03d}_{time.strftime("%H%M%S")}.mp4'
            self.path = os.path.join(self.out_dir, name)
            self.writer = cv2.VideoWriter(self.path, cv2.VideoWriter_fourcc(*'mp4v'),
                                          self.fps, (w, h))
            for f in self.buf:
                self.writer.write(f)
            self.buf.clear()
        if self.writer is not None:
            self.writer.write(img)
            self.tail = 0 if working else self.tail + 1
            if self.tail > self.post_n:
                self.writer.release()
                self.writer = None
                self.get_logger().info(f'saved {self.path}')
        else:
            self.buf.append(img)

    def close(self):
        if self.writer is not None:
            self.writer.release()


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--drone', type=int, default=0)
    p.add_argument('--source', choices=list(SOURCES), default='perception')
    p.add_argument('--fps', type=float, default=15.0, help='clip playback fps')
    p.add_argument('--pre', type=float, default=2.0, help='seconds kept before the approach')
    p.add_argument('--post', type=float, default=1.5, help='seconds kept after leaving')
    p.add_argument('--no-record', action='store_true', help='live view only, no clips')
    a = p.parse_args()
    rclpy.init()
    n = PollinationCam(a.drone, a.source, a.fps, a.pre, a.post, not a.no_record)
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.close()
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
