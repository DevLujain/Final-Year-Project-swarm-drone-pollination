#!/usr/bin/env python3
"""Stage 17 YOLO node: runs the trained sunflower model live on one drone's camera.

Shadow mode: it publishes detections and an annotated image, but does not
steer the drone (control still uses the HSV pipeline). This lets YOLO be
measured live, side by side with HSV, without changing the validated run H.

  python3 yolo_node.py --drone 0 --model ~/path/sunflower_best.pt
Topics out:
  /yolo/drone_N/debug_image   annotated camera image (view in rqt_image_view)
  /yolo/drone_N/detections    JSON: count, inference ms, boxes
"""
import argparse, json, os, time

import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String
from ros_img import to_cv, to_msg
from ultralytics import YOLO


class YoloNode(Node):
    def __init__(self, drone, model, conf, imgsz, device, readiness=None):
        super().__init__(f'yolo_drone_{drone}')
        self.model = YOLO(os.path.expanduser(model))
        self.ready_model = YOLO(os.path.expanduser(readiness)) if readiness else None
        self.conf, self.imgsz, self.device = conf, imgsz, device
        self.pub_img = self.create_publisher(Image, f'/yolo/drone_{drone}/debug_image', 5)
        self.pub_det = self.create_publisher(String, f'/yolo/drone_{drone}/detections', 10)
        self.create_subscription(Image, f'/drone_{drone}/camera/image_raw',
                                 self.cb, qos_profile_sensor_data)
        self.frames, self.ms_sum = 0, 0.0
        self.get_logger().info(f'YOLO ready: {model}  drone_{drone}  conf={conf}')

    def cb(self, msg):
        frame = to_cv(msg)
        t = time.time()
        kw = dict(conf=self.conf, imgsz=self.imgsz, verbose=False)
        if self.device:
            kw['device'] = self.device
        r = self.model.predict(frame, **kw)[0]
        ms = (time.time() - t) * 1000.0

        dets = []
        if getattr(r, 'obb', None) is not None and len(r.obb):
            for (x, y, w, h, a), c, k in zip(r.obb.xywhr.tolist(),
                                            r.obb.conf.tolist(), r.obb.cls.tolist()):
                dets.append({'cls': r.names[int(k)], 'conf': round(c, 3),
                             'x': round(x, 1), 'y': round(y, 1),
                             'w': round(w, 1), 'h': round(h, 1)})
        elif r.boxes is not None and len(r.boxes):
            for (x, y, w, h), c, k in zip(r.boxes.xywh.tolist(),
                                         r.boxes.conf.tolist(), r.boxes.cls.tolist()):
                dets.append({'cls': r.names[int(k)], 'conf': round(c, 3),
                             'x': round(x, 1), 'y': round(y, 1),
                             'w': round(w, 1), 'h': round(h, 1)})

        self.frames += 1
        self.ms_sum += ms
        if self.ready_model is None:
            out = r.plot()
        else:
            # bloom check on each box: green = ready (open), orange = not ready (bud)
            out = frame.copy()
            H, W = frame.shape[:2]
            crops = []
            for d in dets:
                m = 0.2 * max(d['w'], d['h'])
                x1, y1 = int(max(0, d['x'] - d['w'] / 2 - m)), int(max(0, d['y'] - d['h'] / 2 - m))
                x2, y2 = int(min(W, d['x'] + d['w'] / 2 + m)), int(min(H, d['y'] + d['h'] / 2 + m))
                crops.append(frame[y1:y2, x1:x2] if x2 - x1 > 4 and y2 - y1 > 4 else frame[0:8, 0:8])
            stages = [rr.names[rr.probs.top1] for rr in self.ready_model.predict(crops, imgsz=224, verbose=False)] if crops else []
            for d, st in zip(dets, stages):
                d['stage'] = st
                col = (60, 210, 60) if st == 'bloom_ready' else (0, 140, 255)
                p1 = (int(d['x'] - d['w'] / 2), int(d['y'] - d['h'] / 2))
                p2 = (int(d['x'] + d['w'] / 2), int(d['y'] + d['h'] / 2))
                cv2.rectangle(out, p1, p2, col, 2)
                cv2.putText(out, f'{"READY" if st == "bloom_ready" else "BUD"} {d["conf"]:.2f}', (p1[0], max(12, p1[1] - 4)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 2)
        cv2.putText(out, f'YOLO  {len(dets)} det  {ms:.0f} ms', (8, 24),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
        img = to_msg(out, msg.header)
        self.pub_img.publish(img)
        self.pub_det.publish(String(data=json.dumps(
            {'t': time.time(), 'n': len(dets), 'ms': round(ms, 1), 'dets': dets})))
        if self.frames % 100 == 0:
            self.get_logger().info(f'{self.frames} frames, mean {self.ms_sum / self.frames:.1f} ms')


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--drone', type=int, default=0)
    p.add_argument('--model', required=True)
    p.add_argument('--conf', type=float, default=0.25)
    p.add_argument('--imgsz', type=int, default=640)
    p.add_argument('--device', default='', help="'' auto, 0 = GPU, cpu")
    p.add_argument('--readiness', default='', help='bloom classifier (readiness_video_cls.pt): label READY / BUD')
    a = p.parse_args()
    rclpy.init()
    node = YoloNode(a.drone, a.model, a.conf, a.imgsz, a.device, a.readiness or None)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
