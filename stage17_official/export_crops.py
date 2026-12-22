#!/usr/bin/env python3
"""Step 1 of retraining the bloom check: cut flower crops out of videos.

The retrained detector finds the flowers; each one is cut out (with a margin)
and saved as a small picture to be sorted by hand into ready / not ready.

  # training crops from the free clips
  python3 export_crops.py --split train 12843507-uhd_3840_2160_30fps.mp4 13927622_3840_2160_30fps.mp4
  # test crops from the mission video (only used to measure, never to train)
  python3 export_crops.py --split test ~/Desktop/FYP/videos/input/ql6y2NlJwUg.mp4
Output: ~/Desktop/FYP/readiness/unsorted/<split>/
"""
import argparse, os

import cv2
import numpy as np
from ultralytics import YOLO

from video_analyze import boxes_of, FYP

R = os.path.join(FYP, 'readiness')


def main():
    p = argparse.ArgumentParser()
    p.add_argument('videos', nargs='+')
    p.add_argument('--split', choices=['train', 'test'], required=True)
    p.add_argument('--model', default=os.path.join(FYP, 'ros2_ws', 'sunflower_video_best.pt'))
    p.add_argument('--every', type=int, default=15, help='use every Nth frame')
    p.add_argument('--conf', type=float, default=0.3)
    p.add_argument('--imgsz', type=int, default=1280)
    p.add_argument('--min-size', type=int, default=28, help='skip flowers smaller than this (pixels)')
    p.add_argument('--max-crops', type=int, default=250, help='per video')
    a = p.parse_args()

    out = os.path.join(R, 'unsorted', a.split)
    os.makedirs(out, exist_ok=True)
    model = YOLO(os.path.expanduser(a.model))
    rng = np.random.default_rng(0)
    for vi, v in enumerate(a.videos):
        cap = cv2.VideoCapture(os.path.expanduser(v))
        n = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
        stem = os.path.splitext(os.path.basename(v))[0][:12]
        cands = []
        for fi in range(0, n, a.every):
            cap.set(cv2.CAP_PROP_POS_FRAMES, fi)
            ok, frame = cap.read()
            if not ok:
                break
            H, W = frame.shape[:2]
            r = model.predict(frame, conf=a.conf, imgsz=a.imgsz, max_det=2000, verbose=False)[0]
            xyxy, _, _, _, _ = boxes_of(r)
            for j, (x1, y1, x2, y2) in enumerate(xyxy):
                s = max(x2 - x1, y2 - y1)
                if s < a.min_size or s > 0.25 * min(H, W):
                    continue
                m = 0.2 * s
                c = frame[int(max(0, y1 - m)):int(min(H, y2 + m)), int(max(0, x1 - m)):int(min(W, x2 + m))]
                if c.size:
                    cands.append((fi, j, c))
        cap.release()
        # spread the kept crops over the whole video
        keep = cands if len(cands) <= a.max_crops else \
            [cands[i] for i in sorted(rng.choice(len(cands), a.max_crops, replace=False))]
        for fi, j, c in keep:
            cv2.imwrite(os.path.join(out, f'{stem}_{fi:05d}_{j:03d}.jpg'), c)
        print(f'{v}: {len(cands)} flowers found, {len(keep)} crops saved')
    print(f'-> {out}  (sort them with: python3 sort_crops.py {a.split})')


if __name__ == '__main__':
    main()
