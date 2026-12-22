#!/usr/bin/env python3
"""Step 1 of retraining: frames + pre-labels for correction in CVAT.

Takes frames from the field video and lets the CURRENT model draw its boxes
on them (pre-labels). You then only add the flowers it missed and delete
wrong boxes, instead of drawing everything from zero.

Split (honest evaluation):
  test_*  frames from the mission segment (first --test-seconds): used ONLY
          to measure before/after, never for training
  train_* frames from the rest of the video

  python3 make_dataset.py ~/Desktop/FYP/videos/input/ql6y2NlJwUg.mp4
Output in ~/Desktop/FYP/retrain/:
  images/              the frames (upload these to CVAT as a new task)
  cvat_prelabels.zip   the boxes (upload to that task: Upload annotations, YOLO 1.1)
"""
import argparse, os, shutil, zipfile

import cv2
import numpy as np
from ultralytics import YOLO

from video_analyze import boxes_of, DEFAULT_DET, FYP


def main():
    p = argparse.ArgumentParser()
    p.add_argument('video')
    p.add_argument('--model', default=DEFAULT_DET)
    p.add_argument('--train-video', action='append', default=[],
                   help='other video(s) or YouTube links for the training frames (repeatable)')
    p.add_argument('--train-frames', type=int, default=24)
    p.add_argument('--test-frames', type=int, default=4)
    p.add_argument('--tile', type=int, default=960,
                   help='training frames from --train-video are cut to a square tile of this size '
                        '(dense 4K frames have 300+ flowers; a tile has ~30-80, quick to correct). 0 = full frame')
    p.add_argument('--test-seconds', type=float, default=11.0, help='mission segment kept for testing')
    p.add_argument('--conf', type=float, default=0.15)
    p.add_argument('--imgsz', type=int, default=1280)
    p.add_argument('--append', action='store_true',
                   help='keep the frames already in retrain/images (round 2); the new zip holds only the new frames')
    p.add_argument('--tag', default='', help='name prefix for this round, e.g. b (avoids clashing names)')
    a = p.parse_args()

    out = os.path.join(FYP, 'retrain')
    img_dir = os.path.join(out, 'images')
    lab_dir = os.path.join(out, 'prelabels')
    for d in (img_dir, lab_dir):
        if not a.append:
            shutil.rmtree(d, ignore_errors=True)
        os.makedirs(d, exist_ok=True)

    from video_analyze import fetch
    cap = cv2.VideoCapture(fetch(a.video))
    fps = cap.get(cv2.CAP_PROP_FPS) or 25.0
    total = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
    seg = min(total, int(a.test_seconds * fps))
    print(f'video: {total} frames ({total / fps:.0f} s); test segment = first {seg} frames')
    if total - seg < fps * 5:
        print('WARNING: the video has almost nothing after the test segment; '
              'train frames will be taken from inside it (evaluation less strict).')
        train_idx = np.linspace(0, total - 1, a.train_frames + a.test_frames, dtype=int)
        test_idx = train_idx[1::4][:a.test_frames]
        train_idx = [i for i in train_idx if i not in set(test_idx)]
    else:
        test_idx = np.linspace(0, seg - 1, a.test_frames, dtype=int)
        train_idx = np.linspace(seg + int(fps), total - 1, a.train_frames, dtype=int)

    # training frames from other video(s): the whole length, split evenly
    jobs = []
    if a.train_video:
        per = max(1, a.train_frames // len(a.train_video))
        for vi, tv in enumerate(a.train_video):
            c2 = cv2.VideoCapture(fetch(tv))
            n2 = int(c2.get(cv2.CAP_PROP_FRAME_COUNT))
            jobs.append(('train', c2, np.linspace(0, n2 - 1, per, dtype=int), f'{a.tag}v{vi + 1}_'))
            print(f'train video {vi + 1}: {n2} frames')
    else:
        jobs.append(('train', cap, train_idx, ''))
    if a.test_frames > 0:
        jobs.append(('test', cap, test_idx, a.tag))

    model = YOLO(os.path.expanduser(a.model))
    names = []
    for tag, vc, idxs, pre in jobs:
        for fi in idxs:
            vc.set(cv2.CAP_PROP_POS_FRAMES, int(fi))
            ok, frame = vc.read()
            if not ok:
                continue
            if tag == 'train' and pre and a.tile and min(frame.shape[:2]) > a.tile:
                h0, w0 = frame.shape[:2]
                rng = np.random.default_rng(int(fi))
                y = int(rng.integers(0, h0 - a.tile)); x = int(rng.integers(0, w0 - a.tile))
                frame = frame[y:y + a.tile, x:x + a.tile].copy()
            H, W = frame.shape[:2]
            name = f'{tag}_{pre}{int(fi):05d}'
            cv2.imwrite(os.path.join(img_dir, name + '.jpg'), frame, [cv2.IMWRITE_JPEG_QUALITY, 95])
            r = model.predict(frame, conf=a.conf, imgsz=a.imgsz, max_det=2000, verbose=False)[0]
            xyxy, _, _, _, _ = boxes_of(r)
            with open(os.path.join(lab_dir, name + '.txt'), 'w') as f:
                for x1, y1, x2, y2 in xyxy:
                    x1, y1, x2, y2 = max(0, x1), max(0, y1), min(W, x2), min(H, y2)
                    f.write(f'0 {(x1 + x2) / 2 / W:.6f} {(y1 + y2) / 2 / H:.6f} '
                            f'{(x2 - x1) / W:.6f} {(y2 - y1) / H:.6f}\n')
            names.append(name)
            print(f'  {name}: {len(xyxy)} pre-labels')
    cap.release()

    zpath = os.path.join(out, f'cvat_prelabels{("_" + a.tag) if a.tag else ""}.zip')
    with zipfile.ZipFile(zpath, 'w') as z:
        z.writestr('obj.names', 'sunflower\n')
        z.writestr('obj.data', 'classes = 1\nnames = data/obj.names\ntrain = data/train.txt\n')
        z.writestr('train.txt', ''.join(f'data/obj_train_data/{n}.jpg\n' for n in names))
        for n in names:
            z.write(os.path.join(lab_dir, n + '.txt'), f'obj_train_data/{n}.txt')
    print(f'\n{len(names)} frames -> {img_dir}\npre-labels -> {zpath}')


if __name__ == '__main__':
    main()
