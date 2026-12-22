#!/usr/bin/env python3
"""Step 3: train the new bloom-check model (YOLO26 classifier) and compare.

Trains on readiness/sorted/train, measures on readiness/sorted/test (the
mission video, never trained on). Compares three ways of deciding "ready":
  colour rule   petals-open colour check used in the mission so far
  old model     readiness_best.pt (Semester 1, close-up photos)
  new model     YOLO26 classifier trained on aerial crops
New model: ~/Desktop/FYP/ros2_ws/readiness_video_cls.pt
"""
import argparse, glob, os, random, shutil

import cv2
import numpy as np
from ultralytics import YOLO

FYP = os.path.expanduser('~/Desktop/FYP')
R = os.path.join(FYP, 'readiness')
CLASSES = ('bloom_ready', 'not_ready')


def open_rule(img, thresh=0.12):
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    return 'bloom_ready' if (cv2.inRange(hsv, (15, 90, 110), (40, 255, 255)) > 0).mean() >= thresh else 'not_ready'


def score(name, preds, truth):
    preds, truth = np.array(preds), np.array(truth)
    acc = (preds == truth).mean()
    rec = {c: (f'{((preds == c) & (truth == c)).sum() / (truth == c).sum():14.3f}' if (truth == c).any() else f'{"-":>14s}')
           for c in CLASSES}
    return f'{name:14s}{acc:10.3f}{rec["bloom_ready"]}{rec["not_ready"]}'


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--base', default='yolo26n-cls.pt', help='falls back to yolo11n-cls.pt')
    p.add_argument('--epochs', type=int, default=60)
    p.add_argument('--imgsz', type=int, default=224)
    p.add_argument('--eval-only', action='store_true', help='skip training, only compare (uses the saved model)')
    p.add_argument('--max-per-class', type=int, default=1200, help='cap training crops per class (balance)')
    a = p.parse_args()

    ds = os.path.join(R, 'dataset')
    shutil.rmtree(ds, ignore_errors=True)
    n = {}
    for c in CLASSES:
        tr = sorted(glob.glob(os.path.join(R, 'sorted', 'train', c, '*.jpg')))
        random.Random(0).shuffle(tr)
        tr = tr[:int(a.max_per_class * 1.25)]
        nv = max(1, len(tr) // 5)
        parts = {'val': tr[:nv], 'train': tr[nv:],
                 'test': sorted(glob.glob(os.path.join(R, 'sorted', 'test', c, '*.jpg')))}
        for s, fs in parts.items():
            os.makedirs(os.path.join(ds, s, c), exist_ok=True)
            for f in fs:
                shutil.copy(f, os.path.join(ds, s, c))
            n[(s, c)] = len(fs)
    print('crops:', {f'{s}/{c}': v for (s, c), v in n.items()})
    if min(n[('train', c)] for c in CLASSES) < 10:
        print('WARNING: fewer than 10 training crops in a class - the result will be weak.')

    new_path = os.path.join(FYP, 'ros2_ws', 'readiness_video_cls.pt')
    if not a.eval_only:
        train_model(a, ds, new_path)
    compare(a, ds, new_path)


def batched(model, imgs, **kw):
    out = []
    for i in range(0, len(imgs), 32):            # small batches: avoids running out of GPU memory
        out += model.predict(imgs[i:i + 32], verbose=False, **kw)
    return out


def train_model(a, ds, new_path):
    try:
        model = YOLO(a.base)
    except Exception:
        print(f'{a.base} not available, using yolo11n-cls.pt'); model = YOLO('yolo11n-cls.pt')
    model.train(data=ds, epochs=a.epochs, imgsz=a.imgsz, batch=32, workers=2, patience=15,
                project=os.path.join(R, 'runs'), name='readiness_cls', exist_ok=True)
    best = os.path.join(R, 'runs', 'readiness_cls', 'weights', 'best.pt')
    shutil.copy(best, new_path)


def compare(a, ds, new_path):

    test = [(f, c) for c in CLASSES for f in sorted(glob.glob(os.path.join(ds, 'test', c, '*.jpg')))]
    if not test:
        print('no test crops sorted - skipped the comparison'); return
    imgs = [cv2.imread(f) for f, _ in test]
    truth = [c for _, c in test]
    preds = {'colour rule': [open_rule(i) for i in imgs]}
    old = os.path.join(FYP, 'ros2_ws', 'readiness_best.pt')
    if os.path.isfile(old):
        om, op = YOLO(old), []
        for res in batched(om, imgs, imgsz=320, conf=0.25):
            b = res.obb if getattr(res, 'obb', None) is not None else res.boxes
            op.append(res.names[int(b.cls[int(b.conf.argmax())])] if b is not None and len(b) else 'not_ready')
        preds['old model'] = op
    nm = YOLO(new_path)
    preds['new model'] = [r.names[r.probs.top1] for r in batched(nm, imgs, imgsz=a.imgsz)]
    old_src = np.array([os.path.basename(f).startswith('old_') for f, _ in test])
    rows = []
    for title, mask in ((f'ALL test crops ({len(test)})', np.ones(len(test), bool)),
                        (f'AERIAL mission-video crops ({(~old_src).sum()})', ~old_src),
                        (f'OLD dataset crops ({old_src.sum()})', old_src)):
        if not mask.any():
            continue
        t_ = [x for x, m in zip(truth, mask) if m]
        rows += [f'--- {title}: {t_.count("bloom_ready")} ready, {t_.count("not_ready")} not ready ---',
                 f'{"":14s}{"accuracy":>10s}{"recall ready":>14s}{"recall not":>14s}']
        rows += [score(k, [x for x, m in zip(v, mask) if m], t_) for k, v in preds.items()]
    rows.append(f'new model: {new_path}')
    open(os.path.join(R, 'result.txt'), 'w').write('\n'.join(rows) + '\n')
    print('\n' + '\n'.join(rows))


if __name__ == '__main__':
    main()
