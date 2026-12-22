#!/usr/bin/env python3
"""Add crops from the Semester 1 readiness dataset (it has not_ready flowers).

Reads the dataset's data.yaml, cuts every labelled flower out of its pictures
and adds them to readiness/sorted/. Pictures in the dataset's own test split
(or 20% of pictures if it has none) go to the test set, the rest to training,
so no picture is in both.

  python3 import_old_readiness.py ~/Desktop/FYP/datasets/readiness_dataset/data.yaml
"""
import glob, os, random, sys
import cv2
import numpy as np
import yaml

R = os.path.expanduser('~/Desktop/FYP/readiness/sorted')
MAX_READY = 300            # cap on old 'ready' crops so they do not swamp the aerial ones

ypath = os.path.expanduser(sys.argv[1])
cfg = yaml.safe_load(open(ypath))
root = cfg.get('path') or os.path.dirname(ypath)
if not os.path.isabs(root):
    root = os.path.join(os.path.dirname(ypath), root)
names = cfg['names']
names = names if isinstance(names, dict) else dict(enumerate(names))
cls_map = {int(k): ('not_ready' if 'not' in str(v).lower() else 'bloom_ready') for k, v in names.items()}
print('classes:', names, '->', cls_map)


def images_of(entry):
    out = []
    for e in (entry if isinstance(entry, list) else [entry]):
        p = e if os.path.isabs(e) else os.path.join(root, e)
        if os.path.isdir(p):
            out += [f for f in glob.glob(os.path.join(p, '**', '*'), recursive=True)
                    if f.lower().endswith(('.jpg', '.jpeg', '.png', '.bmp'))]
        elif os.path.isfile(p):
            out += [l.strip() if os.path.isabs(l.strip()) else os.path.join(root, l.strip()) for l in open(p) if l.strip()]
    return out


splits = {s: images_of(cfg[s]) for s in ('train', 'val', 'test') if cfg.get(s)}
print({s: len(v) for s, v in splits.items()}, 'pictures')
if splits.get('test'):
    test_imgs = set(splits['test'])
else:
    allimg = sorted(set(sum(splits.values(), [])))
    random.Random(0).shuffle(allimg)
    test_imgs = set(allimg[:len(allimg) // 5])

crops = {('train', 'bloom_ready'): [], ('train', 'not_ready'): [], ('test', 'bloom_ready'): [], ('test', 'not_ready'): []}
for k_img, img_path in enumerate(sorted(set(sum(splits.values(), [])))):
    lab = os.path.splitext(img_path.replace(os.sep + 'images' + os.sep, os.sep + 'labels' + os.sep))[0] + '.txt'
    if not os.path.isfile(lab):
        continue
    img = cv2.imread(img_path)
    if img is None:
        continue
    H, W = img.shape[:2]
    split = 'test' if img_path in test_imgs else 'train'
    for j, line in enumerate(open(lab)):
        v = line.split()
        if len(v) < 5:
            continue
        c = cls_map.get(int(float(v[0])))
        nums = list(map(float, v[1:]))
        if len(nums) == 4:                       # xc yc w h
            xc, yc, bw, bh = nums
            x1, y1, x2, y2 = (xc - bw / 2) * W, (yc - bh / 2) * H, (xc + bw / 2) * W, (yc + bh / 2) * H
        else:                                    # polygon / OBB corners
            xs, ys = np.array(nums[0::2]) * W, np.array(nums[1::2]) * H
            x1, y1, x2, y2 = xs.min(), ys.min(), xs.max(), ys.max()
        s = max(x2 - x1, y2 - y1)
        if s < 16:
            continue
        m = 0.2 * s
        crop = img[int(max(0, y1 - m)):int(min(H, y2 + m)), int(max(0, x1 - m)):int(min(W, x2 + m))]
        if crop.size:
            crops[(split, c)].append((f'old_{k_img:05d}_{j:03d}.jpg', crop))

rng = random.Random(0)
for (split, c), items in crops.items():
    if c == 'bloom_ready' and len(items) > MAX_READY:
        items = rng.sample(items, MAX_READY if split == 'train' else MAX_READY // 4)
    d = os.path.join(R, split, c)
    os.makedirs(d, exist_ok=True)
    for name, crop in items:
        cv2.imwrite(os.path.join(d, name), crop)
    print(f'{split}/{c}: +{len(items)} old crops')
print({f'{s}/{c}': len(os.listdir(os.path.join(R, s, c))) for s in ('train', 'test') for c in ('bloom_ready', 'not_ready')},
      'crops in total')
