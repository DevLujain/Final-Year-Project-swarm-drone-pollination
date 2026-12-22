#!/usr/bin/env python3
"""Step 3 of retraining: fine-tune sunflower_best.pt on the corrected frames.

  python3 train_detector.py export1.zip [export2.zip | labels_folder ...]

1. Reads the corrected boxes exported from CVAT (format YOLO 1.1).
2. Builds the dataset: train_* frames -> train (last 20% -> val),
   test_* frames (mission segment) -> test, never trained on.
3. Measures the ORIGINAL model on the test frames (before).
4. Fine-tunes sunflower_best.pt (OBB) on the video frames.
5. Measures the NEW model on the same test frames (after) and prints the table.
New model: ~/Desktop/FYP/ros2_ws/sunflower_video_best.pt
"""
import argparse, glob, os, shutil, zipfile

import yaml
from ultralytics import YOLO

FYP = os.path.expanduser('~/Desktop/FYP')
OUT = os.path.join(FYP, 'retrain')
BASE = os.path.join(FYP, 'ros2_ws', 'sunflower_best.pt')


def to_obb(line):
    """YOLO box 'c xc yc w h' -> OBB polygon 'c x1 y1 x2 y2 x3 y3 x4 y4' (normalised)."""
    c, xc, yc, w, h = line.split()[:5]
    xc, yc, w, h = map(float, (xc, yc, w, h))
    x1, y1, x2, y2 = xc - w / 2, yc - h / 2, xc + w / 2, yc + h / 2
    pts = [(x1, y1), (x2, y1), (x2, y2), (x1, y2)]
    return '0 ' + ' '.join(f'{min(max(v, 0), 1):.6f}' for pt in pts for v in pt)


def metrics(model_path, data, imgsz):
    m = YOLO(model_path).val(data=data, split='test', imgsz=imgsz, batch=2, plots=False, verbose=False)
    d = m.results_dict
    get = lambda k: next((v for kk, v in d.items() if kk.startswith(k)), float('nan'))
    return get('metrics/precision'), get('metrics/recall'), get('metrics/mAP50(')


def main():
    p = argparse.ArgumentParser()
    p.add_argument('cvat_zip', nargs='+')
    p.add_argument('--base', default=BASE)
    p.add_argument('--epochs', type=int, default=80)
    p.add_argument('--imgsz', type=int, default=1280)
    p.add_argument('--batch', type=int, default=4)
    a = p.parse_args()

    fixed = os.path.join(OUT, 'labels_fixed')
    shutil.rmtree(fixed, ignore_errors=True)
    labels = {}
    for zi, zp in enumerate(a.cvat_zip):
        zp_ = os.path.expanduser(zp)
        if os.path.isdir(zp_):                        # a folder from label_tool.py
            d = zp_
        else:
            d = os.path.join(fixed, f'z{zi}')
            with zipfile.ZipFile(zp_) as z:
                z.extractall(d)
        found = {os.path.splitext(os.path.basename(f))[0]: f
                 for f in glob.glob(os.path.join(d, '**', '*.txt'), recursive=True)
                 if os.path.basename(f).startswith(('train_', 'test_'))}
        # frames listed in train.txt without a label file = no flowers (negatives)
        for lst in glob.glob(os.path.join(d, '**', 'train.txt'), recursive=True):
            for line in open(lst):
                n = os.path.splitext(os.path.basename(line.strip()))[0]
                if n.startswith(('train_', 'test_')) and n not in found:
                    empty = os.path.join(d, n + '.txt')
                    open(empty, 'w').close()
                    found[n] = empty
        new = 0
        for n, f in found.items():                    # first zip wins for a frame in both
            if n not in labels:
                labels[n] = f; new += 1
        print(f'{zp}: {len(found)} frames ({new} new)')
    if not labels:
        raise SystemExit('no train_*/test_* label files in the zip - export as "YOLO 1.1"')

    ds = os.path.join(OUT, 'dataset')
    shutil.rmtree(ds, ignore_errors=True)
    import random
    train = sorted(n for n in labels if n.startswith('train_'))
    random.Random(0).shuffle(train)                   # val drawn from every clip
    n_val = max(1, len(train) // 5)
    split = {n: 'train' for n in train[n_val:]}
    split.update({n: 'val' for n in train[:n_val]})
    split.update({n: 'test' for n in labels if n.startswith('test_')})
    boxes = {'train': 0, 'val': 0, 'test': 0}
    for n, s in split.items():
        img = os.path.join(OUT, 'images', n + '.jpg')
        if not os.path.isfile(img):
            print(f'  skip {n}: image missing'); continue
        for sub in ('images', 'labels'):
            os.makedirs(os.path.join(ds, sub, s), exist_ok=True)
        shutil.copy(img, os.path.join(ds, 'images', s, n + '.jpg'))
        lines = [to_obb(l) for l in open(labels[n]) if l.strip()]
        boxes[s] += len(lines)
        with open(os.path.join(ds, 'labels', s, n + '.txt'), 'w') as f:
            f.write('\n'.join(lines) + ('\n' if lines else ''))
    print(f'dataset: { {s: sum(1 for v in split.values() if v == s) for s in boxes} } frames, {boxes} boxes')

    base_names = YOLO(a.base).names
    data = os.path.join(ds, 'data.yaml')
    with open(data, 'w') as f:
        yaml.safe_dump({'path': ds, 'train': 'images/train', 'val': 'images/val', 'test': 'images/test',
                        'names': {0: base_names.get(0, 'sunflower')}}, f)

    print('\nBEFORE: original model on the test frames ...')
    before = metrics(a.base, data, a.imgsz)

    print('\nfine-tuning ...')
    YOLO(a.base).train(data=data, epochs=a.epochs, imgsz=a.imgsz, batch=a.batch, workers=2,
                       freeze=10, lr0=0.002, patience=20, degrees=15, fliplr=0.5,
                       project=os.path.join(OUT, 'runs'), name='sunflower_video', exist_ok=True)
    best = os.path.join(OUT, 'runs', 'sunflower_video', 'weights', 'best.pt')
    new_path = os.path.join(FYP, 'ros2_ws', 'sunflower_video_best.pt')
    shutil.copy(best, new_path)

    print('\nAFTER: new model on the same test frames ...')
    after = metrics(new_path, data, a.imgsz)

    rows = ['--- retraining result (test frames from the mission segment, never trained on) ---',
            f'{"":12s}{"precision":>10s}{"recall":>10s}{"mAP50":>10s}',
            f'{"before":12s}{before[0]:10.3f}{before[1]:10.3f}{before[2]:10.3f}',
            f'{"after":12s}{after[0]:10.3f}{after[1]:10.3f}{after[2]:10.3f}',
            f'new model: {new_path}']
    open(os.path.join(OUT, 'result.txt'), 'w').write('\n'.join(rows) + '\n')
    print('\n' + '\n'.join(rows))


if __name__ == '__main__':
    main()
