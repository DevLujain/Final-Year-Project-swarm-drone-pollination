#!/usr/bin/env python3
"""Find suspiciously large boxes in the retraining labels (likely labelling slips)."""
import glob, os
root = os.path.expanduser('~/Desktop/FYP/retrain/dataset/labels')
n = 0
for f in sorted(glob.glob(os.path.join(root, '*', '*.txt'))):
    for i, line in enumerate(open(f)):
        v = list(map(float, line.split()[1:]))
        xs, ys = v[0::2], v[1::2]
        w, h = max(xs) - min(xs), max(ys) - min(ys)
        if w > 0.25 or h > 0.25:
            n += 1
            print(f'{os.path.basename(os.path.dirname(f))}/{os.path.basename(f)} line {i + 1}: '
                  f'box {w:.2f} x {h:.2f} of the picture')
print(f'{n} large boxes found' if n else 'no large boxes - labels look fine')
