#!/usr/bin/env python3
"""Step 2: sort flower crops by hand (one key per picture).

  python3 sort_crops.py train      (then: python3 sort_crops.py test)
  r = READY      petals open, flower open and facing the camera
  n = NOT READY  bud, closed, petals not open yet, or wilted / spent
  x = skip       not a flower, too blurred or cut off
  z = undo last      q = quit (progress is kept; run again to continue)
"""
import os, shutil, sys
import cv2

R = os.path.expanduser('~/Desktop/FYP/readiness')
split = sys.argv[1] if len(sys.argv) > 1 else 'train'
src = os.path.join(R, 'unsorted', split)
dst = {ord('r'): os.path.join(R, 'sorted', split, 'bloom_ready'),
       ord('n'): os.path.join(R, 'sorted', split, 'not_ready'),
       ord('x'): os.path.join(R, 'sorted', split, '_skipped')}
for d in dst.values():
    os.makedirs(d, exist_ok=True)
files = sorted(f for f in os.listdir(src) if f.endswith('.jpg'))
if not files:
    sys.exit(f'nothing to sort in {src}')
win = 'sort crops - r ready, n not ready, x skip, z undo, q quit'
cv2.namedWindow(win, cv2.WINDOW_NORMAL)
cv2.resizeWindow(win, 520, 560)
done, i = [], 0
while i < len(files):
    img = cv2.imread(os.path.join(src, files[i]))
    h, w = img.shape[:2]
    s = 440 / max(h, w)
    big = cv2.resize(img, (int(w * s), int(h * s)), interpolation=cv2.INTER_CUBIC)
    pad = cv2.copyMakeBorder(big, 50, 10, 10, 10, cv2.BORDER_CONSTANT, value=(30, 30, 30))
    counts = {k: len(os.listdir(v)) for k, v in dst.items()}
    cv2.putText(pad, f'{i + 1}/{len(files)}   ready {counts[ord("r")]}  not ready {counts[ord("n")]}',
                (10, 32), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (255, 255, 255), 2)
    cv2.imshow(win, pad)
    k = cv2.waitKey(0) & 0xFF
    if k in dst:
        shutil.move(os.path.join(src, files[i]), os.path.join(dst[k], files[i]))
        done.append((files[i], dst[k]))
        files.pop(i)
    elif k == ord('z') and done:
        f, d = done.pop()
        shutil.move(os.path.join(d, f), os.path.join(src, f))
        files.insert(i, f)
    elif k == ord('q'):
        break
cv2.destroyAllWindows()
print({os.path.basename(v): len(os.listdir(v)) for v in dst.values()}, f'left to sort: {len(files)}')
