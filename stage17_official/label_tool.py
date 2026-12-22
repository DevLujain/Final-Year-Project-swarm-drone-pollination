#!/usr/bin/env python3
"""Simple local box-correction tool (no CVAT needed).

  python3 label_tool.py                 # round-2 pictures in retrain/images_b
Opens each picture with the model's boxes already drawn (yellow).

  mouse  left-drag      draw a new box around a missed flower
         right-click    delete the box under the cursor (wrong box)
  keys   d / space      next picture        a   previous picture
         u              undo last new box   c   clear ALL boxes on this picture
         q              save and quit
Saves automatically when you change picture or quit, to retrain/labels_b/.
Maximise the window to see the flowers bigger.
"""
import os, sys
import cv2

R = os.path.expanduser('~/Desktop/FYP/retrain')
IMG = os.path.join(R, sys.argv[1] if len(sys.argv) > 1 else 'images_b')
OUT = os.path.join(R, sys.argv[2] if len(sys.argv) > 2 else 'labels_b')
PRE = os.path.join(R, 'prelabels')
os.makedirs(OUT, exist_ok=True)
files = sorted(f for f in os.listdir(IMG) if f.endswith('.jpg'))
if not files:
    sys.exit(f'no pictures in {IMG}')


def load(fn, w, h):
    stem = fn[:-4] + '.txt'
    src = os.path.join(OUT, stem) if os.path.isfile(os.path.join(OUT, stem)) else os.path.join(PRE, stem)
    boxes = []
    if os.path.isfile(src):
        for line in open(src):
            p = line.split()
            if len(p) >= 5:
                xc, yc, bw, bh = (float(v) for v in p[1:5])
                boxes.append([(xc - bw / 2) * w, (yc - bh / 2) * h, (xc + bw / 2) * w, (yc + bh / 2) * h])
    return boxes


def save(fn, boxes, w, h):
    with open(os.path.join(OUT, fn[:-4] + '.txt'), 'w') as f:
        for x1, y1, x2, y2 in boxes:
            x1, x2 = sorted((max(0, x1), min(w, x2))); y1, y2 = sorted((max(0, y1), min(h, y2)))
            if x2 - x1 >= 3 and y2 - y1 >= 3:
                f.write(f'0 {(x1 + x2) / 2 / w:.6f} {(y1 + y2) / 2 / h:.6f} {(x2 - x1) / w:.6f} {(y2 - y1) / h:.6f}\n')


state = {'i': 0, 'drag': None, 'cur': None, 'added': []}


def open_pic(i):
    state['i'] = i
    state['img'] = cv2.imread(os.path.join(IMG, files[i]))
    h, w = state['img'].shape[:2]
    state['boxes'] = load(files[i], w, h)
    state['added'] = []


def mouse(ev, x, y, flags, _):
    if ev == cv2.EVENT_LBUTTONDOWN:
        state['drag'] = (x, y); state['cur'] = (x, y)
    elif ev == cv2.EVENT_MOUSEMOVE and state['drag']:
        state['cur'] = (x, y)
    elif ev == cv2.EVENT_LBUTTONUP and state['drag']:
        x0, y0 = state['drag']
        if abs(x - x0) >= 3 and abs(y - y0) >= 3:
            state['boxes'].append([min(x0, x), min(y0, y), max(x0, x), max(y0, y)])
            state['added'].append(state['boxes'][-1])
        state['drag'] = None
    elif ev == cv2.EVENT_RBUTTONDOWN:
        hits = [b for b in state['boxes'] if b[0] <= x <= b[2] and b[1] <= y <= b[3]]
        if hits:
            state['boxes'].remove(min(hits, key=lambda b: (b[2] - b[0]) * (b[3] - b[1])))


def draw():
    v = state['img'].copy()
    for x1, y1, x2, y2 in state['boxes']:
        cv2.rectangle(v, (int(x1), int(y1)), (int(x2), int(y2)), (0, 230, 255), 1)
    if state['drag'] and state['cur']:
        cv2.rectangle(v, state['drag'], state['cur'], (0, 255, 0), 1)
    txt = (f'{state["i"] + 1}/{len(files)}  {files[state["i"]]}  boxes {len(state["boxes"])}   '
           f'drag=add  right-click=delete  d=next a=back u=undo c=clear q=quit')
    cv2.rectangle(v, (0, 0), (v.shape[1], 22), (0, 0, 0), -1)
    cv2.putText(v, txt, (5, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1, cv2.LINE_AA)
    return v


win = 'label tool - Stage 17'
cv2.namedWindow(win, cv2.WINDOW_NORMAL)
cv2.resizeWindow(win, 1100, 1100)
cv2.setMouseCallback(win, mouse)
open_pic(0)
while True:
    cv2.imshow(win, draw())
    k = cv2.waitKey(20) & 0xFF
    h, w = state['img'].shape[:2]
    if k in (ord('d'), ord(' '), ord('a'), ord('q')):
        save(files[state['i']], state['boxes'], w, h)
        if k == ord('q'):
            break
        j = state['i'] + (1 if k != ord('a') else -1)
        open_pic(min(max(j, 0), len(files) - 1))
    elif k == ord('u') and state['added']:
        b = state['added'].pop()
        if b in state['boxes']:
            state['boxes'].remove(b)
    elif k == ord('c'):
        state['boxes'] = []
    if cv2.getWindowProperty(win, cv2.WND_PROP_VISIBLE) < 1:
        save(files[state['i']], state['boxes'], w, h)
        break
cv2.destroyAllWindows()
done = sum(1 for f in files if os.path.isfile(os.path.join(OUT, f[:-4] + '.txt')))
print(f'saved: {done}/{len(files)} pictures in {OUT}')
