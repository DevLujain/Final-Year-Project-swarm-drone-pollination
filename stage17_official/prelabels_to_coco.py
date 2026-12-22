#!/usr/bin/env python3
"""Check the round-2 pre-labels and write them as COCO JSON for CVAT.

  python3 prelabels_to_coco.py            (default: pictures in retrain/images_b)
Prints how many boxes each picture has, then writes
~/Desktop/FYP/retrain/prelabels_b_coco.json  -> CVAT: Upload annotations, format "COCO 1.0".
"""
import json, os, sys
import cv2

R = os.path.expanduser('~/Desktop/FYP/retrain')
img_dir = os.path.join(R, sys.argv[1] if len(sys.argv) > 1 else 'images_b')
lab_dir = os.path.join(R, 'prelabels')
images, anns, k = [], [], 0
for i, fn in enumerate(sorted(f for f in os.listdir(img_dir) if f.endswith('.jpg'))):
    h, w = cv2.imread(os.path.join(img_dir, fn)).shape[:2]
    images.append({'id': i + 1, 'file_name': fn, 'width': w, 'height': h})
    lab = os.path.join(lab_dir, fn[:-4] + '.txt')
    n = 0
    if os.path.isfile(lab):
        for line in open(lab):
            p = line.split()
            if len(p) < 5:
                continue
            xc, yc, bw, bh = (float(v) for v in p[1:5])
            k += 1; n += 1
            anns.append({'id': k, 'image_id': i + 1, 'category_id': 1, 'iscrowd': 0,
                         'bbox': [round((xc - bw / 2) * w, 1), round((yc - bh / 2) * h, 1),
                                  round(bw * w, 1), round(bh * h, 1)],
                         'area': round(bw * w * bh * h, 1), 'segmentation': []})
    print(f'{fn}: {n} boxes' + ('' if os.path.isfile(lab) else '   (NO pre-label file)'))
out = os.path.join(R, 'prelabels_b_coco.json')
json.dump({'images': images, 'annotations': anns,
           'categories': [{'id': 1, 'name': 'sunflower', 'supercategory': ''}]}, open(out, 'w'))
print(f'\n{len(images)} pictures, {k} boxes -> {out}')
