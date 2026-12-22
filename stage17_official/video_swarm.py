#!/usr/bin/env python3
"""Stage 17 swarm pollination on a real video: 6 drones share the field.

Pass 1 (AI): sunflower_best.pt detects flowers, BoT-SORT gives each one an ID,
             readiness_best.pt checks each flower's bloom stage on a close-up crop.
Pass 2 (swarm): the ready flowers are split between N drones in lanes
             (left to right across the view, equal share each) and every drone
             visits its own flowers one after another, all drones in parallel:
             fly -> approach (zoom in) -> pollinate -> leave. No flower is
             given to two drones and none is visited twice.

Output video layout:
  top-left   the field, slowed down; each flower coloured by its drone,
             white = already pollinated, grey = not ready
  top-right  live table: each drone's assigned / done / current state
  bottom     6 drone cameras (virtual descent = zoom into the real footage)

  python3 video_swarm.py ~/Desktop/FYP/videos/input/ql6y2NlJwUg.mp4 --max-seconds 11 --show
Output: ~/Desktop/FYP/videos/swarm/<name>_swarm.mp4  (+ <name>_assignments.csv)
"""
import argparse, csv, os, time
from collections import Counter, defaultdict

import cv2
import numpy as np
from ultralytics import YOLO

from video_analyze import fetch, find_readiness, boxes_of, DEFAULT_DET, FYP

DRONE_COL = [(255, 140, 0), (0, 215, 255), (255, 0, 255), (0, 230, 0), (0, 120, 255), (255, 255, 0),
             (180, 105, 255), (128, 128, 255)]
WHITE, GREY, BLACK = (255, 255, 255), (130, 130, 130), (0, 0, 0)
PHASES = [('FLYING TO FLOWER', 0.22), ('APPROACHING', 0.33), ('POLLINATING', 0.30), ('LEAVING', 0.15)]


def ease(t):
    t = min(max(t, 0.0), 1.0)
    return t * t * (3 - 2 * t)


def zoom_to(img, cx, cy, z, ow, oh):
    """Crop around (cx, cy) at zoom z with the output aspect, resize to (ow, oh)."""
    H, W = img.shape[:2]
    cw = W / z
    ch = cw * oh / ow
    if ch > H:
        ch = H; cw = ch * ow / oh
    x0 = min(max(cx - cw / 2, 0), W - cw)
    y0 = min(max(cy - ch / 2, 0), H - ch)
    crop = img[int(y0):int(y0 + ch), int(x0):int(x0 + cw)]
    return cv2.resize(crop, (ow, oh), interpolation=cv2.INTER_CUBIC), (x0, y0, ow / cw)


def tv(x, y, tf):
    return int((x - tf[0]) * tf[2]), int((y - tf[1]) * tf[2])


def text(img, s, org, scale, col, th=1):
    cv2.putText(img, s, org, cv2.FONT_HERSHEY_SIMPLEX, scale, col, th, cv2.LINE_AA)


def main():
    p = argparse.ArgumentParser()
    p.add_argument('source')
    p.add_argument('--drones', type=int, default=6)
    p.add_argument('--model', default=DEFAULT_DET)
    p.add_argument('--readiness', default='auto')
    p.add_argument('--ready-class', default='bloom_ready')
    p.add_argument('--ready-share', type=float, default=0.5,
                   help='share of a flower\'s stage checks that must say ready (0.3 = more lenient)')
    p.add_argument('--conf', type=float, default=0.15)
    p.add_argument('--imgsz', type=int, default=1280)
    p.add_argument('--ready-conf', type=float, default=0.25)
    p.add_argument('--ready-imgsz', type=int, default=320)
    p.add_argument('--checks', type=int, default=5, help='stage checks per flower')
    p.add_argument('--min-frames', type=int, default=5)
    p.add_argument('--start-seconds', type=float, default=0)
    p.add_argument('--max-seconds', type=float, default=0)
    p.add_argument('--visit-seconds', type=float, default=6.0, help='length of one flower visit')
    p.add_argument('--max-per-drone', type=int, default=0, help='0 = all assigned flowers')
    p.add_argument('--slow', type=float, default=8.0, help='field view slow-down')
    p.add_argument('--fps', type=float, default=20.0, help='output video fps')
    p.add_argument('--show', action='store_true')
    a = p.parse_args()

    det = YOLO(os.path.expanduser(a.model))
    rpath = find_readiness(os.path.expanduser(a.model)) if a.readiness == 'auto' else os.path.expanduser(a.readiness)
    rmodel = YOLO(rpath)

    # ---------------- pass 1: detect, track, bloom stage ----------------
    src = fetch(a.source)
    cap = cv2.VideoCapture(src)
    src_fps = cap.get(cv2.CAP_PROP_FPS) or 25.0
    if a.start_seconds:
        cap.set(cv2.CAP_PROP_POS_MSEC, a.start_seconds * 1000)
    frames_jpg, per_frame = [], []
    votes, seen, best = defaultdict(Counter), defaultdict(int), {}
    i = 0
    print('pass 1: analysing the video ...')
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        i += 1
        if a.max_seconds and a.start_seconds + i / src_fps > a.max_seconds:
            break
        H, W = frame.shape[:2]
        r = det.track(frame, persist=True, tracker='botsort.yaml',
                      conf=a.conf, imgsz=a.imgsz, verbose=False)[0]
        xyxy, polys, _, _, ids = boxes_of(r)
        fi = len(frames_jpg)
        frames_jpg.append(cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 90])[1])
        per_frame.append([(tid, poly) for poly, tid in zip(polys, ids) if tid is not None])
        crops, keys = [], []
        for (x1, y1, x2, y2), tid in zip(xyxy, ids):
            if tid is None:
                continue
            seen[tid] += 1
            area = (x2 - x1) * (y2 - y1)
            if tid not in best or area > best[tid][0]:
                best[tid] = (area, fi, (float(x1), float(y1), float(x2), float(y2)))
            if sum(votes[tid].values()) >= a.checks:
                continue
            pw, ph = 0.15 * (x2 - x1), 0.15 * (y2 - y1)
            c1, r1 = int(max(0, x1 - pw)), int(max(0, y1 - ph))
            c2, r2 = int(min(W, x2 + pw)), int(min(H, y2 + ph))
            if c2 - c1 >= 8 and r2 - r1 >= 8:
                crops.append(frame[r1:r2, c1:c2]); keys.append(tid)
        if crops:
            for tid, rr in zip(keys, rmodel.predict(crops, conf=a.ready_conf,
                                                    imgsz=a.ready_imgsz, verbose=False)):
                if getattr(rr, 'probs', None) is not None:
                    votes[tid][rr.names[rr.probs.top1]] += 1
                else:
                    _, _, rc, rk, _ = boxes_of(rr)
                    if len(rc):
                        votes[tid][rr.names[rk[int(np.argmax(rc))]]] += 1
        if i % 50 == 0:
            print(f'  frame {i}')
    cap.release()
    n_src = len(frames_jpg)
    if not n_src:
        raise SystemExit('no frames read')

    flowers = [t for t in seen if seen[t] >= a.min_frames]

    def is_ready(t):
        n = sum(votes[t].values())
        return n > 0 and votes[t][a.ready_class] / n >= a.ready_share

    ready = [t for t in flowers if is_ready(t)]

    # ---------------- assignment: equal lanes left -> right ----------------
    def cx(t):
        x1, _, x2, _ = best[t][2]
        return (x1 + x2) / 2
    ready.sort(key=cx)
    lanes = np.array_split(np.array(ready, dtype=int), a.drones)
    queues = []
    for lane in lanes:
        q = sorted(lane.tolist(), key=lambda t: best[t][1])   # in the order the camera meets them
        if a.max_per_drone:
            q = q[:a.max_per_drone]
        queues.append(q)
    owner = {t: d for d, q in enumerate(queues) for t in q}
    D = a.visit_seconds
    done_at = {t: (k + 1) * D for q in queues for k, t in enumerate(q)}
    total_s = max((len(q) for q in queues), default=0) * D + 2.0

    out_dir = os.path.join(FYP, 'videos', 'swarm')
    os.makedirs(out_dir, exist_ok=True)
    stem = os.path.splitext(os.path.basename(src))[0]
    with open(os.path.join(out_dir, f'{stem}_assignments.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['drone', 'order', 'flower_id', 'video_time_s', 'pollinated_at_s', 'stage_votes'])
        for d, q in enumerate(queues):
            for k, t in enumerate(q):
                w.writerow([d, k + 1, t, round(a.start_seconds + best[t][1] / src_fps, 2),
                            round(done_at[t], 1), dict(votes[t])])

    print(f'flowers: {len(flowers)}  ready: {len(ready)}  per drone: {[len(q) for q in queues]}')
    print(f'pass 2: rendering {total_s:.0f} s of swarm video ...')

    # ---------------- pass 2: render ----------------
    CW, CH = 1920, 1080
    OW, OH = 960, 540                 # field view
    TW, TH = CW // 3, (CH - OH) // 2  # drone tiles 640 x 270
    out_path = os.path.join(out_dir, f'{stem}_swarm.mp4')
    writer = cv2.VideoWriter(out_path, cv2.VideoWriter_fourcc(*'mp4v'), a.fps, (CW, CH))
    cache = {}

    def frame_at(fi):
        if fi not in cache:
            if len(cache) > 40:
                cache.pop(next(iter(cache)))
            cache[fi] = cv2.imdecode(frames_jpg[fi], cv2.IMREAD_COLOR)
        return cache[fi]

    n_out = int(total_s * a.fps)
    clock = time.perf_counter()
    try:
        for k in range(n_out):
            t = k / a.fps
            canvas = np.zeros((CH, CW, 3), np.uint8)

            # field view (slowed, looping)
            fi = int(t * src_fps / a.slow) % n_src
            fr = frame_at(fi).copy()
            for tid, poly in per_frame[fi]:
                if tid in owner:
                    col = WHITE if t >= done_at[tid] else DRONE_COL[owner[tid] % len(DRONE_COL)]
                    th = 2
                else:
                    col, th = GREY, 1
                cv2.polylines(fr, [poly.reshape(-1, 1, 2)], True, col, th)
            fv = cv2.resize(fr, (OW, OH))
            cv2.rectangle(fv, (0, 0), (OW, 34), BLACK, -1)
            done_n = sum(1 for x in done_at.values() if x <= t)
            text(fv, f'FIELD  (x{a.slow:g} slower)   ready {len(ready)}   pollinated {done_n}/{len(owner)}',
                 (10, 23), 0.62, WHITE, 1)
            canvas[:OH, :OW] = fv

            # status table
            px = OW + 30
            text(canvas, f'SWARM: {a.drones} DRONES', (px, 50), 1.0, WHITE, 2)
            text(canvas, 'drone   assigned   done   state', (px, 95), 0.65, GREY, 1)
            states = []
            for d, q in enumerate(queues):
                kv = int(t // D)
                if kv < len(q):
                    ph_t = (t - kv * D) / D
                    acc = 0
                    for name, share in PHASES:
                        if ph_t < acc + share:
                            break
                        acc += share
                    st = f'{name}  #{q[kv]}'
                else:
                    st = 'DONE'
                states.append(st)
                dn = min(len(q), int(t // D))
                y = 135 + d * 42
                cv2.rectangle(canvas, (px, y - 18), (px + 18, y), DRONE_COL[d % len(DRONE_COL)], -1)
                text(canvas, f'  {d}       {len(q):3d}      {dn:3d}    {st}', (px + 20, y), 0.62, WHITE, 1)
            text(canvas, 'Flowers split into equal lanes, left to right. No flower shared, none twice.',
                 (px, OH - 40), 0.5, GREY, 1)
            text(canvas, 'Drone cameras: virtual descent = zoom into the real footage.',
                 (px, OH - 16), 0.5, GREY, 1)

            # drone tiles
            for d, q in enumerate(queues):
                ox, oy = (d % 3) * TW, OH + (d // 3) * TH
                col = DRONE_COL[d % len(DRONE_COL)]
                kv = int(t // D)
                if kv < len(q):
                    tid = q[kv]
                    _, bfi, (x1, y1, x2, y2) = best[tid]
                    img = frame_at(bfi)
                    H, W = img.shape[:2]
                    tx, ty = (x1 + x2) / 2, (y1 + y2) / 2
                    zmax = float(np.clip(0.6 * H / max(y2 - y1, x2 - x1, 1), 2.5, 14.0))
                    ph_t = (t - kv * D) / D
                    a0, a1, a2 = PHASES[0][1], PHASES[0][1] + PHASES[1][1], PHASES[0][1] + PHASES[1][1] + PHASES[2][1]
                    brush = 0.0
                    if ph_t < a0:
                        e = ease(ph_t / a0)
                        cx_, cy_, z = W / 2 + (tx - W / 2) * e, H / 2 + (ty - H / 2) * e, 1 + e
                    elif ph_t < a1:
                        e = ease((ph_t - a0) / (a1 - a0))
                        cx_, cy_, z = tx, ty, 2 + (zmax - 2) * e
                    elif ph_t < a2:
                        cx_, cy_, z = tx, ty, zmax
                        brush = (ph_t - a1) / (a2 - a1)
                    else:
                        e = ease((ph_t - a2) / (1 - a2))
                        cx_, cy_, z = tx + (W / 2 - tx) * e, ty + (H / 2 - ty) * e, zmax + (1 - zmax) * e
                    tile, tf = zoom_to(img, cx_, cy_, z, TW, TH)
                    cv2.rectangle(tile, tv(x1, y1, tf), tv(x2, y2, tf), col, 2)
                    c = tv(tx, ty, tf)
                    cv2.drawMarker(tile, c, WHITE, cv2.MARKER_CROSS, 24, 1)
                    if brush:
                        cv2.circle(tile, c, int(12 + 20 * abs(np.sin(brush * 6 * np.pi))), (0, 255, 255), 3)
                        cv2.rectangle(tile, (TW - 150, 40), (TW - 150 + int(130 * brush), 50), (0, 230, 0), -1)
                else:
                    tile = np.full((TH, TW, 3), 25, np.uint8)
                    text(tile, 'ALL ASSIGNED FLOWERS DONE', (40, TH // 2), 0.7, WHITE, 2)
                cv2.rectangle(tile, (0, 0), (TW, 30), BLACK, -1)
                text(tile, f'DRONE {d}   {states[d]}', (8, 21), 0.55, col, 1)
                cv2.rectangle(tile, (0, 0), (TW - 1, TH - 1), col, 2)
                canvas[oy:oy + TH, ox:ox + TW] = tile

            writer.write(canvas)
            if a.show:
                cv2.imshow('Stage 17 - swarm pollination', cv2.resize(canvas, (1440, 810)))
                wait = clock + 1.0 / a.fps - time.perf_counter()
                if cv2.waitKey(max(1, int(wait * 1000))) & 0xFF == ord('q'):
                    break
                clock = time.perf_counter()
    except KeyboardInterrupt:
        pass
    finally:
        writer.release()
        if a.show:
            cv2.destroyAllWindows()

    print('\n--- summary ---')
    print(f'flowers tracked: {len(flowers)}   ready: {len(ready)} ({100 * len(ready) / max(len(flowers), 1):.0f}%)')
    print(f'drones: {a.drones}   flowers per drone: {[len(q) for q in queues]}')
    print(f'pollinated: {len(owner)}   swarm time: {total_s - 2:.0f} s at {D:g} s per flower')
    print(f'video: {out_path}')


if __name__ == '__main__':
    main()
