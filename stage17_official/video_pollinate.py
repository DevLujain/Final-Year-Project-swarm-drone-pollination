#!/usr/bin/env python3
"""Stage 17 virtual pollination on a real video.

Plays a real field video (file or YouTube link) slowed down and, every time
the AI finds a flower that is READY, the video pauses and a virtual drone
camera flies to that flower, descends onto it, "brushes" it and climbs away.
Then the video continues and the next ready flower is chosen. Flowers already
pollinated are marked DONE and never chosen twice.

AI used: sunflower_best.pt (detect) + BoT-SORT (track, one ID per flower)
         + readiness_best.pt (bloom stage on a close-up crop of each flower).
The descent is a digital zoom on the real footage (a visualisation of the
approach, not a real drone).

  python3 video_pollinate.py ~/Desktop/FYP/videos/input/ql6y2NlJwUg.mp4 --max-seconds 11 --show
Output: ~/Desktop/FYP/videos/pollination_video/<name>_pollination.mp4  (+ visits.csv)
"""
import argparse, csv, os, time
from collections import Counter, defaultdict

import cv2
import numpy as np
from ultralytics import YOLO

from video_analyze import fetch, find_readiness, boxes_of, DEFAULT_DET, FYP

GREEN, ORANGE, BLUE, WHITE, GREY = (60, 210, 60), (0, 140, 255), (255, 170, 0), (255, 255, 255), (150, 150, 150)


def ease(t):
    t = min(max(t, 0.0), 1.0)
    return t * t * (3 - 2 * t)


def zoom_view(img, cx, cy, z):
    """Crop around (cx, cy) at zoom z and scale back to full size."""
    H, W = img.shape[:2]
    w, h = W / z, H / z
    x0 = min(max(cx - w / 2, 0), W - w)
    y0 = min(max(cy - h / 2, 0), H - h)
    crop = img[int(y0):int(y0 + h), int(x0):int(x0 + w)]
    return cv2.resize(crop, (W, H), interpolation=cv2.INTER_CUBIC), (x0, y0, W / w)


def to_view(x, y, tf):
    x0, y0, s = tf
    return int((x - x0) * s), int((y - y0) * s)


def hud(img, title, colour, line2, progress=None):
    W = img.shape[1]
    cv2.rectangle(img, (0, 0), (W, 72), (0, 0, 0), -1)
    cv2.putText(img, title, (12, 32), cv2.FONT_HERSHEY_SIMPLEX, 0.95, colour, 2)
    cv2.putText(img, line2, (12, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.55, WHITE, 1)
    if progress is not None:
        cv2.rectangle(img, (W - 230, 24), (W - 30, 44), WHITE, 1)
        cv2.rectangle(img, (W - 230, 24), (W - 230 + int(200 * progress), 44), GREEN, -1)


def main():
    p = argparse.ArgumentParser()
    p.add_argument('source')
    p.add_argument('--model', default=DEFAULT_DET)
    p.add_argument('--readiness', default='auto')
    p.add_argument('--ready-class', default='bloom_ready')
    p.add_argument('--conf', type=float, default=0.15)
    p.add_argument('--imgsz', type=int, default=1280)
    p.add_argument('--ready-conf', type=float, default=0.25)
    p.add_argument('--ready-imgsz', type=int, default=320)
    p.add_argument('--votes', type=int, default=3, help='ready votes a flower needs before it is chosen')
    p.add_argument('--start-seconds', type=float, default=0)
    p.add_argument('--max-seconds', type=float, default=0)
    p.add_argument('--slow', type=float, default=4.0, help='playback slow-down between visits')
    p.add_argument('--gap', type=float, default=0.3, help='video seconds between two visits')
    p.add_argument('--max-visits', type=int, default=0, help='0 = every ready flower')
    p.add_argument('--show', action='store_true')
    p.add_argument('--visit-speed', type=float, default=1.0, help='<1 = longer, slower visits (0.5 = twice as long)')
    a = p.parse_args()

    det = YOLO(os.path.expanduser(a.model))
    rpath = find_readiness(os.path.expanduser(a.model)) if a.readiness == 'auto' else os.path.expanduser(a.readiness)
    if not rpath:
        raise SystemExit('readiness_best.pt not found; pass --readiness PATH')
    rmodel = YOLO(rpath)

    src = fetch(a.source)
    cap = cv2.VideoCapture(src)
    fps = cap.get(cv2.CAP_PROP_FPS) or 25.0
    if a.start_seconds:
        cap.set(cv2.CAP_PROP_POS_MSEC, a.start_seconds * 1000)
    out_fps = fps / a.slow
    stem = os.path.splitext(os.path.basename(src))[0]
    out_dir = os.path.join(FYP, 'videos', 'pollination_video')
    os.makedirs(out_dir, exist_ok=True)
    out_path = os.path.join(out_dir, f'{stem}_pollination.mp4')

    votes = defaultdict(Counter)
    done = {}
    visits = []
    writer = None
    cool = 0
    i = 0
    clock = [time.perf_counter()]

    def stage(t):
        return votes[t].most_common(1)[0][0] if votes[t] else None

    def emit(img):
        nonlocal writer
        if writer is None:
            h, w = img.shape[:2]
            writer = cv2.VideoWriter(out_path, cv2.VideoWriter_fourcc(*'mp4v'), out_fps, (w, h))
        writer.write(img)
        if a.show:
            cv2.imshow('Stage 17 - virtual pollination', img)
            # hold each frame for its real playback time, so the live window
            # plays at the same slowed speed as the saved video
            wait = clock[0] + 1.0 / out_fps - time.perf_counter()
            if cv2.waitKey(max(1, int(wait * 1000))) & 0xFF == ord('q'):
                raise KeyboardInterrupt
            clock[0] = time.perf_counter()

    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                break
            i += 1
            t_s = a.start_seconds + i / fps
            if a.max_seconds and t_s > a.max_seconds:
                break
            H, W = frame.shape[:2]

            r = det.track(frame, persist=True, tracker='botsort.yaml',
                          conf=a.conf, imgsz=a.imgsz, verbose=False)[0]
            xyxy, polys, _, _, ids = boxes_of(r)

            crops, keys = [], []
            for (x1, y1, x2, y2), tid in zip(xyxy, ids):
                if tid is None or sum(votes[tid].values()) >= a.votes + 2:
                    continue
                pw, ph = 0.15 * (x2 - x1), 0.15 * (y2 - y1)
                c1, r1 = int(max(0, x1 - pw)), int(max(0, y1 - ph))
                c2, r2 = int(min(W, x2 + pw)), int(min(H, y2 + ph))
                if c2 - c1 >= 8 and r2 - r1 >= 8:
                    crops.append(frame[r1:r2, c1:c2])
                    keys.append(tid)
            if crops:
                for tid, rr in zip(keys, rmodel.predict(crops, conf=a.ready_conf,
                                                        imgsz=a.ready_imgsz, verbose=False)):
                    if getattr(rr, 'probs', None) is not None:
                        votes[tid][rr.names[rr.probs.top1]] += 1
                    else:
                        _, _, rc, rk, _ = boxes_of(rr)
                        if len(rc):
                            votes[tid][rr.names[rk[int(np.argmax(rc))]]] += 1

            # normal (slowed) frame
            view = frame.copy()
            for poly, tid in zip(polys, ids):
                if tid is None:
                    continue
                st = stage(tid)
                col = WHITE if tid in done else GREEN if st == a.ready_class else ORANGE if st else GREY
                cv2.polylines(view, [poly.reshape(-1, 1, 2)], True, col, 2)
                if tid in done:
                    x, y = poly[:, 0].min(), poly[:, 1].min()
                    cv2.putText(view, 'DONE', (int(x), max(12, int(y) - 4)),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.45, WHITE, 1)
            hud(view, 'SEARCHING FOR READY FLOWERS', BLUE,
                f'video {t_s:5.1f} s   pollinated {len(done)}   green = ready, white = done')
            emit(view)

            if cool > 0:
                cool -= 1
                continue
            if a.max_visits and len(done) >= a.max_visits:
                continue

            # choose the ready flower nearest the image centre
            cands = []
            for (x1, y1, x2, y2), tid in zip(xyxy, ids):
                if tid is None or tid in done or stage(tid) != a.ready_class:
                    continue
                if votes[tid][a.ready_class] < a.votes or (y2 - y1) < 10:
                    continue
                cx, cy = (x1 + x2) / 2, (y1 + y2) / 2
                cands.append(((cx - W / 2) ** 2 + (cy - H / 2) ** 2, tid, (x1, y1, x2, y2)))
            if not cands:
                continue
            _, tid, (x1, y1, x2, y2) = min(cands)
            tx, ty, bh = (x1 + x2) / 2, (y1 + y2) / 2, max(y2 - y1, x2 - x1)
            zmax = float(np.clip(0.55 * H / bh, 2.5, 12.0))
            n_visit = len(done) + 1
            info = f'flower #{tid}  ({a.ready_class})   visit {n_visit}   video {t_s:.1f} s'

            def frames(sec):
                return max(2, int(sec / a.visit_speed * out_fps))

            def show(cx, cy, z, title, col, prog=None, brush=0.0):
                v, tf = zoom_view(frame, cx, cy, z)
                p1, p2 = to_view(x1, y1, tf), to_view(x2, y2, tf)
                cv2.rectangle(v, p1, p2, GREEN, 2)
                c = to_view(tx, ty, tf)
                cv2.drawMarker(v, c, WHITE, cv2.MARKER_CROSS, 30, 1)
                if brush:
                    rad = int(15 + 25 * abs(np.sin(brush * 6 * np.pi)))
                    cv2.circle(v, c, rad, (0, 255, 255), 3)
                hud(v, title, col, f'{info}   zoom x{z:.1f}', prog)
                emit(v)

            n = frames(1.5)        # fly over the flower
            for k in range(n):
                e = ease(k / (n - 1))
                show(W / 2 + (tx - W / 2) * e, H / 2 + (ty - H / 2) * e, 1 + e,
                     'FLYING TO FLOWER', BLUE)
            n = frames(2.5)        # descend onto it
            for k in range(n):
                e = ease(k / (n - 1))
                show(tx, ty, 2 + (zmax - 2) * e, 'APPROACHING FLOWER', ORANGE)
            n = frames(2.0)        # brush contact
            for k in range(n):
                show(tx, ty, zmax, 'POLLINATING', GREEN, prog=(k + 1) / n, brush=(k + 1) / n)
            n = frames(1.2)        # climb away
            for k in range(n):
                e = ease(k / (n - 1))
                show(tx + (W / 2 - tx) * e, ty + (H / 2 - ty) * e, zmax + (1 - zmax) * e,
                     'LEAVING FLOWER', WHITE)

            done[tid] = t_s
            visits.append((n_visit, tid, round(t_s, 2), round(zmax, 1), dict(votes[tid])))
            cool = int(a.gap * fps)
    except KeyboardInterrupt:
        pass
    finally:
        cap.release()
        if writer is not None:
            writer.release()
        if a.show:
            cv2.destroyAllWindows()

    with open(os.path.join(out_dir, f'{stem}_visits.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['visit', 'flower_id', 'video_time_s', 'zoom', 'stage_votes'])
        w.writerows(visits)
    ready_seen = sum(1 for t in votes if stage(t) == a.ready_class)
    print('\n--- summary ---')
    print(f'ready flowers found: {ready_seen}   virtually pollinated: {len(done)}')
    print(f'video: {out_path}')


if __name__ == '__main__':
    main()
