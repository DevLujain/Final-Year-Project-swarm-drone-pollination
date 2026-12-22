#!/usr/bin/env python3
"""Stage 17 video analysis: detect -> track -> bloom stage -> pollination list.

Turns a real field video (file or YouTube link) into the information a
pollination swarm needs: how many DIFFERENT flowers there are, which bloom
stage each one is in, and which ones are ready to pollinate.

  1. Detect   sunflower_best.pt finds flower heads in every frame
  2. Track    BoT-SORT (with camera-motion compensation) gives each flower one ID across frames (no double counting)
  3. Stage    readiness_best.pt labels each tracked flower's bloom stage
              on a close-up crop of each flower, majority vote over all frames
  4. Decide   flowers in the ready class(es) go on the pollination list

  python3 video_analyze.py "https://youtu.be/XXXX" --show
  python3 video_analyze.py field.mp4 --readiness ~/path/readiness_best.pt --ready-class ready

Outputs in ~/Desktop/FYP/videos/analysis/<name>/:
  annotated.mp4   boxes coloured by stage, flower IDs, live counters
  flowers.csv     one row per unique flower: id, first/last seen, stage, votes
  frames.csv      per frame: flowers visible, unique so far, ready so far
  summary.txt     the numbers for the slides
  timeline.png    unique and ready flowers over time (if matplotlib is present)
"""
import argparse, csv, glob, os, sys, time
from collections import Counter, defaultdict

import cv2
import numpy as np
from ultralytics import YOLO

FYP = os.path.expanduser('~/Desktop/FYP')
DEFAULT_DET = os.path.join(FYP, 'ros2_ws', 'sunflower_best.pt')
GREEN, ORANGE, GREY, WHITE = (60, 200, 60), (0, 140, 255), (160, 160, 160), (255, 255, 255)


def fetch(source):
    if not source.startswith(('http://', 'https://')):
        p = os.path.expanduser(source)
        if not os.path.isfile(p):
            sys.exit(f'file not found: {p}')
        return p
    import yt_dlp
    d = os.path.join(FYP, 'videos', 'input')
    os.makedirs(d, exist_ok=True)
    opts = {'outtmpl': os.path.join(d, '%(id)s.%(ext)s'), 'quiet': True, 'noplaylist': True,
            'format': 'bv*[height<=720][ext=mp4]/b[height<=720][ext=mp4]/b[ext=mp4]/b'}
    with yt_dlp.YoutubeDL(opts) as y:
        info = y.extract_info(source, download=True)
        return y.prepare_filename(info)


def find_readiness(det_path):
    for p in [os.path.join(os.path.dirname(det_path), 'readiness_best.pt')] + \
             glob.glob(os.path.join(FYP, '**', 'readiness_best.pt'), recursive=True):
        if os.path.isfile(p):
            return p
    return None


def boxes_of(r):
    """Axis-aligned boxes, polygons, confs, classes, track ids for detect or OBB results."""
    res = r.obb if getattr(r, 'obb', None) is not None else r.boxes
    if res is None or len(res) == 0:
        return [], [], [], [], []
    xyxy = res.xyxy.cpu().numpy()
    polys = res.xyxyxyxy.cpu().numpy().astype(int) if r.obb is not None else \
        [np.array([[a, b], [c, b], [c, d], [a, d]], int) for a, b, c, d in xyxy]
    ids = res.id.int().tolist() if res.id is not None else [None] * len(xyxy)
    return xyxy, polys, res.conf.tolist(), res.cls.int().tolist(), ids


def main():
    p = argparse.ArgumentParser()
    p.add_argument('source')
    p.add_argument('--model', default=DEFAULT_DET, help='flower detector')
    p.add_argument('--readiness', default='auto', help="bloom-stage model, 'auto' to search, 'none' to skip")
    p.add_argument('--ready-class', action='append', help='stage name(s) that mean ready; repeatable')
    p.add_argument('--conf', type=float, default=0.30)
    p.add_argument('--imgsz', type=int, default=640)
    p.add_argument('--min-frames', type=int, default=8, help='frames a track needs to count as a flower')
    p.add_argument('--start-seconds', type=float, default=0, help='start the segment here')
    p.add_argument('--max-seconds', type=float, default=0, help='segment end (video time), 0 = to the end')
    p.add_argument('--stage-votes', type=int, default=5, help='stop re-checking a flower after this many stage votes')
    p.add_argument('--fp32', action='store_true', help='disable half precision (FP16) on the GPU')
    p.add_argument('--show', action='store_true')
    p.add_argument('--ready-conf', type=float, default=0.25, help='bloom-stage model confidence')
    p.add_argument('--ready-imgsz', type=int, default=320, help='size each flower crop is checked at')
    p.add_argument('--slow', type=float, default=1.0, help='write annotated.mp4 N times slower (2 = half speed)')
    p.add_argument('--tracker', default='botsort.yaml', help='botsort.yaml (camera-motion compensation) or bytetrack.yaml')
    a = p.parse_args()

    det = YOLO(os.path.expanduser(a.model))
    rpath = None if a.readiness == 'none' else \
        (find_readiness(os.path.expanduser(a.model)) if a.readiness == 'auto' else os.path.expanduser(a.readiness))
    ready_model = YOLO(rpath) if rpath else None
    stages = list(ready_model.names.values()) if ready_model else []
    ready_set = set(a.ready_class or [])
    if ready_model and not ready_set:
        ready_set = {s for s in stages if 'ready' in s.lower() and 'not' not in s.lower()}
    print(f'detector:  {a.model}')
    print(f'readiness: {rpath or "none"}  stages={stages}  ready={sorted(ready_set) or "?"}')
    if ready_model and not ready_set:
        print('  NOTE: no stage name contains "ready"; pass --ready-class <name> to choose.')

    src = fetch(a.source)
    cap = cv2.VideoCapture(src)
    if not cap.isOpened():
        sys.exit(f'cannot open {src}')
    fps = cap.get(cv2.CAP_PROP_FPS) or 25.0
    import torch
    half = torch.cuda.is_available() and not a.fp32
    if a.start_seconds:
        cap.set(cv2.CAP_PROP_POS_MSEC, a.start_seconds * 1000)
    total = int(cap.get(cv2.CAP_PROP_FRAME_COUNT) or 0)
    stem = os.path.splitext(os.path.basename(src))[0]
    out_dir = os.path.join(FYP, 'videos', 'analysis', stem)
    os.makedirs(out_dir, exist_ok=True)

    seen = defaultdict(int)                 # track id -> frames seen
    first, last = {}, {}
    votes = defaultdict(Counter)            # track id -> stage votes
    timeline = []                           # (t, visible, unique, ready)
    writer, i, ms_sum = None, 0, 0.0
    fcsv = open(os.path.join(out_dir, 'frames.csv'), 'w', newline='')
    fw = csv.writer(fcsv)
    fw.writerow(['frame', 'time_s', 'visible', 'unique_so_far', 'ready_so_far', 'ms'])

    def stage_of(tid):
        return votes[tid].most_common(1)[0][0] if votes[tid] else None

    def counts():
        real = [t for t, n in seen.items() if n >= a.min_frames]
        return len(real), sum(1 for t in real if stage_of(t) in ready_set)

    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                break
            i += 1
            t_s = a.start_seconds + i / fps
            if a.max_seconds and t_s > a.max_seconds:
                break
            t0 = time.time()
            r = det.track(frame, persist=True, tracker=a.tracker,
                          conf=a.conf, imgsz=a.imgsz, half=half, verbose=False)[0]
            xyxy, polys, confs, _, ids = boxes_of(r)

            # Bloom stage: look at each tracked flower close up (a crop),
            # the way a drone would before pollinating it.
            crop_stage = {}
            if ready_model is not None and len(xyxy):
                H, W = frame.shape[:2]
                crops, keys = [], []
                for (x1, y1, x2, y2), tid in zip(xyxy, ids):
                    if tid is None or sum(votes[tid].values()) >= a.stage_votes:
                        continue
                    pw, ph = 0.15 * (x2 - x1), 0.15 * (y2 - y1)
                    c1, r1 = int(max(0, x1 - pw)), int(max(0, y1 - ph))
                    c2, r2 = int(min(W, x2 + pw)), int(min(H, y2 + ph))
                    if c2 - c1 < 8 or r2 - r1 < 8:
                        continue
                    crops.append(frame[r1:r2, c1:c2])
                    keys.append(tid)
                if crops:
                    res = ready_model.predict(crops, conf=a.ready_conf,
                                              imgsz=a.ready_imgsz, half=half, verbose=False)
                    for tid, rr in zip(keys, res):
                        if getattr(rr, 'probs', None) is not None:
                            crop_stage[tid] = rr.names[rr.probs.top1]
                        else:
                            _, _, rc, rk, _ = boxes_of(rr)
                            if len(rc):
                                crop_stage[tid] = rr.names[rk[int(np.argmax(rc))]]
            ms = (time.time() - t0) * 1000
            ms_sum += ms

            out = frame.copy()
            for (x1, y1, x2, y2), poly, tid in zip(xyxy, polys, ids):
                if tid is None:
                    continue
                seen[tid] += 1
                first.setdefault(tid, t_s)
                last[tid] = t_s
                if tid in crop_stage:
                    votes[tid][crop_stage[tid]] += 1
                st = stage_of(tid)
                col = GREEN if st in ready_set else (ORANGE if st else GREY)
                cv2.polylines(out, [poly.reshape(-1, 1, 2)], True, col, 2)
                cv2.putText(out, f'#{tid} {st or ""}', (int(x1), max(12, int(y1) - 4)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.45, col, 1)

            uniq, ready = counts()
            cv2.rectangle(out, (0, 0), (430, 64), (0, 0, 0), -1)
            cv2.putText(out, f'visible {len(xyxy)}   unique flowers {uniq}', (8, 24),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.65, WHITE, 2)
            cv2.putText(out, f'ready to pollinate {ready}   {ms:.0f} ms', (8, 52),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.65, GREEN, 2)
            timeline.append((t_s, len(xyxy), uniq, ready))
            fw.writerow([i, round(t_s, 2), len(xyxy), uniq, ready, round(ms, 1)])

            if writer is None:
                h, w = out.shape[:2]
                writer = cv2.VideoWriter(os.path.join(out_dir, 'annotated.mp4'),
                                         cv2.VideoWriter_fourcc(*'mp4v'), fps / a.slow, (w, h))
            writer.write(out)
            if a.show:
                cv2.imshow('Stage 17 - flower analysis', out)
                if cv2.waitKey(max(1, int(1000 * (a.slow - 1) / fps))) & 0xFF == ord('q'):
                    break
            if total and i % 200 == 0:
                print(f'  {i}/{total} frames  unique={uniq} ready={ready}')
    except KeyboardInterrupt:
        pass
    finally:
        cap.release()
        fcsv.close()
        if writer is not None:
            writer.release()
        if a.show:
            cv2.destroyAllWindows()

    real = sorted(t for t, n in seen.items() if n >= a.min_frames)
    with open(os.path.join(out_dir, 'flowers.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['flower_id', 'first_seen_s', 'last_seen_s', 'frames', 'stage', 'ready', 'votes'])
        for t in real:
            st = stage_of(t)
            w.writerow([t, round(first[t], 2), round(last[t], 2), seen[t], st or '',
                        int(st in ready_set), dict(votes[t])])

    stage_count = Counter(stage_of(t) or 'unknown' for t in real)
    uniq, ready = counts()
    lines = [f'video: {src}',
             f'frames analysed: {i}  ({i / fps:.0f} s)  mean {ms_sum / max(i, 1):.0f} ms/frame',
             f'unique flowers (seen >= {a.min_frames} frames): {uniq}',
             f'raw tracks before filtering: {len(seen)}',
             f'bloom stages: ' + ', '.join(f'{k} {v}' for k, v in stage_count.most_common()),
             f'ready to pollinate: {ready}' + (f' ({100 * ready / uniq:.0f}%)' if uniq else '')]
    with open(os.path.join(out_dir, 'summary.txt'), 'w') as f:
        f.write('\n'.join(lines) + '\n')

    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        t = [x[0] for x in timeline]
        fig, ax = plt.subplots(figsize=(8, 3.5))
        ax.plot(t, [x[2] for x in timeline], label='unique flowers', color='#1f6fb4')
        ax.plot(t, [x[3] for x in timeline], label='ready to pollinate', color='#2e9e44')
        ax.plot(t, [x[1] for x in timeline], label='visible in frame', color='#bbbbbb', lw=0.8)
        ax.set_xlabel('video time (s)'); ax.set_ylabel('flowers'); ax.legend(frameon=False)
        ax.spines[['top', 'right']].set_visible(False)
        fig.tight_layout(); fig.savefig(os.path.join(out_dir, 'timeline.png'), dpi=150)
    except Exception as e:
        print(f'(no chart: {e})')

    print('\n--- summary ---\n' + '\n'.join(lines) + f'\nfolder: {out_dir}')


if __name__ == '__main__':
    main()
