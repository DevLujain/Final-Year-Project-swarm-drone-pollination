#!/usr/bin/env python3
"""Stage 17 full mission on a real video: survey -> merge -> routes -> pollinate.

Follows the same mission flow as the Stage 17 simulation (mission_orchestrator):
  1. SURVEY      6 drones fly out from their bases and scan the field. The real
                 video is the survey footage; each drone covers one part of the
                 camera view. AI on every frame: sunflower_best.pt (detect),
                 BoT-SORT (track), readiness_best.pt (bloom stage, close-up crop).
  2. MAP MERGE   camera motion is measured frame to frame (optical flow), so
                 every flower gets one position on a field map. Duplicates are
                 merged: two tracks close on the map that were never seen in the
                 same frame are the same flower (like dedup_radius_m).
  3. ROUTES      the orchestrator counts all ready flowers and splits them
                 between the drones with equal counts (balanced), sorted by (x, y)
                 like mission_orchestrator.py, then orders each drone's flowers
                 with the same NN + 2-opt planner. --split stage15 uses the exact
                 Stage 15 assignment rule instead.
  4. POLLINATE   all drones fly their routes in parallel: fly -> approach ->
                 pollinate -> leave (drone cameras = zoom into the real footage).
  5. RETURN      drones fly back to their bases; mission summary.

  python3 video_mission.py ~/Desktop/FYP/videos/input/ql6y2NlJwUg.mp4 --max-seconds 11 --show
Outputs in ~/Desktop/FYP/videos/mission/<name>/:
  mission.mp4  routes.csv  flowers.csv  summary.txt  audit_1..3.jpg (frames to hand-count)
"""
import argparse, csv, math, os, time
from collections import Counter, defaultdict

import cv2
import numpy as np
from ultralytics import YOLO

from video_analyze import fetch, find_readiness, boxes_of, DEFAULT_DET, FYP

DCOL = [(255, 140, 0), (0, 215, 255), (255, 0, 255), (0, 230, 0), (0, 120, 255), (255, 255, 0),
        (180, 105, 255), (128, 128, 255)]
WHITE, GREY, DGREY, BLACK, YEL = (255, 255, 255), (140, 140, 140), (70, 70, 70), (0, 0, 0), (0, 230, 255)


def ease(t):
    t = min(max(t, 0.0), 1.0)
    return t * t * (3 - 2 * t)


def put(img, s, org, sc, col, th=1):
    cv2.putText(img, s, org, cv2.FONT_HERSHEY_SIMPLEX, sc, col, th, cv2.LINE_AA)


def zoom_to(img, cx, cy, z, ow, oh):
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


def nn_2opt(pts, base):
    """Same planner as mission_orchestrator._nn_then_2opt (pts: list of (id, x, y))."""
    if len(pts) <= 1:
        return list(pts)
    rem, cur, path = list(pts), base, []
    while rem:
        nxt = min(rem, key=lambda f: math.hypot(f[1] - cur[0], f[2] - cur[1]))
        path.append(nxt); cur = (nxt[1], nxt[2]); rem.remove(nxt)

    def L(p):
        t = math.hypot(p[0][1] - base[0], p[0][2] - base[1])
        return t + sum(math.hypot(a[1] - b[1], a[2] - b[2]) for a, b in zip(p, p[1:]))
    best, bl = list(path), L(path)
    for _ in range(4):
        imp = False
        for i in range(len(best) - 1):
            for j in range(i + 2, len(best)):
                new = best[:i] + best[i:j + 1][::-1] + best[j + 1:]
                nl = L(new)
                if nl + 1e-6 < bl:
                    best, bl, imp = new, nl, True
        if not imp:
            break
    return best


def main():
    p = argparse.ArgumentParser()
    p.add_argument('source')
    p.add_argument('--drones', type=int, default=6)
    p.add_argument('--split', choices=['lanes', 'stage15'], default='lanes',
                   help='lanes = equal contiguous strips; stage15 = exact orchestrator rule')
    p.add_argument('--model', default=DEFAULT_DET)
    p.add_argument('--readiness', default='auto')
    p.add_argument('--ready-class', default='bloom_ready')
    p.add_argument('--ready-share', type=float, default=0.5)
    p.add_argument('--conf', type=float, default=None, help='detection confidence (default 0.15 trained, 0.03 world)')
    p.add_argument('--imgsz', type=int, default=1280)
    p.add_argument('--ready-conf', type=float, default=0.25)
    p.add_argument('--ready-imgsz', type=int, default=320)
    p.add_argument('--checks', type=int, default=5)
    p.add_argument('--min-frames', type=int, default=5)
    p.add_argument('--merge', type=float, default=0.6, help='merge radius as a share of flower size')
    p.add_argument('--max-box', type=float, default=0.2,
                   help='reject boxes wider/taller than this share of the frame (a flower head cannot be that big)')
    p.add_argument('--start-seconds', type=float, default=0)
    p.add_argument('--max-seconds', type=float, default=0)
    p.add_argument('--survey-slow', type=float, default=3.0)
    p.add_argument('--visit-seconds', type=float, default=8.5,
                   help='one flower: approach + pollinate + leave (8.5 s = simulation cycle time)')
    p.add_argument('--show-per-drone', type=int, default=4,
                   help='flowers per drone shown in the video at real speed (0 = all); summary covers all')
    p.add_argument('--fly-seconds', type=float, default=3.0, help='typical flight between two flowers')
    p.add_argument('--fps', type=float, default=20.0)
    p.add_argument('--detector', choices=['trained', 'world'], default='trained',
                   help="trained = sunflower_best.pt; world = YOLO-World zero-shot 'sunflower' (any angle)")
    p.add_argument('--world-model', default='yolov8s-worldv2.pt')
    p.add_argument('--ready-rule', choices=['model', 'open', 'either'], default='model',
                   help='model = readiness_best.pt; open = petals open (colour check); either = one of the two')
    p.add_argument('--open-thresh', type=float, default=0.12, help='share of yellow petal pixels that means open')
    p.add_argument('--export-crops', action='store_true', help='save one crop per flower, sorted by stage, for relabelling')
    p.add_argument('--show', action='store_true')
    a = p.parse_args()
    N = a.drones
    if a.conf is None:
        a.conf = 0.03 if a.detector == 'world' else 0.15

    if a.detector == 'world':
        det = YOLO(a.world_model)
        det.set_classes(['sunflower'])
    else:
        det = YOLO(os.path.expanduser(a.model))
    rpath = find_readiness(os.path.expanduser(a.model)) if a.readiness == 'auto' else os.path.expanduser(a.readiness)
    rmodel = YOLO(rpath)

    # Tracker thresholds follow --conf. The default BoT-SORT only starts a new
    # track above 0.25 confidence, so lower-confidence flowers were dropped.
    import yaml, ultralytics
    tcfg = yaml.safe_load(open(os.path.join(os.path.dirname(ultralytics.__file__), 'cfg', 'trackers', 'botsort.yaml')))
    tcfg.update(track_high_thresh=a.conf, new_track_thresh=a.conf, track_low_thresh=a.conf / 3)
    tracker_path = os.path.join(FYP, 'videos', f'botsort_conf{a.conf:g}.yaml')
    os.makedirs(os.path.dirname(tracker_path), exist_ok=True)
    with open(tracker_path, 'w') as f:
        yaml.safe_dump(tcfg, f)
    n_raw_det = 0
    n_big = 0
    t_det = t_rdy = 0.0

    # ================= PASS 1: AI + camera motion =================
    src = fetch(a.source)
    cap = cv2.VideoCapture(src)
    sfps = cap.get(cv2.CAP_PROP_FPS) or 25.0
    if a.start_seconds:
        cap.set(cv2.CAP_PROP_POS_MSEC, a.start_seconds * 1000)
    jpgs, frame_dets, cum = [], [], []
    votes, frames_of, best, mpos = defaultdict(Counter), defaultdict(set), {}, defaultdict(list)
    openv = defaultdict(list)
    prev_g, cx_, cy_ = None, 0.0, 0.0
    i = 0
    print('pass 1: survey analysis (AI + camera motion) ...')
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        i += 1
        if a.max_seconds and a.start_seconds + i / sfps > a.max_seconds:
            break
        H, W = frame.shape[:2]
        # camera motion: median optical flow of ground features (lower 65% of the view)
        g = cv2.cvtColor(cv2.resize(frame, (W // 2, H // 2)), cv2.COLOR_BGR2GRAY)
        if prev_g is not None:
            mask = np.zeros_like(prev_g); mask[int(0.35 * mask.shape[0]):] = 255
            pts = cv2.goodFeaturesToTrack(prev_g, 400, 0.01, 8, mask=mask)
            if pts is not None:
                nxt, st, _ = cv2.calcOpticalFlowPyrLK(prev_g, g, pts, None)
                ok_ = st.ravel() == 1
                if ok_.sum() > 20:
                    d = (nxt[ok_] - pts[ok_]).reshape(-1, 2)
                    cx_ += 2 * float(np.median(d[:, 0]))
                    cy_ += 2 * float(np.median(d[:, 1]))
        prev_g = g
        cum.append((cx_, cy_))
        fi = len(jpgs)
        jpgs.append(cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 90])[1])

        _t0 = time.perf_counter()
        r = det.track(frame, persist=True, tracker=tracker_path, conf=a.conf, imgsz=a.imgsz, verbose=False)[0]
        t_det += time.perf_counter() - _t0
        xyxy, polys, _, _, ids = boxes_of(r)
        dets = []
        crops, keys = [], []
        for (x1, y1, x2, y2), poly, tid in zip(xyxy, polys, ids):
            if tid is None:
                continue
            if (x2 - x1) > a.max_box * W or (y2 - y1) > a.max_box * H:
                n_big += 1
                continue
            dets.append((tid, poly))
            frames_of[tid].add(fi)
            area = (x2 - x1) * (y2 - y1)
            if tid not in best or area > best[tid][0]:
                best[tid] = (area, fi, (float(x1), float(y1), float(x2), float(y2)))
            mpos[tid].append(((x1 + x2) / 2 - cx_, (y1 + y2) / 2 - cy_, area))
            if sum(votes[tid].values()) < a.checks:
                pw, ph = 0.15 * (x2 - x1), 0.15 * (y2 - y1)
                c1, r1 = int(max(0, x1 - pw)), int(max(0, y1 - ph))
                c2, r2 = int(min(W, x2 + pw)), int(min(H, y2 + ph))
                if c2 - c1 >= 8 and r2 - r1 >= 8:
                    crops.append(frame[r1:r2, c1:c2]); keys.append(tid)
                    hsv = cv2.cvtColor(frame[r1:r2, c1:c2], cv2.COLOR_BGR2HSV)
                    openv[tid].append(float((cv2.inRange(hsv, (15, 90, 110), (40, 255, 255)) > 0).mean()))
        frame_dets.append(dets)
        if crops and a.ready_rule != 'open':          # 'open' needs only the colour check
            _t0 = time.perf_counter()
            res_r = rmodel.predict(crops, conf=a.ready_conf, imgsz=a.ready_imgsz, verbose=False)
            t_rdy += time.perf_counter() - _t0
            for tid, rr in zip(keys, res_r):
                if getattr(rr, 'probs', None) is not None:
                    votes[tid][rr.names[rr.probs.top1]] += 1
                else:
                    _, _, rc, rk, _ = boxes_of(rr)
                    if len(rc):
                        votes[tid][rr.names[rk[int(np.argmax(rc))]]] += 1
        n_raw_det += len(xyxy)
        if i % 50 == 0:
            print(f'  frame {i}   detections so far {n_raw_det}')
    cap.release()
    n_src = len(jpgs)
    H, W = cv2.imdecode(jpgs[0], cv2.IMREAD_COLOR).shape[:2]

    # ================= MAP MERGE (dedup) =================
    raw = list(frames_of)
    tracks = [t for t in raw if len(frames_of[t]) >= a.min_frames]
    pos, size = {}, {}
    for t in tracks:
        arr = np.array(mpos[t])
        w_ = arr[:, 2] / arr[:, 2].sum()          # weight close (large) sightings more
        pos[t] = (float((arr[:, 0] * w_).sum()), float((arr[:, 1] * w_).sum()))
        x1, y1, x2, y2 = best[t][2]
        size[t] = max(x2 - x1, y2 - y1)
    parent = {t: t for t in tracks}

    def find(t):
        while parent[t] != t:
            parent[t] = parent[parent[t]]; t = parent[t]
        return t
    order = sorted(tracks, key=lambda t: pos[t][0])
    for ia, ta in enumerate(order):
        for tb in order[ia + 1:]:
            if pos[tb][0] - pos[ta][0] > 2 * max(size.values(), default=50):
                break
            r = a.merge * (size[ta] + size[tb]) / 2
            if math.hypot(pos[ta][0] - pos[tb][0], pos[ta][1] - pos[tb][1]) < r \
                    and not (frames_of[ta] & frames_of[tb]):
                parent[find(tb)] = find(ta)
    groups = defaultdict(list)
    for t in tracks:
        groups[find(t)].append(t)
    flowers = {}
    for root, mem in groups.items():
        v = Counter()
        for m in mem:
            v += votes[m]
        bt = max(mem, key=lambda m: best[m][0])
        n = sum(v.values())
        ov = [x for m in mem for x in openv[m]]
        model_ready = n > 0 and v[a.ready_class] / n >= a.ready_share
        open_ready = bool(ov) and float(np.median(ov)) >= a.open_thresh
        if not n and not ov:
            stage = 'unchecked'
        elif a.ready_rule == 'model':
            stage = 'ready' if model_ready else 'not_ready'
        elif a.ready_rule == 'open':
            stage = 'ready' if open_ready else 'not_ready'
        else:
            stage = 'ready' if (model_ready or open_ready) else 'not_ready'
        flowers[root] = {'members': mem, 'x': float(np.mean([pos[m][0] for m in mem])),
                         'y': float(np.mean([pos[m][1] for m in mem])), 'stage': stage, 'votes': dict(v),
                         'best': best[bt], 'first': min(min(frames_of[m]) for m in mem)}
    track_root = {m: r for r, f in flowers.items() for m in f['members']}
    ready = [r for r, f in flowers.items() if f['stage'] == 'ready']

    # ================= ROUTES (same rule as mission_orchestrator) =================
    if not flowers:
        raise SystemExit(f'no flowers kept: {len(raw)} raw tracks, {len(tracks)} seen >= {a.min_frames} frames '
                         f'(detector {a.detector}, conf {a.conf}). Try a lower --conf or --min-frames 3.')
    xs = [f['x'] for f in flowers.values()]; ys = [f['y'] for f in flowers.values()]
    mx0, mx1, my0, my1 = min(xs), max(xs), min(ys), max(ys)
    base_y = my1 + 0.08 * (my1 - my0 + 1)
    bases = [(mx0 + (k + 0.5) * (mx1 - mx0) / N, base_y) for k in range(N)]
    parts = [[] for _ in range(N)]
    srt = sorted(ready, key=lambda r: (flowers[r]['x'], flowers[r]['y']))
    if a.split == 'stage15':
        # exact Stage 15 rule: least-loaded drone, base nearest in x (interleaves lanes)
        for r in srt:
            mc = min(len(q) for q in parts)
            cand = [d for d in range(N) if len(parts[d]) == mc]
            d = min(cand, key=lambda d: abs(flowers[r]['x'] - bases[d][0]))
            parts[d].append((r, flowers[r]['x'], flowers[r]['y']))
    else:
        # balanced contiguous lanes: equal counts, each drone keeps its own strip
        for d, chunk in enumerate(np.array_split(np.arange(len(srt)), N)):
            parts[d] = [(srt[j], flowers[srt[j]]['x'], flowers[srt[j]]['y']) for j in chunk]
    routes = [[q[0] for q in nn_2opt(parts[d], bases[d])] for d in range(N)]
    owner = {r: d for d in range(N) for r in routes[d]}

    # per-drone timeline (map units; speed so a typical hop takes --fly-seconds)
    hops = [math.hypot(flowers[b]['x'] - flowers[c]['x'], flowers[b]['y'] - flowers[c]['y'])
            for rt in routes for b, c in zip(rt, rt[1:])]
    speed = (float(np.median(hops)) if hops else 100.0) / a.fly_seconds
    D = a.visit_seconds

    def build_plans(rts, home):
        plans_, done_ = [], {}
        for d in range(N):
            segs, t, cur = [], 0.0, bases[d]
            for r in rts[d]:
                tgt = (flowers[r]['x'], flowers[r]['y'])
                ft = max(0.6 * a.fly_seconds, math.hypot(tgt[0] - cur[0], tgt[1] - cur[1]) / speed)
                segs.append(('fly', t, t + ft, cur, tgt, r)); t += ft
                segs.append(('visit', t, t + D, tgt, tgt, r)); done_[r] = t + 0.8 * D; t += D
                cur = tgt
            if home:
                ft = max(0.6 * a.fly_seconds, math.hypot(bases[d][0] - cur[0], bases[d][1] - cur[1]) / speed)
                segs.append(('home', t, t + ft, cur, bases[d], None)); t += ft
            plans_.append((segs, t))
        return plans_, done_

    full_plans, full_done = build_plans(routes, True)        # the whole mission (summary)
    k_show = a.show_per_drone if a.show_per_drone > 0 else 10 ** 9
    shown = [rt[:k_show] for rt in routes]
    truncated = any(len(s_) < len(rt) for s_, rt in zip(shown, routes))
    plans, done_at = build_plans(shown, not truncated)      # what the video shows, at real speed
    poll_T = max(t for _, t in plans) + 1.0

    # ================= OUTPUT FILES =================
    stem = os.path.splitext(os.path.basename(src))[0]
    out_dir = os.path.join(FYP, 'videos', 'mission', stem)
    os.makedirs(out_dir, exist_ok=True)
    with open(os.path.join(out_dir, 'flowers.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['flower_id', 'map_x', 'map_y', 'stage', 'drone', 'tracks_merged', 'votes', 'open_share'])
        for r, fl in flowers.items():
            w.writerow([r, round(fl['x'], 1), round(fl['y'], 1), fl['stage'], owner.get(r, ''),
                        len(fl['members']), fl['votes'],
                        round(float(np.median([x for m in fl['members'] for x in openv[m]] or [0])), 3)])
    if a.export_crops:                                   # data for retraining the bloom-stage model
        for r, fl in flowers.items():
            _, bfi, (x1, y1, x2, y2) = fl['best']
            img = cv2.imdecode(jpgs[bfi], cv2.IMREAD_COLOR)
            pw, ph = 0.15 * (x2 - x1), 0.15 * (y2 - y1)
            c = img[int(max(0, y1 - ph)):int(min(H, y2 + ph)), int(max(0, x1 - pw)):int(min(W, x2 + pw))]
            if c.size:
                d_ = os.path.join(out_dir, 'crops', fl['stage'])
                os.makedirs(d_, exist_ok=True)
                cv2.imwrite(os.path.join(d_, f'flower_{r}.jpg'), c)
    with open(os.path.join(out_dir, 'routes.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['drone', 'order', 'flower_id', 'map_x', 'map_y', 'pollinated_at_s'])
        for d in range(N):
            for k, r in enumerate(routes[d]):
                w.writerow([d, k + 1, r, round(flowers[r]['x'], 1), round(flowers[r]['y'], 1),
                            round(full_done[r], 1)])
    # audit frames: yellow = tracked (used by the mission), red = the detector saw it
    # in this frame but the tracker had not confirmed it yet, unboxed = true miss
    if a.detector == 'world':
        raw_det = YOLO(a.world_model); raw_det.set_classes(['sunflower'])
    else:
        raw_det = YOLO(os.path.expanduser(a.model))
    for k, fr in enumerate((0.25, 0.5, 0.75)):           # frames for a hand count
        fi = min(n_src - 1, int(fr * n_src))
        img = cv2.imdecode(jpgs[fi], cv2.IMREAD_COLOR)
        tb = []
        for tid, poly in frame_dets[fi]:
            cv2.polylines(img, [poly.reshape(-1, 1, 2)], True, YEL, 2)
            tb.append((poly[:, 0].min(), poly[:, 1].min(), poly[:, 0].max(), poly[:, 1].max()))
        rr = raw_det.predict(img, conf=a.conf, imgsz=a.imgsz, verbose=False)[0]
        rx, rp, _, _, _ = boxes_of(rr)
        extra = 0
        for (x1, y1, x2, y2), poly in zip(rx, rp):
            if (x2 - x1) > a.max_box * W or (y2 - y1) > a.max_box * H:
                continue
            cx, cy = (x1 + x2) / 2, (y1 + y2) / 2
            if not any(b[0] <= cx <= b[2] and b[1] <= cy <= b[3] for b in tb):
                cv2.polylines(img, [np.asarray(poly).reshape(-1, 1, 2)], True, (0, 0, 255), 2)
                extra += 1
        cv2.rectangle(img, (0, 0), (img.shape[1], 44), BLACK, -1)
        put(img, f'frame {fi + 1}: yellow tracked {len(frame_dets[fi])}, red detected-not-tracked {extra}'
                 f' - count flowers with NO box', (10, 30), 0.7, WHITE, 2)
        cv2.imwrite(os.path.join(out_dir, f'audit_{k + 1}.jpg'), img)

    stages = Counter(f['stage'] for f in flowers.values())
    single = max((t for _, t in full_plans), default=0)
    one_drone = sum(len(rt) for rt in routes) * (D + a.fly_seconds)
    import torch, platform
    device_name = (torch.cuda.get_device_name(0) if torch.cuda.is_available() else 'CPU') + f' / {platform.machine()}'
    summary = [
        f'video: {src}  ({n_src} frames, {n_src / sfps:.1f} s)   detector: {a.detector}',
        f'SURVEY   raw tracks {len(raw)} -> tracks seen >= {a.min_frames} frames {len(tracks)}'
        f'   (oversized boxes rejected: {n_big})',
        f'MERGE    {len(tracks)} tracks -> {len(flowers)} unique flowers '
        f'({len(tracks) - len(flowers)} double counts removed)',
        f'STAGES   ({a.ready_rule}) ready {stages["ready"]}, not ready {stages["not_ready"]}, '
        f'too small to check {stages["unchecked"]}',
        f'ROUTES   {N} drones, flowers per drone {[len(rt) for rt in routes]} (balanced + NN/2-opt)',
        f'POLLINATED {len(owner)}/{len(ready)} ready flowers, 0 visited twice, 0 shared',
        f'MISSION  swarm {single:.0f} s vs one drone ~{one_drone:.0f} s (x{one_drone / max(single, 1):.1f})',
        f'MISSED   detected ready flowers missed: {len(ready) - len(owner)}. Flowers never detected:',
        f'         hand-count audit_1..3.jpg (the boxes vs. the flowers you see).',
        f'AI SPEED detect+track {1000 * t_det / max(n_src, 1):.0f} ms/frame, stage check '
        f'{1000 * t_rdy / max(n_src, 1):.0f} ms/frame on {device_name} (imgsz {a.imgsz})']
    with open(os.path.join(out_dir, 'summary.txt'), 'w') as f:
        f.write('\n'.join(summary) + '\n')

    # ================= PASS 2: render the mission =================
    CW, CH = 1920, 1080
    MW, MH = 1080, 1080                 # map panel
    TW, TH = (CW - MW) // 2, 240        # 6 tiles 420 x 240, 2 cols x 3 rows
    PX, TY0 = MW, CH - 3 * TH           # right panel x, tiles start y (360)
    span = max(mx1 - mx0, base_y - my0, 1)
    sc = min((MW - 80) / max(mx1 - mx0, 1), (MH - 150) / max(base_y - my0, 1))
    ox, oy = 40 - mx0 * sc + (MW - 80 - (mx1 - mx0) * sc) / 2, 90 - my0 * sc

    def m2p(x, y):
        return int(ox + x * sc), int(oy + y * sc)

    cache = {}

    def frame_at(fi):
        if fi not in cache:
            if len(cache) > 40:
                cache.pop(next(iter(cache)))
            cache[fi] = cv2.imdecode(jpgs[fi], cv2.IMREAD_COLOR)
        return cache[fi]

    T_survey = n_src / sfps * a.survey_slow
    T_merge, T_routes = 4.0, 3.0
    T0_poll = T_survey + T_merge + T_routes
    T_end = T0_poll + poll_T + 4.0
    writer = cv2.VideoWriter(os.path.join(out_dir, 'mission.mp4'), cv2.VideoWriter_fourcc(*'mp4v'), a.fps, (CW, CH))
    print(f'pass 2: rendering {T_end:.0f} s of mission video ...')

    def drone_icon(img, pt, col, d):
        cv2.circle(img, pt, 11, col, -1); cv2.circle(img, pt, 11, BLACK, 2)
        put(img, str(d), (pt[0] - 5, pt[1] + 5), 0.45, BLACK, 2)

    def drone_state(d, tp):
        """Return (map position, label, tile spec) for drone d at pollination time tp."""
        segs, tend = plans[d]
        if tp <= 0:
            return bases[d], 'ROUTE RECEIVED', None
        for kind, t0, t1, p0, p1, r in segs:
            if t0 <= tp < t1:
                u = (tp - t0) / (t1 - t0)
                if kind == 'fly':
                    e = ease(u)
                    return (p0[0] + (p1[0] - p0[0]) * e, p0[1] + (p1[1] - p0[1]) * e), \
                        f'FLYING TO #{r}', ('fly', r, e)
                if kind == 'visit':
                    lab = 'APPROACHING' if u < 0.42 else 'POLLINATING' if u < 0.8 else 'LEAVING'
                    return p0, f'{lab} #{r}', ('visit', r, u)
                e = ease(u)
                return (p0[0] + (p1[0] - p0[0]) * e, p0[1] + (p1[1] - p0[1]) * e), 'RETURNING TO BASE', None
        if truncated and segs:
            return segs[-1][4], f'CONTINUING ROUTE ({len(routes[d]) - len(shown[d])} more)', None
        return bases[d], 'AT BASE (DAY DONE)', None

    clock = time.perf_counter()
    n_out = int(T_end * a.fps)
    try:
        for k in range(n_out):
            t = k / a.fps
            cv = np.zeros((CH, CW, 3), np.uint8)
            mp = np.full((MH, MW, 3), (38, 58, 46), np.uint8)
            if t < T_survey:
                phase, fi = 'SURVEY: 6 drones scan the field', min(n_src - 1, int(t / a.survey_slow * sfps))
            elif t < T_survey + T_merge:
                phase, fi = 'MAP MERGE: all observations -> one map, duplicates removed', n_src - 1
            elif t < T0_poll:
                phase, fi = 'ROUTES: balanced split + NN / 2-opt per drone', n_src - 1
            elif t < T0_poll + poll_T:
                phase, fi = 'POLLINATING', n_src - 1
            else:
                phase, fi = ('DEMO END - MISSION CONTINUES' if truncated else 'MISSION COMPLETE'), n_src - 1
            tp = t - T0_poll

            # bases
            for d, b in enumerate(bases):
                bp = m2p(*b)
                cv2.rectangle(mp, (bp[0] - 18, bp[1] - 10), (bp[0] + 18, bp[1] + 10), DCOL[d], 2)
            # flowers
            for r, fl in flowers.items():
                if t < T_survey and fl['first'] > fi:
                    continue
                pt = m2p(fl['x'], fl['y'])
                if t < T_survey + T_merge:
                    col = YEL if fl['stage'] == 'ready' else DGREY
                elif r in owner:
                    col = WHITE if (r in done_at and tp >= done_at[r]) else DCOL[owner[r]]
                else:
                    col = DGREY
                cv2.circle(mp, pt, 5 if r in owner else 3, col, -1)
            # routes
            if t >= T_survey + T_merge:
                for d in range(N):
                    pts = [m2p(*bases[d])] + [m2p(flowers[r]['x'], flowers[r]['y']) for r in routes[d]]
                    if len(pts) > 1:
                        cv2.polylines(mp, [np.array(pts).reshape(-1, 1, 2)], False, DCOL[d], 1, cv2.LINE_AA)
            # drones
            labels, tiles = [], []
            for d in range(N):
                if t < T_survey:
                    cx, cy = cum[fi]
                    sx = (d + 0.5) * W / N - cx
                    sy = 0.65 * H - cy
                    u = min(1.0, t / 2.0)
                    pos_ = (bases[d][0] + (sx - bases[d][0]) * ease(u), bases[d][1] + (sy - bases[d][1]) * ease(u))
                    labels.append('SURVEYING' if u >= 1 else 'TAKING OFF')
                    tiles.append(('survey', d))
                elif t < T0_poll:
                    pos_ = bases[d]; labels.append('WAITING FOR ROUTE' if t < T_survey + T_merge else 'ROUTE RECEIVED')
                    tiles.append(None)
                else:
                    pos_, lab, spec = drone_state(d, tp)
                    labels.append(lab); tiles.append(spec)
                drone_icon(mp, m2p(*pos_), DCOL[d], d)
            if t < T_survey:                       # current camera footprint
                cx, cy = cum[fi]
                cv2.rectangle(mp, m2p(-cx, -cy), m2p(W - cx, H - cy), WHITE, 1)
            cv2.rectangle(mp, (0, 0), (MW, 70), BLACK, -1)
            put(mp, phase, (15, 32), 0.85, WHITE, 2)
            donen = sum(1 for r in done_at if tp >= done_at[r])
            put(mp, f'flowers on map {sum(1 for f in flowers.values() if t >= T_survey or f["first"] <= fi)}'
                    f'   ready {len(ready)}   pollinated {donen}/{len(owner)}   (map from the real video)',
                (15, 58), 0.55, GREY, 1)
            if t >= T0_poll:
                mt = min(tp, poll_T)
                put(mp, f'mission clock {int(mt // 60):02d}:{int(mt % 60):02d}  (real speed)',
                    (MW - 330, 32), 0.6, YEL, 1)
            if truncated and t >= T0_poll + poll_T:
                put(mp, f'Video shows the first {k_show} flowers per drone at real speed.', (40, MH - 90), 0.6, YEL, 1)
                put(mp, f'Full mission: {sum(map(len, routes))} flowers in {single / 60:.1f} min (see summary).',
                    (40, MH - 60), 0.6, YEL, 1)
            cv[:, :MW] = mp

            # status panel
            put(cv, 'ORCHESTRATOR', (PX + 20, 40), 0.9, WHITE, 2)
            put(cv, 'drone  route  done  state', (PX + 20, 75), 0.55, GREY, 1)
            for d in range(N):
                y = 105 + d * 34
                cv2.rectangle(cv, (PX + 20, y - 16), (PX + 36, y), DCOL[d], -1)
                dn = sum(1 for r in routes[d] if r in done_at and tp >= done_at[r])
                put(cv, f'  {d}     {len(routes[d]):3d}   {dn:3d}   {labels[d]}', (PX + 38, y), 0.55, WHITE, 1)
            put(cv, f'merge: {len(tracks)} tracks -> {len(flowers)} flowers   ready {len(ready)}',
                (PX + 20, 330), 0.5, GREY, 1)

            # drone cameras
            for d in range(N):
                tx0, ty0 = PX + (d % 2) * TW, TY0 + (d // 2) * TH
                spec = tiles[d]
                if spec and spec[0] == 'survey':
                    img = frame_at(fi).copy()
                    for tid, poly in frame_dets[fi]:
                        root = track_root.get(tid)
                        c = YEL if root is not None and flowers[root]['stage'] == 'ready' else GREY
                        cv2.polylines(img, [poly.reshape(-1, 1, 2)], True, c, 2)
                    tile, _ = zoom_to(img, (d + 0.5) * W / N, 0.65 * H, 2.2, TW, TH)
                elif spec:
                    kind, r, u = spec
                    _, bfi, (x1, y1, x2, y2) = flowers[r]['best']
                    img = frame_at(bfi)
                    fx, fy = (x1 + x2) / 2, (y1 + y2) / 2
                    zmax = float(np.clip(0.6 * H / max(y2 - y1, x2 - x1, 1), 2.5, 14.0))
                    brush = 0.0
                    if kind == 'fly':
                        z, ccx, ccy = 1 + u, W / 2 + (fx - W / 2) * u, H / 2 + (fy - H / 2) * u
                    elif u < 0.42:
                        z, ccx, ccy = 2 + (zmax - 2) * ease(u / 0.42), fx, fy
                    elif u < 0.8:
                        z, ccx, ccy, brush = zmax, fx, fy, (u - 0.42) / 0.38
                    else:
                        e = ease((u - 0.8) / 0.2)
                        z, ccx, ccy = zmax + (1 - zmax) * e, fx + (W / 2 - fx) * e, fy + (H / 2 - fy) * e
                    tile, tf = zoom_to(img, ccx, ccy, z, TW, TH)
                    cv2.rectangle(tile, tv(x1, y1, tf), tv(x2, y2, tf), DCOL[d], 2)
                    c = tv(fx, fy, tf)
                    cv2.drawMarker(tile, c, WHITE, cv2.MARKER_CROSS, 22, 1)
                    if brush:
                        cv2.circle(tile, c, int(10 + 18 * abs(np.sin(brush * 6 * np.pi))), YEL, 3)
                        cv2.rectangle(tile, (TW - 120, 38), (TW - 120 + int(100 * brush), 46), (0, 230, 0), -1)
                else:
                    tile = np.full((TH, TW, 3), 22, np.uint8)
                    put(tile, labels[d], (20, TH // 2), 0.6, WHITE, 1)
                cv2.rectangle(tile, (0, 0), (TW, 26), BLACK, -1)
                put(tile, f'DRONE {d}  {labels[d]}', (6, 18), 0.48, DCOL[d], 1)
                cv2.rectangle(tile, (0, 0), (TW - 1, TH - 1), DCOL[d], 2)
                cv[ty0:ty0 + TH, tx0:tx0 + TW] = tile

            if t >= T0_poll + poll_T:
                for j, line in enumerate(summary[1:7]):
                    put(cv, line, (40, 150 + j * 40), 0.62, WHITE, 2)

            writer.write(cv)
            if a.show:
                cv2.imshow('Stage 17 - mission on real video', cv2.resize(cv, (1440, 810)))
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

    print('\n--- summary ---\n' + '\n'.join(summary) + f'\nfolder: {out_dir}')


if __name__ == '__main__':
    main()
