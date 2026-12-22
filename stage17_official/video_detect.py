#!/usr/bin/env python3
"""Stage 17 video detector: run the trained YOLO model(s) on a real video.

Source can be a video file or a YouTube link.
  python3 video_detect.py ~/Videos/field.mp4 --show
  python3 video_detect.py "https://www.youtube.com/watch?v=XXXX" --show
  python3 video_detect.py field.mp4 --model sunflower_best.pt --model readiness_best.pt

Outputs (in ~/Desktop/FYP/videos/detections/):
  <name>_detected.mp4   the video with boxes drawn on every frame
  <name>_detections.csv per-frame count, mean confidence, inference time
Options:
  --show   live window while it runs (press q to stop)
  --ros    also publish the annotated frames on /video/debug_image
"""
import argparse, csv, os, sys, time

import cv2
from ultralytics import YOLO

FYP = os.path.expanduser('~/Desktop/FYP')
DEFAULT_MODEL = os.path.join(FYP, 'ros2_ws', 'sunflower_best.pt')
COLOURS = [(0, 255, 255), (255, 0, 255), (0, 255, 0)]


def fetch(source):
    """Return a local file path. Downloads YouTube links with yt-dlp (<=720p)."""
    if not source.startswith(('http://', 'https://')):
        path = os.path.expanduser(source)
        if not os.path.isfile(path):
            sys.exit(f'file not found: {path}')
        return path
    try:
        import yt_dlp
    except ImportError:
        sys.exit('yt-dlp missing. Install:  pip install --user --break-system-packages yt-dlp')
    d = os.path.join(FYP, 'videos', 'input')
    os.makedirs(d, exist_ok=True)
    opts = {'outtmpl': os.path.join(d, '%(id)s.%(ext)s'),
            'format': 'bv*[height<=720][ext=mp4]/b[height<=720][ext=mp4]/b[ext=mp4]/b',
            'quiet': True, 'noplaylist': True}
    with yt_dlp.YoutubeDL(opts) as y:
        info = y.extract_info(source, download=True)
        path = y.prepare_filename(info)
    print(f'downloaded: {path}')
    return path


def box_stats(r):
    """Count and confidences for detect or OBB results."""
    res = r.obb if getattr(r, 'obb', None) is not None else r.boxes
    if res is None or len(res) == 0:
        return 0, []
    return len(res), res.conf.tolist()


def main():
    p = argparse.ArgumentParser()
    p.add_argument('source', help='video file or YouTube link')
    p.add_argument('--model', action='append', help='repeat for several models')
    p.add_argument('--conf', type=float, default=0.25)
    p.add_argument('--imgsz', type=int, default=640)
    p.add_argument('--every', type=int, default=1, help='process every Nth frame')
    p.add_argument('--max-seconds', type=float, default=0, help='0 = whole video')
    p.add_argument('--show', action='store_true')
    p.add_argument('--ros', action='store_true')
    a = p.parse_args()

    paths = [os.path.expanduser(m) for m in (a.model or [DEFAULT_MODEL])]
    models = [YOLO(m) for m in paths]
    names = [os.path.splitext(os.path.basename(m))[0] for m in paths]

    src = fetch(a.source)
    cap = cv2.VideoCapture(src)
    if not cap.isOpened():
        sys.exit(f'cannot open video: {src}')
    fps = cap.get(cv2.CAP_PROP_FPS) or 25.0
    total = int(cap.get(cv2.CAP_PROP_FRAME_COUNT) or 0)

    out_dir = os.path.join(FYP, 'videos', 'detections')
    os.makedirs(out_dir, exist_ok=True)
    stem = os.path.splitext(os.path.basename(src))[0]
    out_mp4 = os.path.join(out_dir, f'{stem}_detected.mp4')
    out_csv = os.path.join(out_dir, f'{stem}_detections.csv')

    pub = br = node = None
    if a.ros:
        import rclpy
        from sensor_msgs.msg import Image
        from cv_bridge import CvBridge
        rclpy.init()
        node = rclpy.create_node('stage17_video_detect')
        pub = node.create_publisher(Image, '/video/debug_image', 5)
        br = CvBridge()

    writer = None
    f = open(out_csv, 'w', newline='')
    w = csv.writer(f)
    w.writerow(['frame', 'time_s'] + [f'{n}_{k}' for n in names for k in ('count', 'mean_conf', 'ms')])
    stats = {n: {'frames': 0, 'hit': 0, 'dets': 0, 'ms': 0.0} for n in names}
    i = 0
    print(f'video: {src}  ({total} frames, {fps:.0f} fps)  models: {", ".join(names)}')
    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                break
            i += 1
            t_video = i / fps
            if a.max_seconds and t_video > a.max_seconds:
                break
            if (i - 1) % a.every:
                continue
            out = frame.copy()
            row = [i, round(t_video, 2)]
            y = 28
            for m, n, col in zip(models, names, COLOURS):
                t = time.time()
                r = m.predict(frame, conf=a.conf, imgsz=a.imgsz, verbose=False)[0]
                ms = (time.time() - t) * 1000
                cnt, confs = box_stats(r)
                out = r.plot(img=out, labels=True, conf=True)
                cv2.putText(out, f'{n}: {cnt}', (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.8, col, 2)
                y += 30
                s = stats[n]
                s['frames'] += 1; s['hit'] += cnt > 0; s['dets'] += cnt; s['ms'] += ms
                row += [cnt, round(sum(confs) / len(confs), 3) if confs else 0, round(ms, 1)]
            w.writerow(row)
            if writer is None:
                h, wd = out.shape[:2]
                writer = cv2.VideoWriter(out_mp4, cv2.VideoWriter_fourcc(*'mp4v'),
                                         fps / a.every, (wd, h))
            writer.write(out)
            if pub is not None:
                pub.publish(br.cv2_to_imgmsg(out, 'bgr8'))
            if a.show:
                cv2.imshow('Stage 17 - YOLO on video', out)
                if cv2.waitKey(1) & 0xFF == ord('q'):
                    break
            if i % 100 == 0 and total:
                print(f'  {i}/{total} frames')
    except KeyboardInterrupt:
        pass
    finally:
        cap.release()
        if writer is not None:
            writer.release()
        f.close()
        if a.show:
            cv2.destroyAllWindows()
        if node is not None:
            node.destroy_node()
            import rclpy
            rclpy.try_shutdown()

    print('\n--- summary ---')
    for n in names:
        s = stats[n]
        if s['frames']:
            print(f'{n}: {s["frames"]} frames | flowers seen in {100 * s["hit"] / s["frames"]:.0f}% '
                  f'| {s["dets"] / s["frames"]:.1f} per frame | {s["ms"] / s["frames"]:.0f} ms/frame')
    print(f'video: {out_mp4}\ncsv:   {out_csv}')


if __name__ == '__main__':
    main()
