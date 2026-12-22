#!/usr/bin/env python3
"""check_partition.py - offline A/B check of the orchestrator's route split.

Run from the Stage16 folder (no ROS, Gazebo or Docker needed):
    python3 check_partition.py

Builds random fields with Field_generator, marks ~70% of flowers as open, and
compares partition_mode 'legacy' (Sem 1) with 'compact' (Sem 2) for N = 2, 4, 6.
Metric = straight-line route length base -> flowers -> base. It is an estimate,
not simulated mission time (it ignores descent and brush time).
"""
import math, random, statistics as st, sys, types
for m in ['rclpy', 'rclpy.node', 'rclpy.qos', 'geometry_msgs', 'geometry_msgs.msg',
          'std_msgs', 'std_msgs.msg', 'sensor_msgs', 'sensor_msgs.msg']:
    sys.modules.setdefault(m, types.ModuleType(m))
class Node: pass
sys.modules['rclpy.node'].Node = Node
for n in ['QoSProfile', 'ReliabilityPolicy', 'DurabilityPolicy', 'HistoryPolicy']:
    setattr(sys.modules['rclpy.qos'], n, object)
for n in ['PoseStamped', 'Twist']: setattr(sys.modules['geometry_msgs.msg'], n, object)
for n in ['Bool', 'Int32', 'Float32', 'String']: setattr(sys.modules['std_msgs.msg'], n, object)

import yaml, Field_generator as FG, mission_orchestrator as MO

class _Log:
    def info(self, *a, **k): pass

def seglen(route, base):
    if not route: return 0.0
    pts = [base] + [(r['x'], r['y']) for r in route] + [base]
    return sum(math.hypot(a[0]-b[0], a[1]-b[1]) for a, b in zip(pts, pts[1:]))

def run(cfg, n, flowers, mode):
    cfg['swarm']['n_drones'] = n
    bases = FG.drone_bases(cfg)
    o = MO.MissionOrchestrator.__new__(MO.MissionOrchestrator)
    o.n_drones, o.day, o.partition_mode = n, 1, mode
    o.get_logger = lambda: _Log()
    o.bases = [{'drone_id': d, 'base_x': x, 'base_y': y} for d, x, y in bases]
    o.landmarks = [{'lm_id': f.flower_id, 'x': f.x, 'y': f.y, 'z': f.head_z, 'state': 'open',
                    'pollinated': False, 'last_seen_day': 1} for f in flowers]
    routes = o._compute_routes()
    ids = sorted(r['flower_id'] for d in routes for r in routes[d])
    assert ids == sorted(l['lm_id'] for l in o.landmarks), 'a flower was lost or duplicated'
    L = [seglen(routes[str(d)], (o.bases[d]['base_x'], o.bases[d]['base_y'])) for d in range(n)]
    span = [(max(r['x'] for r in routes[str(d)]) - min(r['x'] for r in routes[str(d)]))
            if routes[str(d)] else 0.0 for d in range(n)]
    return max(L), sum(L), sum(span) / n

def main(seeds=10, open_fraction=0.7):
    cfg = yaml.safe_load(open('stage16_config.yaml'))
    res = {}
    for seed in range(seeds):
        cfg['swarm']['n_drones'] = 2
        fl = FG.sample_flowers(cfg, random.Random(seed))
        r = random.Random(1000 + seed)
        fl = [f for f in fl if r.random() < open_fraction]
        for n in (2, 4, 6):
            for mode in ('legacy', 'compact'):
                res.setdefault((n, mode), []).append(run(cfg, n, fl, mode))
    print(f"{seeds} random fields, ~{int(open_fraction*100)}% of flowers open")
    print(f"{'N':>2} {'mode':<8} {'longest route m':>16} {'total path m':>13} {'avg x-span m':>13}")
    mean = {}
    for (n, mode), v in sorted(res.items()):
        mean[(n, mode)] = [st.mean(c) for c in zip(*v)]
        m = mean[(n, mode)]
        print(f"{n:>2} {mode:<8} {m[0]:16.1f} {m[1]:13.1f} {m[2]:13.1f}")
    for mode in ('legacy', 'compact'):
        print(f"{mode}: longest-route speed-up N=2 -> N=6 = {mean[(2, mode)][0] / mean[(6, mode)][0]:.2f}x")

if __name__ == '__main__':
    main()
