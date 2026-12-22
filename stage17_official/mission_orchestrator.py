#!/usr/bin/env python3
"""
mission_orchestrator.py — Stage 16 v13 (no-cheat)
==================================================
The orchestrator NEVER reads flower ground truth. It only reads
`drone_bases` from the registry json (pads are infrastructure, not
flower knowledge). Everything it knows about flowers comes from the
drones' enriched survey maps on /survey/drone_N/observations.

PER DAY:
  1. Publish /bloom/current_day (latched). bloom_world opens flowers,
     the dashboard shows the day. No flower data is published.
  2. Fire /swarm/survey_start (latched + 2 s republish).
  3. Drones survey + height-probe, then publish their enriched maps
     (open flowers w/ TOF-measured z, plus bud census) and survey_done.
  4. MERGE: associate observations to the persistent LANDMARK MAP by
     nearest-neighbour position (≤ lm_match_radius, default 0.40 m —
     below the 0.8 m planting spacing). Perception ids change every
     survey; positions don't.
  5. Route ONLY landmarks that are open, not yet pollinated, and
     re-confirmed today. Route entries carry the LANDMARK id.
  6. Drones pollinate; /pollination/drone_N/pollinated returns the
     landmark id → mark pollinated forever (never re-routed).
  7. All DAY_DONE → settle → next day, until day_max.

Boot marker: [v13-nocheat-landmarks]
"""
from __future__ import annotations

import csv, json, math, os, time
from pathlib import Path
from typing import Dict, List

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Bool, Int32, Float32, String


def _expand(p): return os.path.expanduser(os.path.expandvars(p))

INIT, DAY_PUBLISH, SURVEY_RUNNING, MERGING, POLLINATING, DAY_SETTLE, MISSION_COMPLETE = range(7)

LM_ID_BASE = 5000   # landmark ids live far away from perception ids


class MissionOrchestrator(Node):

    def __init__(self):
        super().__init__('mission_orchestrator')

        self.declare_parameter('n_drones',           2)
        self.declare_parameter('mode',               'full_cycle')
        self.declare_parameter('current_day',        1)
        self.declare_parameter('bloom_window_days',  8)
        self.declare_parameter('dedup_radius_m',     0.40)   # = landmark match radius
        self.declare_parameter('bud_merge_radius_m', 0.65)   # bud→open adoption radius
        self.declare_parameter('init_dwell_s',       6.0)
        self.declare_parameter('merge_dwell_s',      2.0)
        self.declare_parameter('day_settle_s',       3.0)
        self.declare_parameter('pollinate_grace_s',  5.0)
        self.declare_parameter('flowers_json',       '/tmp/stage16_flowers.json')
        self.declare_parameter('log_directory',
            '~/Desktop/FYP/mission_outputs/stage16')
        self.declare_parameter('run_id_prefix',      'stage16')
        # Sem 2: how open flowers are split between drones.
        #   compact = contiguous x-strips with equal flower counts (default)
        #   legacy  = Sem 1 behaviour (flowers dealt out in x-order, so every
        #             drone's route spans the whole field) -- kept for A/B runs
        self.declare_parameter('partition_mode',     'compact')

        self.n_drones        = int(self.get_parameter('n_drones').value)
        self.mode            = str(self.get_parameter('mode').value)
        self.day             = int(self.get_parameter('current_day').value)
        self.day_max         = int(self.get_parameter('bloom_window_days').value)
        self.lm_match_r      = float(self.get_parameter('dedup_radius_m').value)
        self.bud_merge_r     = float(self.get_parameter('bud_merge_radius_m').value)
        self.init_dwell      = float(self.get_parameter('init_dwell_s').value)
        self.merge_dwell     = float(self.get_parameter('merge_dwell_s').value)
        self.day_settle      = float(self.get_parameter('day_settle_s').value)
        self.pollinate_grace = float(self.get_parameter('pollinate_grace_s').value)
        self.flowers_json    = str(self.get_parameter('flowers_json').value)
        self.partition_mode  = str(self.get_parameter('partition_mode').value).lower()
        log_dir = _expand(str(self.get_parameter('log_directory').value))
        self.run_id = f"{self.get_parameter('run_id_prefix').value}_{time.strftime('%Y%m%d_%H%M%S')}"

        # NO-CHEAT: only the pad positions are read from the registry.
        # self.flowers does not exist in this orchestrator.
        self.bases: List[dict] = []
        self._load_bases()

        # ── Persistent landmark map (survives across days) ─────────
        # lm: {lm_id, x, y, z, state('open'|'closed'), pollinated,
        #      last_seen_day, n_seen}
        self.landmarks: List[dict] = []
        self._next_lm = LM_ID_BASE

        self.state            = INIT
        self.t0               = time.time()
        self.phase_t0         = time.time()
        self.survey_done      = {i: False for i in range(self.n_drones)}
        self.at_base          = {i: False for i in range(self.n_drones)}
        self.obs_by_drone:    Dict[int, dict] = {}   # latest enriched map per drone
        self.pollinated_today = 0
        self.pollinated_total = 0
        self.poses   = {i: (0.0, 0.0, 0.0) for i in range(self.n_drones)}
        self.states  = {i: 'IDLE' for i in range(self.n_drones)}
        self.battery = {i: 100.0  for i in range(self.n_drones)}
        self._last_start_pub = 0.0

        Path(log_dir).mkdir(parents=True, exist_ok=True)
        self.events_path  = Path(log_dir) / f"events_{self.run_id}.csv"
        self.pollin_path  = Path(log_dir) / f"pollination_{self.run_id}.csv"
        self.telem_path   = Path(log_dir) / f"telemetry_{self.run_id}.csv"
        self.summary_path = Path(log_dir) / f"mission_{self.run_id}.txt"

        self.events_f = open(self.events_path, 'w', newline='')
        self.events_w = csv.writer(self.events_f)
        self.events_w.writerow(['ts','day','drone_id','type','payload_json'])

        self.pollin_f = open(self.pollin_path, 'w', newline='')
        self.pollin_w = csv.writer(self.pollin_f)
        self.pollin_w.writerow(['run_id','day','drone_id','landmark_id','x','y','pollinated_at'])

        self.telem_f = open(self.telem_path, 'w', newline='')
        self.telem_w = csv.writer(self.telem_f)
        header = ['ts','day']
        for i in range(self.n_drones):
            header += [f'D{i}_state',f'D{i}_x',f'D{i}_y',f'D{i}_z',f'D{i}_batt']
        self.telem_w.writerow(header)

        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             history=HistoryPolicy.KEEP_LAST)

        self.pub_day    = self.create_publisher(Int32,  '/bloom/current_day', latched)
        self.pub_start  = self.create_publisher(Bool,   '/swarm/survey_start', latched)
        self.pub_routes = self.create_publisher(String, '/map_merger/routes',  10)
        self.pub_event  = self.create_publisher(String, '/swarm/event',        10)
        self.pub_abort  = self.create_publisher(Bool,   '/swarm/abort',        10)

        for i in range(self.n_drones):
            self.create_subscription(String, f'/survey/drone_{i}/observations',
                                     lambda m,d=i: self._on_obs(d,m), 10)
            self.create_subscription(Bool, f'/swarm/survey_done/drone_{i}',
                                     lambda m,d=i: self._on_survey_done(d,m), 10)
            self.create_subscription(Bool, f'/pollination/drone_{i}/at_base',
                                     lambda m,d=i: self._on_at_base(d,m), 10)
            self.create_subscription(Int32, f'/pollination/drone_{i}/pollinated',
                                     lambda m,d=i: self._on_pollin(d,m), 10)
            self.create_subscription(String, f'/pollination/drone_{i}/state',
                                     lambda m,d=i: self._on_state(d,m), 10)
            self.create_subscription(PoseStamped, f'/pollination/drone_{i}/pose',
                                     lambda m,d=i: self._on_pose(d,m), 10)
            self.create_subscription(Float32, f'/battery/drone_{i}',
                                     lambda m,d=i: self._on_batt(d,m), 10)

        self.create_timer(0.5, self._tick)
        self.create_timer(0.5, self._telemetry)

        self.get_logger().info(
            f"orchestrator up [v14-budmerge+streamguard]. n_drones={self.n_drones} "
            f"start_day={self.day} day_max={self.day_max} "
            f"(no flower ground truth loaded)")
        self._event('mission_start', None, {
            'n_drones': self.n_drones, 'start_day': self.day,
            'day_max': self.day_max})

    def _load_bases(self):
        try:
            with open(_expand(self.flowers_json)) as f:
                data = json.load(f)
            self.bases = list(data.get('drone_bases', []))
            if self.bases:
                self.n_drones = len(self.bases)
        except Exception as e:
            self.get_logger().error(f"bases load failed: {e}")

    # ── Landmark helpers ──────────────────────────────────────────
    def _match_lm(self, x: float, y: float):
        best, best_d = None, self.lm_match_r
        for lm in self.landmarks:
            d = math.hypot(x - lm['x'], y - lm['y'])
            if d < best_d:
                best, best_d = lm, d
        return best

    def _new_lm(self, x, y, z, state):
        lm = {'lm_id': self._next_lm, 'x': float(x), 'y': float(y),
              'z': (float(z) if z is not None else None),
              'state': state, 'pollinated': False,
              'last_seen_day': self.day, 'n_seen': 1}
        self._next_lm += 1
        self.landmarks.append(lm)
        return lm

    def _merge_observations(self):
        """Fold all drones' latest enriched maps into the landmark map."""
        n_new_open = n_new_closed = n_opened = 0
        for did, data in self.obs_by_drone.items():
            # Open, TOF-confirmed flowers
            for o in data.get('observations', []):
                try:
                    ox, oy = float(o['x']), float(o['y'])
                    oz = float(o.get('z', 1.7))
                except (KeyError, ValueError, TypeError):
                    continue
                lm = self._match_lm(ox, oy)
                if lm is None:
                    # v14: a newly-opened flower's position estimate can land
                    # further from its earlier BUD estimate than lm_match_r
                    # (bud positions are never TOF-refined). Before creating a
                    # duplicate, adopt the nearest CLOSED landmark within
                    # bud_merge_r and convert it to open.
                    bud_lm, bud_d = None, self.bud_merge_r
                    for l2 in self.landmarks:
                        if l2['state'] != 'closed':
                            continue
                        d2 = math.hypot(ox - l2['x'], oy - l2['y'])
                        if d2 < bud_d:
                            bud_lm, bud_d = l2, d2
                    if bud_lm is not None:
                        bud_lm['state'] = 'open'
                        bud_lm['x'], bud_lm['y'], bud_lm['z'] = ox, oy, oz
                        bud_lm['n_seen'] += 1
                        bud_lm['last_seen_day'] = self.day
                        n_opened += 1
                    else:
                        self._new_lm(ox, oy, oz, 'open')
                        n_new_open += 1
                else:
                    if lm['state'] != 'open':
                        lm['state'] = 'open'
                        n_opened += 1
                    # refine position (running mean) + take measured z
                    n = lm['n_seen']
                    lm['x'] = (lm['x']*n + ox) / (n+1)
                    lm['y'] = (lm['y']*n + oy) / (n+1)
                    lm['z'] = oz
                    lm['n_seen'] = n + 1
                    lm['last_seen_day'] = self.day
            # Bud census (closed flowers — memorized, never routed)
            for b in data.get('bud_observations', []):
                try:
                    bx, by = float(b['x']), float(b['y'])
                except (KeyError, ValueError, TypeError):
                    continue
                lm = self._match_lm(bx, by)
                if lm is None:
                    self._new_lm(bx, by, None, 'closed')
                    n_new_closed += 1
                # an existing landmark is never downgraded by a bud sighting
        return n_new_open, n_new_closed, n_opened

    # ── Day publish (calendar only — no flower data) ──────────────
    def _publish_day(self):
        dm = Int32(); dm.data = self.day
        self.pub_day.publish(dm)
        n_open   = sum(1 for l in self.landmarks if l['state'] == 'open')
        n_closed = sum(1 for l in self.landmarks if l['state'] == 'closed')
        n_poll   = sum(1 for l in self.landmarks if l['pollinated'])
        self.get_logger().info(
            f"day {self.day}: landmark map has {len(self.landmarks)} entries "
            f"(open={n_open} closed={n_closed} pollinated={n_poll}) — "
            f"drones will now discover today's field")
        self._event('day_start', None, {
            'day': self.day, 'known_landmarks': len(self.landmarks),
            'known_open': n_open, 'known_closed': n_closed,
            'already_pollinated': n_poll})

    # ── Subscriber callbacks ──────────────────────────────────────
    def _on_obs(self, did, m):
        try:
            data = json.loads(m.data)
            # v14: provisional in-flight streams are for the DASHBOARD only.
            # The orchestrator discards them so routing can only ever be fed
            # by the post-TOF enriched map. Cheap structural guarantee.
            if data.get('provisional'):
                return
            # snapshot semantics: REPLACE this drone's map
            self.obs_by_drone[did] = data
        except Exception:
            pass

    def _on_survey_done(self, did, m):
        if m.data and not self.survey_done.get(did, False):
            self.survey_done[did] = True
            n = len(self.obs_by_drone.get(did, {}).get('observations', []))
            nb = len(self.obs_by_drone.get(did, {}).get('bud_observations', []))
            self._event('survey_done', did, {'n_open_confirmed': n, 'n_buds': nb})

    def _on_at_base(self, did, m):
        was = self.at_base.get(did, False)
        self.at_base[did] = bool(m.data)
        if m.data and not was:
            self._event('drone_at_base', did, {})

    def _on_pollin(self, did, m):
        lm_id = int(m.data)
        lm = next((l for l in self.landmarks if l['lm_id'] == lm_id), None)
        if lm is None:
            self.get_logger().warning(f"pollinated unknown landmark {lm_id}")
            return
        if lm['pollinated']:
            return
        lm['pollinated'] = True
        self.pollinated_today += 1
        self.pollinated_total += 1
        ts = time.time()
        self._event('pollination_success', did,
                    {'flower_id': lm_id, 'x': round(lm['x'],3), 'y': round(lm['y'],3),
                     'cumulative_total': self.pollinated_total})
        self.pollin_w.writerow([self.run_id, self.day, did, lm_id,
                                round(lm['x'],3), round(lm['y'],3),
                                time.strftime('%Y-%m-%d %H:%M:%S', time.localtime(ts))])
        self.pollin_f.flush()

    def _on_state(self, did, m):  self.states[did] = str(m.data)
    def _on_pose(self, did, m):
        self.poses[did] = (m.pose.position.x, m.pose.position.y, m.pose.position.z)
    def _on_batt(self, did, m):   self.battery[did] = float(m.data)

    # ── Routing: open + unpollinated + re-confirmed today ─────────
    def _compute_routes(self) -> dict:
        todo = [l for l in self.landmarks
                if l['state'] == 'open' and not l['pollinated']
                and l['last_seen_day'] == self.day
                and l['z'] is not None]
        self.get_logger().info(
            f"route: {len(todo)} open unpollinated landmark(s) confirmed today")
        if not todo:
            return {str(i): [] for i in range(self.n_drones)}

        todo.sort(key=lambda l: (l['x'], l['y']))
        partitions = [[] for _ in range(self.n_drones)]
        base_xs = [b['base_x'] for b in self.bases] if self.bases else [0.0]*self.n_drones
        base_ys = [b['base_y'] for b in self.bases] if self.bases else [-1.0]*self.n_drones

        if self.partition_mode == 'legacy':
            for f in todo:
                min_c = min(len(p) for p in partitions)
                cands = [d for d in range(self.n_drones) if len(partitions[d]) == min_c]
                best  = min(cands, key=lambda d: abs(f['x'] - base_xs[d]))
                partitions[best].append(f)
        else:
            # compact: todo is sorted by x, so cut it into n contiguous slices of
            # (almost) equal size. Drone d gets slice d; pads are ordered by x,
            # so drones keep their left-to-right order and rarely cross paths.
            n, k = self.n_drones, len(todo)
            partitions = [todo[d * k // n:(d + 1) * k // n] for d in range(n)]

        routes = {}
        for did in range(self.n_drones):
            base = (base_xs[did], base_ys[did])
            rem, cur, path = list(partitions[did]), base, []
            while rem:
                nxt = min(rem, key=lambda f: math.hypot(f['x']-cur[0], f['y']-cur[1]))
                path.append(nxt); cur = (nxt['x'], nxt['y']); rem.remove(nxt)
            routes[str(did)] = [{'flower_id': int(f['lm_id']),
                                 'x': round(float(f['x']),3),
                                 'y': round(float(f['y']),3),
                                 'z': round(float(f['z']),3)} for f in path]
        return routes

    # ── State machine ─────────────────────────────────────────────
    def _tick(self):
        now = time.time()

        if self.state == INIT:
            if (now - self.phase_t0) >= self.init_dwell:
                self._enter(DAY_PUBLISH)

        elif self.state == DAY_PUBLISH:
            self._publish_day()
            self.survey_done = {i: False for i in range(self.n_drones)}
            self.obs_by_drone = {}
            self.pollinated_today = 0
            sm = Bool(); sm.data = True
            for _ in range(3): self.pub_start.publish(sm)
            self._event('survey_start', None, {'day': self.day})
            self._enter(SURVEY_RUNNING)

        elif self.state == SURVEY_RUNNING:
            if (now - self._last_start_pub) >= 2.0:
                sm = Bool(); sm.data = True
                self.pub_start.publish(sm)
                self._last_start_pub = now
            if all(self.survey_done.values()):
                self._enter(MERGING)

        elif self.state == MERGING:
            if (now - self.phase_t0) < self.merge_dwell: return
            n_open, n_closed, n_opened = self._merge_observations()
            routes = self._compute_routes()
            rm = String()
            rm.data = json.dumps({'day': self.day, 'routes': routes},
                                 separators=(',',':'))
            for _ in range(3): self.pub_routes.publish(rm)
            counts = {k: len(v) for k,v in routes.items()}
            self._event('merge_complete', None,
                        {'new_open': n_open, 'new_closed': n_closed,
                         'newly_opened': n_opened,
                         'landmarks_total': len(self.landmarks)})
            self._event('routes_assigned', None,
                        {'route_counts': counts, 'day': self.day})
            self.get_logger().info(
                f"merge: +{n_open} new open, +{n_closed} new closed, "
                f"{n_opened} opened since last seen → routes {counts}")
            self._enter(POLLINATING)

        elif self.state == POLLINATING:
            if (now - self.phase_t0) < self.pollinate_grace: return
            if all(self.states.get(i) == 'DAY_DONE' for i in range(self.n_drones)):
                self._event('day_complete', None,
                            {'day': self.day,
                             'pollinated_today': self.pollinated_today})
                self.get_logger().info(
                    f"── day {self.day} done — {self.pollinated_today} today, "
                    f"{self.pollinated_total} total ──")
                self._enter(DAY_SETTLE)

        elif self.state == DAY_SETTLE:
            if (now - self.phase_t0) < self.day_settle: return
            if self.mode == 'single_day' or self.day + 1 > self.day_max:
                self._enter(MISSION_COMPLETE); return
            self.day += 1
            self._enter(DAY_PUBLISH)

        elif self.state == MISSION_COMPLETE:
            if not getattr(self, '_done', False):
                self._done = True
                self._event('mission_complete', None,
                            {'total_pollinated': self.pollinated_total,
                             'duration_s': round(time.time()-self.t0, 1)})
                self.get_logger().info(
                    f"★ MISSION COMPLETE — {self.pollinated_total} pollinated, "
                    f"{len(self.landmarks)} landmarks mapped")
                self._write_summary()

    def _enter(self, state):
        self.state = state; self.phase_t0 = time.time()

    def _event(self, etype, drone_id, payload):
        env = {'schema':'1','type':etype,'ts':round(time.time(),3),
               'day':self.day,'drone_id':drone_id,'payload':payload or {}}
        msg = String(); msg.data = json.dumps(env, separators=(',',':'))
        self.pub_event.publish(msg)
        self.events_w.writerow([env['ts'], env['day'],
                                env['drone_id'] if drone_id is not None else '',
                                etype, json.dumps(payload or {}, separators=(',',':'))])
        self.events_f.flush()

    def _telemetry(self):
        row = [round(time.time(),3), self.day]
        for i in range(self.n_drones):
            x,y,z = self.poses.get(i,(0,0,0))
            row += [self.states.get(i,'?'), round(x,3), round(y,3), round(z,3),
                    round(self.battery.get(i,0.0),1)]
        self.telem_w.writerow(row)
        if not hasattr(self,'_tn'): self._tn = 0
        self._tn += 1
        if self._tn % 10 == 0: self.telem_f.flush()

    def _write_summary(self):
        try:
            with open(self.summary_path,'w') as f:
                f.write(f"Stage 16 (no-cheat) — run {self.run_id}\n")
                f.write(f"  ended day:    {self.day}\n")
                f.write(f"  n_drones:     {self.n_drones}\n")
                f.write(f"  landmarks:    {len(self.landmarks)} discovered\n")
                f.write(f"  pollinated:   {self.pollinated_total}\n")
                f.write(f"  duration:     {round(time.time()-self.t0,1)} s\n")
        except Exception as e:
            self.get_logger().warning(f"summary failed: {e}")

    def destroy_node(self):
        try: self.events_f.close(); self.pollin_f.close(); self.telem_f.close()
        except Exception: pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    n = MissionOrchestrator()
    try: rclpy.spin(n)
    except KeyboardInterrupt: pass
    finally: n.destroy_node(); rclpy.shutdown()

if __name__ == '__main__': main()
